#!/usr/bin/env python3
"""Simulated PlaDyPos for tests on the PC: replaces the vehicle, the camera and the odometry fusion.

Subscribes to the thruster commands (/usv5/pwm_out, Arduino channel order), converts them to thrust with the thrust
curve (zero-order hold, as on the vehicle), integrates the nominal model (RK4, 300 Hz) and publishes
/usv5/odometry/filtered at 30 Hz (odom frame, twist in the body frame), like the camera server.

  ros2 launch experimental_tools sim.launch.py            (x0, y0, psi0 in the pool frame)
Optional disturbance: dist (std of a slowly varying force [N], as closed_loop_sim --dist) and noise (std of the
position measurement [m]).
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster

from experimental_tools import usv


class UsvSim(Node):
    def __init__(self):
        super().__init__('usv_sim')
        for k, v in (('config', ''), ('x0', 1.5), ('y0', 3.0), ('psi0', 0.0), ('dist', 0.0), ('noise', 0.0), ('seed', 1)):
            self.declare_parameter(k, v)
        gp = lambda k: self.get_parameter(k).value
        self.cfg = usv.load_config(gp('config'))
        self.pf = usv.PoolFrame(self.cfg)
        self.x = np.array([gp('x0'), gp('y0'), gp('psi0'), 0.0, 0.0, 0.0])   # pool frame: x, y, psi, u, v, r
        self.f = np.zeros(4)
        self.t_cmd = -1e9
        self.dist, self.noise = float(gp('dist')), float(gp('noise'))
        self.rng = np.random.default_rng(int(gp('seed')))
        self.dw = np.zeros(3)
        tp = self.cfg['topics']
        self.pub = self.create_publisher(Odometry, tp['odom'], 10)
        self.create_subscription(Float32MultiArray, tp['pwm'], self.cmd_cb, 10)
        self.tf = TransformBroadcaster(self)
        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'simulated vehicle at ({gp("x0")}, {gp("y0")}, {gp("psi0")}) in the pool frame')

    def cmd_cb(self, msg):
        mu = usv.from_channels(self.cfg, msg.data)
        self.f = np.array([usv.thrust_from_mu(m) for m in mu])
        self.t_cmd = time.monotonic()

    def deriv(self, x, tau):
        psi, u, v, r = x[2], x[3], x[4], x[5]
        c, s = math.cos(psi), math.sin(psi)
        tb = tau + np.array([c * self.dw[0] + s * self.dw[1], -s * self.dw[0] + c * self.dw[1], self.dw[2]])
        nd = usv.nu_dot((u, v, r), tb)
        return np.array([c * u - s * v, s * u + c * v, r, *nd])

    def tick(self):
        if time.monotonic() - self.t_cmd > 0.5:   # no commands: thrusters off
            self.f[:] = 0.0
        tau = usv.B @ self.f
        h = self.dt / 10
        for _ in range(10):
            k1 = self.deriv(self.x, tau); k2 = self.deriv(self.x + 0.5 * h * k1, tau)
            k3 = self.deriv(self.x + 0.5 * h * k2, tau); k4 = self.deriv(self.x + h * k3, tau)
            self.x = self.x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        if self.dist > 0:   # Ornstein-Uhlenbeck force (time constant 8 s), as closed_loop_sim --dist
            a = math.sqrt(2 * self.dt / 8.0)
            self.dw[:2] += -self.dw[:2] / 8.0 * self.dt + self.dist * a * self.rng.standard_normal(2)
            self.dw[2] += -self.dw[2] / 8.0 * self.dt + 0.15 * self.dist / 6.0 * a * self.rng.standard_normal()
        x, y = self.x[0], self.x[1]
        if self.noise > 0:
            x, y = x + self.noise * self.rng.standard_normal(), y + self.noise * self.rng.standard_normal()
        xo, yo, po = self.pf.to_odom(x, y, self.x[2])
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id, m.child_frame_id = 'odom', 'usv5_odom'
        m.pose.pose.position.x, m.pose.pose.position.y = xo, yo
        m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(0.5 * po), math.sin(0.5 * po)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = self.x[3], self.x[4], self.x[5]
        self.pub.publish(m)
        t = TransformStamped()
        t.header = m.header
        t.child_frame_id = 'usv5_odom'
        t.transform.translation.x, t.transform.translation.y = xo, yo
        t.transform.rotation = m.pose.pose.orientation
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = UsvSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
