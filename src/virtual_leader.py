#!/usr/bin/env python3
"""Virtual leader driven with the joystick (Logitech Extreme 3D Pro): test of the leader-follower experiment (lf).

The stick (axes 0 sway, 1 surge, 2 twist = yaw) is mixed into four thruster commands exactly as
pladypos/teleop_mixer.py does, and the commands drive the identified model of PlaDyPos (thrust curve, allocation and
dynamics of experimental_tools/usv.py). The throttle (axis 3) sets the target depth of the virtual vehicle: one end of
the throttle is `depth_top` (0 m) and the other `depth_bottom` (8 m), NED (z down). The depth reaches the target
smoothly, as a critically damped second-order system (`depth_wn`) with a vertical speed limit (`depth_vmax`); it
starts at the surface.

The pose is published as nav_msgs/Odometry on /blueROV/odom/reference (odom frame, the same as the USV odometry;
position.z = depth, twist in the body frame), the topic read by leader_experiment.py. The virtual vehicle starts at
the current pose of the USV (or the centre of the camera area without odometry) and cannot leave the arena.

  ros2 launch experimental_tools leader_teleop.launch.py
"""
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Joy

from experimental_tools import usv


class VirtualLeader(Node):
    def __init__(self):
        super().__init__('virtual_leader')
        self.declare_parameter('topic', '/blueROV/odom/reference')
        self.declare_parameter('rate', 30.0)
        self.declare_parameter('yaw_deadzone', 0.15)
        self.declare_parameter('invert_yaw', True)       # same defaults as teleop_mixer.py
        self.declare_parameter('invert_sway', True)
        self.declare_parameter('invert_surge', False)
        self.declare_parameter('depth_axis', 3)
        self.declare_parameter('depth_top', 0.0)         # [m], NED
        self.declare_parameter('depth_bottom', 8.0)
        self.declare_parameter('invert_depth', False)    # False: axis = +1 -> depth_bottom, -1 -> depth_top
        self.declare_parameter('depth_wn', 0.6)          # natural frequency of the depth response [rad/s]
        self.declare_parameter('depth_vmax', 0.3)        # vertical speed limit [m/s]
        self.declare_parameter('start_wait', 3.0)        # wait this long for the USV odometry to set the start pose [s]
        g = lambda k: self.get_parameter(k).value        # noqa: E731
        self.p = {k: g(k) for k in ('yaw_deadzone', 'invert_yaw', 'invert_sway', 'invert_surge', 'depth_axis',
                                    'depth_top', 'depth_bottom', 'invert_depth', 'depth_wn', 'depth_vmax', 'start_wait')}

        self.cfg = usv.load_config()
        self.pf = usv.PoolFrame(self.cfg)
        self.arena = self.cfg['pool']['arena']
        self.mu = np.zeros(4)                            # RF, LF, RB, LB
        self.depth_cmd = float(self.p['depth_top'])        # target set by the throttle
        self.depth = float(self.p['depth_top'])            # depth of the virtual vehicle
        self.dz = 0.0
        self.t_joy = -math.inf
        self.eta = None                                  # (x, y, psi) pool frame
        self.nu = np.zeros(3)
        self.usv_pose = None
        self.t_start = time.monotonic()

        self.pub = self.create_publisher(Odometry, g('topic'), 10)
        self.create_subscription(Joy, 'joy', self._joy_cb, 10)
        self.create_subscription(Odometry, self.cfg['topics']['odom'], self._odom_cb, 10)
        self.dt = 1.0 / float(g('rate'))
        self.t_prev = None
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'virtual leader on {g("topic")}: stick -> PlaDyPos model, throttle -> depth '
                               f'[{self.p["depth_top"]}, {self.p["depth_bottom"]}] m')

    # ------------------------------------------------------------ inputs
    def _odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.usv_pose = self.pf.to_pool(p.x, p.y, usv.yaw_of(q))

    def _joy_cb(self, msg):
        if len(msg.axes) < 3:
            return
        p = self.p
        sway, surge, yaw = msg.axes[0], msg.axes[1], msg.axes[2]
        dz = p['yaw_deadzone']
        yaw = 0.0 if abs(yaw) < dz else math.copysign((abs(yaw) - dz) / (1.0 - dz), yaw)
        if p['invert_sway']:
            sway = -sway
        if p['invert_surge']:
            surge = -surge
        if p['invert_yaw']:
            yaw = -yaw
        # teleop_mixer.py: FR, FL, BR, BL (= RF, LF, RB, LB of experimental_tools)
        mu = np.array([surge - sway - yaw, surge + sway + yaw, -surge - sway + yaw, -surge + sway - yaw])
        m = np.abs(mu).max()
        self.mu = mu / m if m > 1.0 else mu
        ai = int(p['depth_axis'])
        if len(msg.axes) > ai:
            a = -msg.axes[ai] if p['invert_depth'] else msg.axes[ai]
            self.depth_cmd = p['depth_top'] + 0.5 * (a + 1.0) * (p['depth_bottom'] - p['depth_top'])
        self.t_joy = time.monotonic()

    # ------------------------------------------------------------ model
    def tick(self):
        now = time.monotonic()
        if self.eta is None:
            if self.usv_pose is None and now - self.t_start < self.p['start_wait']:
                return
            if self.usv_pose is not None:
                self.eta = np.array(self.usv_pose, float)
                src = 'USV pose'
            else:
                ca = self.cfg['pool']['camera_area']
                self.eta = np.array([0.5 * (ca[0] + ca[1]), 0.5 * (ca[2] + ca[3]), 0.0])
                src = 'centre of the camera area (no USV odometry)'
            self.get_logger().info(f'start at the {src}: ({self.eta[0]:.2f}, {self.eta[1]:.2f}) m, '
                                   f'{math.degrees(self.eta[2]):.0f} deg')
            self.t_prev = now
        dt = min(max(now - self.t_prev, 1e-3), 0.1)
        self.t_prev = now

        mu = self.mu if now - self.t_joy < 0.5 else np.zeros(4)            # joystick lost: thrusters off
        tau = usv.B @ np.array([usv.thrust_from_mu(m) for m in mu])
        self.nu = self.nu + dt * usv.nu_dot(self.nu, tau)
        c, s = math.cos(self.eta[2]), math.sin(self.eta[2])
        u, v, r = self.nu
        vx, vy = c * u - s * v, s * u + c * v
        x, y = self.eta[0] + dt * vx, self.eta[1] + dt * vy
        x0, x1, y0, y1 = self.arena
        if not (x0 <= x <= x1 and y0 <= y <= y1):                         # wall: stop the motion into it
            x, y = min(max(x, x0), x1), min(max(y, y0), y1)
            self.nu[:2] = 0.0
            self.get_logger().warn('virtual leader at the border of the arena', throttle_duration_sec=2.0)
        self.eta = np.array([x, y, usv.wrap(self.eta[2] + dt * r)])
        wn, vmax = self.p['depth_wn'], self.p['depth_vmax']                 # smooth depth
        self.dz += dt * (wn * wn * (self.depth_cmd - self.depth) - 2.0 * wn * self.dz)
        self.dz = min(max(self.dz, -vmax), vmax)
        self.depth += dt * self.dz

        xo, yo, po = self.pf.to_odom(*self.eta)
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'odom'
        m.child_frame_id = 'blueROV'
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = float(xo), float(yo), float(self.depth)
        m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(0.5 * po), math.sin(0.5 * po)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z = float(u), float(v), float(r)
        m.twist.twist.linear.z = float(self.dz)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = VirtualLeader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
