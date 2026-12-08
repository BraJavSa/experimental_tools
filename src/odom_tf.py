#!/usr/bin/env python3
"""TF and 3D PlaDyPos markers for RViz: odom -> real/base_link from odometry and odom -> ref/base_link from the
experiment reference. Stamped with the local clock so clock offsets with the vehicle or camera server never hide the
models (live and in replays). Uses MarkerArray with frame_locked=True so 3D shading and colors always render crisply."""
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from experimental_tools import usv

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)


def _quat_rpy(roll, pitch, yaw):
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _build_pladypos_markers(frame_id, ns, alpha=1.0, is_ref=False):
    """Builds a crisp 3D PlaDyPos MarkerArray attached to frame_id (frame_locked=True)."""
    if is_ref:
        g = (0.15, 0.92, 0.42, alpha)
        g_hi = (0.35, 1.00, 0.55, min(1.0, alpha + 0.15))
        hull = accent = alu = dark = blue = glass = red = green = g
        cyan = g_hi
    else:
        hull = (0.24, 0.27, 0.32, alpha)
        accent = (1.00, 0.48, 0.05, alpha)
        alu = (0.78, 0.80, 0.84, alpha)
        dark = (0.10, 0.11, 0.13, alpha)
        blue = (0.12, 0.56, 0.96, alpha)
        glass = (0.50, 0.78, 1.00, 0.55 * alpha)
        cyan = (0.10, 0.88, 0.98, alpha)
        red = (0.95, 0.18, 0.18, alpha)
        green = (0.14, 0.85, 0.36, alpha)

    markers = []
    mid = 0

    def add(mtype, pos, scale, rgba, rpy=(0.0, 0.0, 0.0)):
        nonlocal mid
        k = 1.0   # real size (0.46 until 2026-12-08, when the tag size was wrong and the positions were x0.633)
        m = Marker()
        m.header.frame_id = frame_id
        m.ns = ns
        m.id = mid
        mid += 1
        m.type = mtype
        m.action = Marker.ADD
        m.frame_locked = True
        m.pose.position.x, m.pose.position.y, m.pose.position.z = k * pos[0], k * pos[1], k * pos[2]
        qx, qy, qz, qw = _quat_rpy(*rpy)
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
        m.scale.x, m.scale.y, m.scale.z = k * scale[0], k * scale[1], k * scale[2]
        m.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
        markers.append(m)

    # FRD body coordinates (+x forward, +y right, +z down into water)
    # 1. Carbon-fiber round hull bowl (underwater +z) + main body (above water -z)
    add(Marker.CYLINDER, (0.0, 0.0, 0.025), (0.49, 0.49, 0.045), hull)
    add(Marker.CYLINDER, (0.0, 0.0, 0.060), (0.37, 0.37, 0.032), hull)
    add(Marker.CYLINDER, (0.0, 0.0, 0.082), (0.22, 0.22, 0.018), hull)
    add(Marker.CYLINDER, (0.0, 0.0, -0.060), (0.53, 0.53, 0.130), hull)
    add(Marker.CYLINDER, (0.0, 0.0, -0.145), (0.49, 0.49, 0.045), hull)

    # 2. Top hatch ring + translucent blue acrylic cover (-z = up)
    add(Marker.CYLINDER, (0.0, 0.0, -0.172), (0.476, 0.476, 0.014), alu)
    add(Marker.CYLINDER, (0.0, 0.0, -0.178), (0.420, 0.420, 0.012), glass)

    # 3. Brushed-aluminum X-frame deck plates (upper + lower rings & crossed arms)
    for z in (-0.098, -0.042):
        add(Marker.CYLINDER, (0.0, 0.0, z), (0.59, 0.59, 0.012), alu)
        add(Marker.CUBE, (0.0, 0.0, z), (0.92, 0.12, 0.012), alu, (0.0, 0.0, math.pi / 4.0))
        add(Marker.CUBE, (0.0, 0.0, z), (0.92, 0.12, 0.012), alu, (0.0, 0.0, -math.pi / 4.0))

    # 4. Front (+x) bow sensor bar with cyan visor + port (red, -y) / starboard (green, +y) nav lights
    add(Marker.CUBE, (0.275, 0.0, -0.145), (0.075, 0.24, 0.075), alu)
    add(Marker.CUBE, (0.314, 0.0, -0.145), (0.010, 0.20, 0.042), dark)
    add(Marker.CUBE, (0.320, 0.0, -0.145), (0.004, 0.14, 0.014), cyan)
    add(Marker.SPHERE, (0.275, -0.125, -0.165), (0.036, 0.036, 0.036), red)
    add(Marker.SPHERE, (0.275, 0.125, -0.165), (0.036, 0.036, 0.036), green)

    # 5. Four orange corner float pods + T200 thrusters (+z = underwater) in FRD X-configuration
    for x, y, yaw_deg in ((0.325, 0.325, -45.0), (0.325, -0.325, 45.0), (-0.325, 0.325, -135.0), (-0.325, -0.325, 135.0)):
        yaw = math.radians(yaw_deg)
        add(Marker.CYLINDER, (x, y, -0.045), (0.136, 0.136, 0.125), accent)
        add(Marker.CYLINDER, (x, y, -0.112), (0.140, 0.140, 0.012), alu)
        add(Marker.CYLINDER, (x, y, 0.022), (0.132, 0.132, 0.016), alu)
        add(Marker.CYLINDER, (x, y, 0.055), (0.032, 0.032, 0.055), alu)
        add(Marker.CYLINDER, (x, y, 0.105), (0.096, 0.096, 0.105), dark, (0.0, math.pi / 2.0, yaw))
        add(Marker.CYLINDER, (x, y, 0.105), (0.056, 0.056, 0.114), blue, (0.0, math.pi / 2.0, yaw))

    return markers


def _build_pool_markers(cfg):
    """Pool walls and 90% workspace arena in odom frame so they are visible immediately in RViz."""
    pf = usv.PoolFrame(cfg)
    markers = []
    m = Marker()
    m.header.frame_id = 'odom'
    m.ns, m.id, m.type, m.action = 'pool', 0, Marker.LINE_STRIP, Marker.ADD
    m.scale.x = 0.04
    m.color = ColorRGBA(r=0.25, g=0.55, b=1.0, a=1.0)
    m.pose.orientation.w = 1.0
    for x, y in cfg['pool']['corners_odom'] + [cfg['pool']['corners_odom'][0]]:
        m.points.append(Point(x=float(x), y=float(y), z=0.0))
    markers.append(m)

    m2 = Marker()
    m2.header.frame_id = 'odom'
    m2.ns, m2.id, m2.type, m2.action = 'arena', 0, Marker.LINE_STRIP, Marker.ADD
    m2.scale.x = 0.02
    m2.color = ColorRGBA(r=0.70, g=0.70, b=0.70, a=0.8)
    m2.pose.orientation.w = 1.0
    x0, x1, y0, y1 = cfg['pool']['arena']
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)):
        xo, yo, _ = pf.to_odom(x, y)
        m2.points.append(Point(x=xo, y=yo, z=0.0))
    markers.append(m2)
    return markers


class OdomTf(Node):
    def __init__(self):
        super().__init__('odom_tf')
        self.declare_parameter('odom', '/usv5/odometry/filtered')
        self.declare_parameter('reference', '/usv5/experiment/reference')
        self.cfg = usv.load_config()
        self.tf = TransformBroadcaster(self)
        self.real_pub = self.create_publisher(MarkerArray, '/usv5/vis/real_vehicle', LATCHED)
        self.ref_pub = self.create_publisher(MarkerArray, '/usv5/vis/ref_vehicle', LATCHED)
        self.pool_pub = self.create_publisher(MarkerArray, self.cfg['topics']['markers'], LATCHED)
        self.real_markers = _build_pladypos_markers('real/base_link', 'real_usv', alpha=1.0, is_ref=False)
        self.ref_markers = _build_pladypos_markers('ref/base_link', 'ref_usv', alpha=0.35, is_ref=True)
        self.pool_markers = _build_pool_markers(self.cfg)
        self.has_real = False
        self.has_ref = False
        self.create_subscription(Odometry, self.get_parameter('odom').value, self._odom_cb, 10)
        self.create_subscription(Odometry, self.get_parameter('reference').value, self._ref_cb, 10)
        self._publish(self.pool_pub, self.pool_markers)
        self.create_timer(2.0, lambda: self._publish(self.pool_pub, self.pool_markers))

    def _publish(self, pub, markers):
        stamp = self.get_clock().now().to_msg()
        for m in markers:
            m.header.stamp = stamp
        pub.publish(MarkerArray(markers=markers))

    def _odom_cb(self, m):
        self.send(m, 'real/base_link')
        if not self.has_real:
            self.has_real = True
            self._publish(self.real_pub, self.real_markers)

    def _ref_cb(self, m):
        self.send(m, 'ref/base_link')
        if not self.has_ref:
            self.has_ref = True
            self._publish(self.ref_pub, self.ref_markers)

    def send(self, m, child):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = child
        p = m.pose.pose.position
        t.transform.translation.x, t.transform.translation.y = p.x, p.y
        # Keep the surface vessel level on the water plane (ignore uncalibrated IMU roll/pitch in RViz)
        yaw = usv.yaw_of(m.pose.pose.orientation)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(0.5 * yaw)
        t.transform.rotation.w = math.cos(0.5 * yaw)
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = OdomTf()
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
