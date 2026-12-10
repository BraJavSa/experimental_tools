#!/usr/bin/env python3
"""TF and 3D BlueROV2 marker for RViz: odom -> bluerov/base_link from /blueROV/odom/reference.

The vehicle is a box of the size of the BlueROV2 (457 x 338 x 254 mm) with a disc on its front face (+x), so the
heading is visible. The odom frame is NED, so the depth (position.z) places the box under the surface, and a thin line
joins it to its projection on the surface (the pose that the USV follows). Stamped with the local clock, as odom_tf.py.
"""
import math

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from experimental_tools import usv

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
FRAME = 'bluerov/base_link'
L, W, H = 0.457, 0.338, 0.254


def _marker(mid, mtype, frame, rgba, scale, pos=(0.0, 0.0, 0.0), pitch=0.0):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = 'bluerov', mid, mtype, Marker.ADD
    m.frame_locked = True
    m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
    m.scale.x, m.scale.y, m.scale.z = scale
    m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
    m.pose.orientation.y, m.pose.orientation.w = math.sin(0.5 * pitch), math.cos(0.5 * pitch)
    return m


class BlueROVViz(Node):
    def __init__(self):
        super().__init__('bluerov_viz')
        self.declare_parameter('topic', '/blueROV/odom/reference')
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(MarkerArray, '/blueROV/vis/vehicle', LATCHED)
        self.depth = None
        self.create_subscription(Odometry, self.get_parameter('topic').value, self._cb, 10)

    def _markers(self, depth):
        body = _marker(0, Marker.CUBE, FRAME, (0.15, 0.35, 0.75, 1.0), (L, W, H))
        front = _marker(1, Marker.CYLINDER, FRAME, (1.0, 0.85, 0.1, 1.0), (0.12, 0.12, 0.01),
                        pos=(0.5 * L + 0.005, 0.0, 0.0), pitch=0.5 * math.pi)       # disc on the +x face
        line = _marker(2, Marker.LINE_STRIP, FRAME, (0.6, 0.6, 0.6, 0.8), (0.01, 0.0, 0.0))
        line.points = [Point(x=0.0, y=0.0, z=0.0), Point(x=0.0, y=0.0, z=-float(depth))]   # up to the surface (NED)
        shadow = _marker(3, Marker.CYLINDER, FRAME, (0.15, 0.35, 0.75, 0.35), (0.40, 0.40, 0.005),
                         pos=(0.0, 0.0, -float(depth)))
        stamp = self.get_clock().now().to_msg()
        for m in (body, front, line, shadow):
            m.header.stamp = stamp
        return MarkerArray(markers=[body, front, line, shadow])

    def _cb(self, m):
        p = m.pose.pose.position
        yaw = usv.yaw_of(m.pose.pose.orientation)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = FRAME
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation.z, t.transform.rotation.w = math.sin(0.5 * yaw), math.cos(0.5 * yaw)
        self.tf.sendTransform(t)
        if self.depth is None or abs(p.z - self.depth) > 0.02:      # the line to the surface follows the depth
            self.depth = p.z
            self.pub.publish(self._markers(p.z))


def main():
    rclpy.init()
    node = BlueROVViz()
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
