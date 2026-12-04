#!/usr/bin/env python3
"""TF of the two vehicle models in RViz: odom -> real/base_link from the odometry and odom -> ref/base_link from the
reference of the experiment. Stamped with the time of this machine, so a clock offset with the vehicle or the camera
server does not hide the models (live and in replays)."""
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OdomTf(Node):
    def __init__(self):
        super().__init__('odom_tf')
        self.declare_parameter('odom', '/usv5/odometry/filtered')
        self.declare_parameter('reference', '/usv5/experiment/reference')
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.get_parameter('odom').value, lambda m: self.send(m, 'real/base_link'), 10)
        self.create_subscription(Odometry, self.get_parameter('reference').value, lambda m: self.send(m, 'ref/base_link'), 10)

    def send(self, m, child):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = child
        p = m.pose.pose.position
        t.transform.translation.x, t.transform.translation.y = p.x, p.y
        t.transform.rotation = m.pose.pose.orientation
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
