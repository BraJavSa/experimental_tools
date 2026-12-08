"""ROS interface shared by the experiment nodes: odometry, thruster commands, reference, markers and CSV logging."""
import csv
import math
import time

import numpy as np
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, ColorRGBA, Float32MultiArray, Float64MultiArray, MultiArrayDimension
from visualization_msgs.msg import Marker, MarkerArray

from experimental_tools import usv

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)


def _quat(psi):
    return math.cos(0.5 * psi), math.sin(0.5 * psi)


class IO:
    """Odometry in the pool frame, commands to the thrusters and the topics recorded in the rosbag."""

    def __init__(self, node, cfg, columns=None):
        self.node, self.cfg = node, cfg
        self.pf = usv.PoolFrame(cfg)
        tp = cfg['topics']
        self.pwm_pub = node.create_publisher(Float32MultiArray, tp['pwm'], 10)
        self.auto_pub = node.create_publisher(Bool, tp['autonomous'], 10)
        self.ref_pub = node.create_publisher(Odometry, tp['reference'], 10)
        self.data_pub = node.create_publisher(Float64MultiArray, tp['data'], 10)
        self.plan_pub = node.create_publisher(Path, tp['plan'], LATCHED)
        self.mark_pub = node.create_publisher(MarkerArray, tp['markers'], LATCHED)
        node.create_subscription(Odometry, tp['odom'], self._odom_cb, 10)
        self.columns = columns or []
        self.odom = None            # (x, y, psi, vx, vy, r) in the pool frame (velocity in the world axes)
        self.nu = None              # (u, v, r) body
        self.t_odom = None          # monotonic time of the last odometry
        self.markers = MarkerArray()
        # start-up: the thruster commands of a node that has just started do not reach the Arduino until the
        # serial_bridge has discovered its publisher (T1/T3, Dec 2026: 2.5-3 s of commands lost, the motors did not
        # spin and the reference ran away). The experiment clock starts when an actuator node is subscribed to the
        # command topic and after `warmup` s of zero commands with autonomous_active (the joystick mixer goes quiet).
        self.actuators = set(cfg.get('actuator_nodes', ['serial_bridge_node', 'usv_sim']))
        self.warmup = float(cfg.get('warmup', 1.0))
        self.t_linked = None
        self.t_created = time.monotonic()
        # what the Arduino writes to the ESCs (channel order, 30 Hz): warns when it differs from the commands
        self.sent = None                     # (monotonic time, channels) of the last command
        self.t_mismatch = None
        fb = tp.get('motor_feedback')
        if fb:
            node.create_subscription(Float32MultiArray, fb, self._feedback_cb, 10)

    # ---------------------------------------------------------------- odometry
    def _odom_cb(self, msg):
        p, q, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        x, y, psi = self.pf.to_pool(p.x, p.y, usv.yaw_of(q))
        u, v, r = tw.linear.x, tw.linear.y, tw.angular.z
        c, s = math.cos(psi), math.sin(psi)
        self.odom = (x, y, psi, c * u - s * v, s * u + c * v, r)
        self.nu = (u, v, r)
        self.t_odom = time.monotonic()

    def _feedback_cb(self, msg):
        if self.sent is None or time.monotonic() - self.sent[0] > 0.3 or len(msg.data) < 4:
            self.t_mismatch = None
            return
        d = max(abs(a - b) for a, b in zip(msg.data[:4], self.sent[1]))
        if d < 0.08:
            self.t_mismatch = None
        elif self.t_mismatch is None:
            self.t_mismatch = time.monotonic()
        elif time.monotonic() - self.t_mismatch > 0.5:
            self.node.get_logger().warn(f'the thrusters do not apply the commands (Arduino feedback differs by {d:.2f}): '
                                        'other publisher on pwm_out (joystick mixer?) or commands not delivered',
                                        throttle_duration_sec=1.0)

    def odom_age(self):
        return math.inf if self.t_odom is None else time.monotonic() - self.t_odom

    # ---------------------------------------------------------------- start-up
    def actuator_linked(self):
        topic = self.pwm_pub.topic_name
        return any(i.node_name in self.actuators for i in self.node.get_subscriptions_info_by_topic(topic))

    def ready(self):
        """True once the commands reach the thrusters; until then zero commands and autonomous_active are sent."""
        if self.t_linked is not None and time.monotonic() - self.t_linked >= self.warmup:
            return True
        self.auto_pub.publish(Bool(data=True))
        self.zero()
        if self.t_linked is None:
            if self.actuator_linked():
                self.t_linked = time.monotonic()
                self.node.get_logger().info(f'thrusters linked ({time.monotonic() - self.t_created:.1f} s after start), '
                                            f'start in {self.warmup:.1f} s')
            else:
                self.node.get_logger().warn(f'waiting for {sorted(self.actuators)} on {self.pwm_pub.topic_name}',
                                            throttle_duration_sec=2.0)
        return False

    # ---------------------------------------------------------------- thrusters
    def command(self, mu):
        """mu in thruster order (RF, LF, RB, LB)."""
        self.auto_pub.publish(Bool(data=True))
        ch = usv.to_channels(self.cfg, mu)
        self.pwm_pub.publish(Float32MultiArray(data=ch))
        self.sent = (time.monotonic(), ch)

    def zero(self):
        self.pwm_pub.publish(Float32MultiArray(data=[0.0] * 4))

    def stop(self):
        for _ in range(5):
            self.zero()
            self.auto_pub.publish(Bool(data=False))
            time.sleep(0.02)

    # ---------------------------------------------------------------- reference, data
    def reference(self, x, y, psi, vx=0.0, vy=0.0, r=0.0):
        xo, yo, po = self.pf.to_odom(x, y, psi)
        vxo, vyo = self.pf.vec_to_odom(vx, vy)
        m = Odometry()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'odom'
        m.child_frame_id = 'reference'
        m.pose.pose.position.x, m.pose.pose.position.y = float(xo), float(yo)
        qw, qz = _quat(po)
        m.pose.pose.orientation.w, m.pose.pose.orientation.z = float(qw), float(qz)
        c, s = math.cos(po), math.sin(po)
        m.twist.twist.linear.x = float(c * vxo + s * vyo)
        m.twist.twist.linear.y = float(-s * vxo + c * vyo)   # body, as the odometry
        m.twist.twist.angular.z = float(r)
        self.ref_pub.publish(m)

    def data(self, row):
        m = Float64MultiArray(data=[float(v) for v in row])
        m.layout.dim = [MultiArrayDimension(label=','.join(self.columns), size=len(row), stride=len(row))]
        self.data_pub.publish(m)

    def plan(self, xy):
        m = Path()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'odom'
        for x, y in xy:
            ps = PoseStamped()
            ps.header = m.header
            xo, yo, _ = self.pf.to_odom(x, y)
            ps.pose.position.x, ps.pose.position.y = float(xo), float(yo)
            ps.pose.orientation.w = 1.0
            m.poses.append(ps)
        self.plan_pub.publish(m)

    # ---------------------------------------------------------------- markers (odom frame)
    def _marker(self, ns, mid, mtype, rgba, scale=(1.0, 1.0, 1.0)):
        m = Marker()
        m.header.frame_id = 'odom'
        m.ns, m.id, m.type, m.action = ns, int(mid), mtype, Marker.ADD
        m.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
        m.scale.x, m.scale.y, m.scale.z = float(scale[0]), float(scale[1]), float(scale[2])
        m.pose.orientation.w = 1.0
        return m

    def add_pool(self, arena):
        m = self._marker('pool', 0, Marker.LINE_STRIP, (0.2, 0.4, 0.9, 1.0), (0.04, 0.0, 0.0))
        for x, y in self.cfg['pool']['corners_odom'] + [self.cfg['pool']['corners_odom'][0]]:
            m.points.append(Point(x=float(x), y=float(y), z=0.0))
        self.markers.markers.append(m)
        m = self._marker('arena', 0, Marker.LINE_STRIP, (0.5, 0.5, 0.5, 0.8), (0.02, 0.0, 0.0))
        x0, x1, y0, y1 = arena
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)):
            xo, yo, _ = self.pf.to_odom(x, y)
            m.points.append(Point(x=float(xo), y=float(yo), z=0.0))
        self.markers.markers.append(m)

    def add_obstacles(self, exp, inflate=0.0):
        """Obstacles (solid) and, if inflate > 0, their boundary enlarged by the hull radius and the margin."""
        k = 0
        for x, y, R in exp.get('circles', []):
            xo, yo, _ = self.pf.to_odom(x, y)
            m = self._marker('obstacles', k, Marker.CYLINDER, (0.85, 0.3, 0.1, 0.9), (2 * R, 2 * R, 0.3))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = xo, yo, 0.15
            self.markers.markers.append(m)
            if inflate > 0:
                m = self._marker('inflated', k, Marker.LINE_STRIP, (0.85, 0.3, 0.1, 0.6), (0.015, 0, 0))
                for a in np.linspace(0, 2 * np.pi, 49):
                    px, py, _ = self.pf.to_odom(x + (R + inflate) * math.cos(a), y + (R + inflate) * math.sin(a))
                    m.points.append(Point(x=px, y=py, z=0.0))
                self.markers.markers.append(m)
            k += 1
        for cx, cy, a, b, th in exp.get('rectangles', []):
            xo, yo, po = self.pf.to_odom(cx, cy, th)
            m = self._marker('obstacles', k, Marker.CUBE, (0.85, 0.3, 0.1, 0.9), (a, b, 0.3))
            m.pose.position.x, m.pose.position.y, m.pose.position.z = xo, yo, 0.15
            m.pose.orientation.w, m.pose.orientation.z = _quat(po)
            self.markers.markers.append(m)
            if inflate > 0:   # rounded rectangle (Minkowski sum with a disc)
                m = self._marker('inflated', k, Marker.LINE_STRIP, (0.85, 0.3, 0.1, 0.6), (0.015, 0, 0))
                c, s = math.cos(th), math.sin(th)
                pts = []
                for (u, v), a0 in (((a / 2, -b / 2), -np.pi / 2), ((a / 2, b / 2), 0.0), ((-a / 2, b / 2), np.pi / 2), ((-a / 2, -b / 2), np.pi)):
                    for ang in np.linspace(a0, a0 + np.pi / 2, 9):
                        lx, ly = u + inflate * math.cos(ang), v + inflate * math.sin(ang)
                        pts.append((cx + c * lx - s * ly, cy + s * lx + c * ly))
                for px, py in pts + pts[:1]:
                    qx, qy, _ = self.pf.to_odom(px, py)
                    m.points.append(Point(x=qx, y=qy, z=0.0))
                self.markers.markers.append(m)
            k += 1

    def add_points(self, ns, pts, rgba, size=0.08):
        m = self._marker(ns, 0, Marker.SPHERE_LIST, rgba, (size, size, size))
        for x, y in pts:
            xo, yo, _ = self.pf.to_odom(x, y)
            m.points.append(Point(x=xo, y=yo, z=0.02))
        self.markers.markers.append(m)

    def add_pose(self, ns, x, y, psi, rgba):
        xo, yo, po = self.pf.to_odom(x, y, psi)
        m = self._marker(ns, 0, Marker.ARROW, rgba, (0.5, 0.06, 0.06))
        m.pose.position.x, m.pose.position.y = float(xo), float(yo)
        qw, qz = _quat(po)
        m.pose.orientation.w, m.pose.orientation.z = float(qw), float(qz)
        self.markers.markers.append(m)

    def add_line(self, ns, pts, rgba, width=0.02):
        m = self._marker(ns, 0, Marker.LINE_STRIP, rgba, (float(width), 0.0, 0.0))
        for x, y in pts:
            xo, yo, _ = self.pf.to_odom(x, y)
            m.points.append(Point(x=float(xo), y=float(yo), z=0.0))
        self.markers.markers.append(m)

    def publish_markers(self):
        stamp = self.node.get_clock().now().to_msg()
        for m in self.markers.markers:
            m.header.stamp = stamp
        self.mark_pub.publish(self.markers)


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def obstacle_clearance(exp, x, y):
    """Distance from (x, y) to the closest obstacle boundary (pool frame) [m]; inf without obstacles."""
    d = math.inf
    for cx, cy, R in exp.get('circles', []):
        d = min(d, math.hypot(x - cx, y - cy) - R)
    for cx, cy, a, b, th in exp.get('rectangles', []):
        c, s = math.cos(th), math.sin(th)
        u, v = c * (x - cx) + s * (y - cy), -s * (x - cx) + c * (y - cy)
        du, dv = max(abs(u) - a / 2, 0.0), max(abs(v) - b / 2, 0.0)
        d = min(d, math.hypot(du, dv))
    return d


def run(node_cls):
    """Spin a node; on Ctrl+C (or when the node finishes) the thrusters are stopped while the context is still valid."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = node_cls()
    try:
        while rclpy.ok() and not getattr(node, 'finished', False):
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.io.stop()
            if hasattr(node, 'save'):
                node.save()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
