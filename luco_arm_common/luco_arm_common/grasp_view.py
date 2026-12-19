"""Read-only live TCP and last supply-box observation for the laptop RViz."""
import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Vector3
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .arm_config import load

CYAN = (0.1, 0.85, 1.0)
ORANGE = (1.0, 0.57, 0.08)
WHITE = (1.0, 1.0, 1.0)
FRAME = 'base_link'


def point(p):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def select_box(data):
    if data['frame_id'] != FRAME:
        return None
    valid = [b for b in data['boxes'] if b['ok'] and b['class_name'] == '00_supply_box']
    if not valid:
        return None
    b = min(valid, key=lambda b: (-b['score'], np.hypot(b['x'], b['y'])))
    center = np.array([b['x'], b['y'], b['z']], dtype=float)
    corners = np.array(b['corners'], dtype=float)
    if corners.shape != (8, 3) or not np.isfinite(center).all() or not np.isfinite(corners).all():
        return None
    return center, corners


def tcp_position(transform, offset):
    t, q = transform.translation, transform.rotation
    xyz = np.array([q.x, q.y, q.z])
    return np.array([t.x, t.y, t.z]) + offset + 2 * np.cross(xyz, np.cross(xyz, offset) + q.w * offset)


def draw(tcp, box, age, cfg):
    result = MarkerArray()

    def add(name, kind, color, width, pos=None, points=(), text='', alpha=1.0):
        m = Marker(ns=name, id=0, type=kind)
        m.header.frame_id = FRAME
        m.pose.orientation.w = 1.0
        if pos is not None:
            m.pose.position = point(pos)
        m.scale = Vector3(x=width, y=width, z=width)
        m.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=alpha)
        m.lifetime.nanosec = 450000000
        m.points = [point(p) for p in points]
        m.text = text
        result.markers.append(m)
        return m

    if tcp is not None:
        add('TCP', Marker.SPHERE, CYAN, 0.016, tcp)
        label = tcp + [0, -0.080, 0.055]
        add('TCP leader', Marker.LINE_LIST, CYAN, 0.0015, points=[tcp, label])
        add('TCP label', Marker.TEXT_VIEW_FACING, CYAN, 0.016, label + [0, 0, 0.014], text='TCP')
    if box is None:
        return result
    center, corners = box
    edges = [(i, i//4*4 + (i+1)%4) for i in range(8)] + [(i, i+4) for i in range(4)]
    add('Box edges', Marker.LINE_LIST, ORANGE, 0.002,
        points=[corners[i] for pair in edges for i in pair])
    axes = corners[0] - corners[[1, 3, 4]]
    size = np.linalg.norm(axes, axis=1)
    yaw = np.arctan2(axes[0, 1], axes[0, 0])
    cube = add('Box volume', Marker.CUBE, ORANGE, 0.01, center, alpha=0.14)
    cube.scale = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
    cube.pose.orientation.z = float(np.sin(yaw / 2))
    cube.pose.orientation.w = float(np.cos(yaw / 2))
    add('Box center', Marker.LINE_LIST, ORANGE, 0.004,
        points=[center + axis * d for axis in np.eye(3) for d in (-0.026, 0.026)])
    target = center + [-cfg['box_forward_offset'], 0, cfg['grasp_height_offset']]
    add('Nominal grasp', Marker.LINE_STRIP, WHITE, 0.0025,
        points=[target + [0.018*np.cos(a), 0.018*np.sin(a), 0] for a in np.linspace(0, 2*np.pi, 49)])
    add('Box label', Marker.TEXT_VIEW_FACING, ORANGE, 0.014, center + [0, 0, 0.085],
        text=f'BOX  +   /   GOAL  O    ({age:.0f}s ago)')
    if tcp is not None:
        delta = (tcp - center) * 1000
        add('Distance', Marker.LINE_LIST, WHITE, 0.002, points=[center, tcp])
        add('Error mm', Marker.TEXT_VIEW_FACING, WHITE, 0.015, center + [0, 0, 0.14],
            text=f'TCP - BOX  [mm]   D {np.linalg.norm(delta):.0f}\n'
                 f'X {delta[0]:+.0f}   Y {delta[1]:+.0f}   Z {delta[2]:+.0f}')
    return result


class GraspView(Node):
    def __init__(self):
        super().__init__('luco_grasp_view')
        self.cfg = load()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.box = None
        self.seen = 0.0
        self.pub = self.create_publisher(MarkerArray, '/luco_arm/grasp_view', 1)
        self.create_subscription(String, '/box_pose_node/boxes', self.observe, 1)
        self.create_subscription(String, '/arm/grasp_supply/status', self.status, 10)
        self.create_timer(0.1, self.update)

    def status(self, msg):
        if msg.data == 'running: lifecycle' or msg.data.startswith('failed: 상자 못 찾음'):
            self.box = None

    def observe(self, msg):
        try:
            self.box = select_box(json.loads(msg.data))
            self.seen = time.monotonic()
        except (ValueError, TypeError, KeyError) as exc:
            self.box = None
            self.get_logger().warning(f'Invalid box observation: {exc}')

    def update(self):
        tcp = None
        try:
            tf = self.tf.lookup_transform(FRAME, self.cfg['tip_link'], Time())
            age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds
            if abs(age) < 1000000000:
                tcp = tcp_position(tf.transform, np.asarray(self.cfg['tcp_offset']))
        except TransformException:
            pass
        self.pub.publish(draw(tcp, self.box, time.monotonic() - self.seen, self.cfg))


if __name__ == '__main__':
    rclpy.init()
    node = GraspView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
