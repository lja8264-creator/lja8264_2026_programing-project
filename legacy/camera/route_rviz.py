"""Recorded MORAI coordinates, isolated from Autoware's map frame."""
import math
from pathlib import Path
import subprocess

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as RosPath
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy


class RouteView:
    def __init__(self, open_window=True):
        rclpy.init(args=[])
        self.node = rclpy.create_node('morai_recorded_route_view')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.node.create_publisher(RosPath, '/morai_demo/route', qos)
        self.markers_pub = self.node.create_publisher(MarkerArray, '/morai_demo/markers', qos)
        self.origin = None
        self.last_count = -1
        self.process = None
        if open_window:
            config = Path(__file__).with_name('recorded_route.rviz')
            executable = Path(get_package_prefix('rviz2')) / 'lib' / 'rviz2' / 'rviz2'
            self.process = subprocess.Popen([str(executable), '-d', str(config)],
                                            stdout=subprocess.DEVNULL)

    def position(self, xy):
        return Point(x=float(xy[0]-self.origin[0]), y=float(xy[1]-self.origin[1]), z=0.)

    def update(self, points, pose, target, fresh, text):
        if self.origin is None:
            if len(points): self.origin = points[0][:2].copy()
            elif pose is not None: self.origin = pose[:2].copy()
            else: return
        stamp = self.node.get_clock().now().to_msg()
        if len(points) != self.last_count:
            path = RosPath()
            path.header.frame_id = 'morai_route_view'
            path.header.stamp = stamp
            for xy in points:
                p = PoseStamped(); p.header = path.header
                p.pose.position = self.position(xy); p.pose.orientation.w = 1.
                path.poses.append(p)
            self.path_pub.publish(path); self.last_count = len(points)
        markers = MarkerArray()
        def marker(ident, kind, xy, color, scale):
            m = Marker(); m.header.frame_id = 'morai_route_view'; m.header.stamp = stamp
            m.ns = 'recorded_route'; m.id = ident; m.type = kind; m.action = Marker.ADD
            m.pose.position = self.position(xy); m.pose.orientation.w = 1.
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.)
            markers.markers.append(m)
            return m
        if pose is not None:
            m = marker(0, Marker.ARROW, pose, (0.,1.,1.) if fresh else (1.,0.,0.), (3.,.7,.7))
            m.pose.orientation.z = math.sin(pose[2]/2); m.pose.orientation.w = math.cos(pose[2]/2)
            m = marker(1, Marker.TEXT_VIEW_FACING, pose, (1.,1.,1.), (0.,0.,1.))
            m.pose.position.z = 3.; m.text = text + (' [STALE]' if not fresh else '')
        if len(points):
            marker(2, Marker.SPHERE, points[0], (0.,1.,0.), (1.,1.,1.))
            marker(3, Marker.SPHERE, points[-1], (1.,0.,0.), (1.,1.,1.))
        if target is not None:
            marker(4, Marker.SPHERE, target, (1.,1.,0.), (.8,.8,.8))
        self.markers_pub.publish(markers)
        rclpy.spin_once(self.node, timeout_sec=0.)

    def close(self):
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try: self.process.wait(timeout=3)
            except subprocess.TimeoutExpired: self.process.kill(); self.process.wait()
        self.node.destroy_node()
        rclpy.shutdown()
