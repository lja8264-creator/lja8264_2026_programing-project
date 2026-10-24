"""MGeo boundaries and road nodes, preserving original local coordinates."""
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from .common import parameter, run
from .road_geometry import road_ribbon


class MapPublisher(Node):
    def __init__(self):
        super().__init__('mgeo_map_publisher')
        default = str(Path(get_package_share_directory('morai_navigation'))/'maps/katri')
        folder = Path(parameter(self, 'map_path', default))
        frame = parameter(self, 'frame_id', 'mgeo_local')
        boundaries = json.loads((folder/'lane_boundary_set.json').read_text())
        nodes = json.loads((folder/'node_set.json').read_text())
        links = json.loads((folder/'link_set.json').read_text())
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, '/mgeo/lane_boundaries', qos)
        self.nodes_publisher = self.create_publisher(MarkerArray, '/mgeo/road_nodes', qos)
        self.surface_pub = self.create_publisher(MarkerArray, '/mgeo/road_surface', qos)
        self.centerlines_pub = self.create_publisher(MarkerArray, '/mgeo/road_centerlines', qos)
        self.surface_array, self.centerlines_array = MarkerArray(), MarkerArray()
        self.static_published = False
        self.array, self.nodes_array = MarkerArray(), MarkerArray()
        for index, row in enumerate(boundaries):
            points = row.get('points', [])
            if len(points)<2:
                continue
            if not all(len(p)==3 and all(math.isfinite(float(v)) for v in p) for p in points):
                raise ValueError('Invalid boundary: '+str(row['idx']))
            m=Marker();m.header.frame_id=frame;m.ns='lane_boundaries';m.id=index
            m.type=Marker.LINE_STRIP;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.18
            colors=row.get('lane_color') or ['white']
            m.color.r=m.color.g=m.color.a=1.;m.color.b=0. if colors[0]=='yellow' else 1.
            m.points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in points]
            self.array.markers.append(m)
        m=Marker();m.header.frame_id=frame;m.ns='road_nodes';m.id=0;m.type=Marker.POINTS
        m.pose.orientation.w=1.;m.scale.x=m.scale.y=1.;m.color.g=m.color.b=m.color.a=1.
        for row in nodes:
            x,y,z=map(float,row['point'])
            if not all(math.isfinite(v) for v in (x,y,z)):
                raise ValueError('Invalid road node')
            m.points.append(Point(x=x,y=y,z=z+.1))
        self.nodes_array.markers.append(m)
        for row in links:
            if row.get('lazy_init') or len(row.get('points',[]))<2:continue
            center=Marker();center.header.frame_id=frame;center.ns='road_centerlines';center.id=len(self.centerlines_array.markers)
            center.type=Marker.LINE_STRIP;center.pose.orientation.w=1.;center.scale.x=.06
            center.color.b=center.color.g=1.;center.color.a=.6
            center.points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in row['points']]
            self.centerlines_array.markers.append(center)
            width_start=float(row.get('width_start') or 3.5);width_end=float(row.get('width_end') or width_start)
            triangles=road_ribbon(row['points'],width_start,width_end)
            surface=Marker();surface.header.frame_id=frame;surface.ns='road_surface_display';surface.id=len(self.surface_array.markers)
            surface.type=Marker.TRIANGLE_LIST;surface.pose.orientation.w=1.
            surface.scale.x=surface.scale.y=surface.scale.z=1.
            surface.color.r=.17;surface.color.g=.19;surface.color.b=.22;surface.color.a=1.
            surface.points=[Point(x=float(x),y=float(y),z=float(z)) for x,y,z in triangles]
            self.surface_array.markers.append(surface)
        self.publish()
        self.create_timer(3., self.publish)
        self.get_logger().info(f'MGeo: {len(self.array.markers)} boundaries, {len(nodes)} road nodes')

    def publish(self):
        stamp=self.get_clock().now().to_msg()
        for m in self.array.markers+self.nodes_array.markers:m.header.stamp=stamp
        self.publisher.publish(self.array)
        self.nodes_publisher.publish(self.nodes_array)
        if not self.static_published:
            for m in self.surface_array.markers+self.centerlines_array.markers:m.header.stamp=stamp
            self.surface_pub.publish(self.surface_array)
            self.centerlines_pub.publish(self.centerlines_array)
            self.static_published=True


def main(args=None):
    run(MapPublisher,args)
