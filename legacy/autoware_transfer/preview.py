#!/usr/bin/env python3
"""Display imported Lanelet boundaries, original MGeo markings and recorded XY."""
import json,xml.etree.ElementTree as ET
from pathlib import Path

def main():
 import rclpy
 from rclpy.qos import QoSProfile,DurabilityPolicy
 from visualization_msgs.msg import Marker,MarkerArray
 from nav_msgs.msg import Path as RosPath
 from geometry_msgs.msg import Point,PoseStamped
 folder=Path(__file__).parent/'katri_v2';manifest=json.loads((folder/'manifest.json').read_text());route=json.loads((folder/'route.json').read_text());osm=ET.parse(folder/'lanelet2_map.osm').getroot()
 points={}
 for n in osm.findall('node'):
  t={e.attrib['k']:e.attrib['v'] for e in n.findall('tag')};points[n.attrib['id']]=[float(t[k]) for k in ['local_x','local_y','ele']]
 ways={e.attrib['id']:[points[p.attrib['ref']] for p in e.findall('nd')] for e in osm.findall('way')}
 rclpy.init();n=rclpy.create_node('morai_transfer_preview');qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 pub=n.create_publisher(MarkerArray,'/morai_transfer/map_candidate',qos);original_pub=n.create_publisher(MarkerArray,'/morai_transfer/original_markings',qos);path_pub=n.create_publisher(RosPath,'/morai_transfer/recorded_path',qos)
 markers=MarkerArray();original=MarkerArray()
 def line(array,namespace,coords,color):
  m=Marker();m.header.frame_id='map';m.ns=namespace;m.id=len(array.markers);m.type=Marker.LINE_STRIP;m.pose.orientation.w=1.;m.scale.x=.12;m.color.r,m.color.g,m.color.b=color;m.color.a=.7;m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in coords];array.markers.append(m)
 for rel in osm.findall('relation'):
  for ref in rel.findall('member'):
   if ref.attrib['role'] in ['left','right']:line(markers,'estimated_bounds',ways[ref.attrib['ref']],(.2,.5,1.))
 for row in json.loads((folder/'source_mgeo/lane_boundary_set.json').read_text()):
  if len(row['points'])>1:line(original,'original_markings',row['points'],(1.,1.,0.) if row.get('lane_color',['white'])[0]=='yellow' else (1.,1.,1.))
 path=RosPath();path.header.frame_id='map'
 for p,yaw in zip(route['points'],route['yaw']):
  import math
  pose=PoseStamped();pose.header.frame_id='map';pose.pose.position=Point(x=float(p[0]),y=float(p[1]),z=float(p[2]+.2));pose.pose.orientation.z=math.sin(yaw/2);pose.pose.orientation.w=math.cos(yaw/2);path.poses.append(pose)
 def publish():pub.publish(markers);original_pub.publish(original);path.header.stamp=n.get_clock().now().to_msg();path_pub.publish(path)
 publish();n.create_timer(2.,publish)
 try:rclpy.spin(n)
 except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
 finally:
  n.destroy_node()
  rclpy.try_shutdown()
if __name__=='__main__':main()
