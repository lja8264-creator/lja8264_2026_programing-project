#!/usr/bin/env python3
"""MORAI UDP ground-truth localization -> Autoware. No command socket."""
import argparse,json,math,socket,struct,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'mgeo_lanes'))
from vehicle import parse_status,transform_pose

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--map-dir',type=Path,default=Path(__file__).parent/'katri_v2');p.add_argument('--status-port',type=int,default=9094);p.add_argument('--seconds',type=float,default=0);p.add_argument('--report',type=Path);a=p.parse_args()
 if a.report and a.report.exists():p.error('Report already exists')
 manifest=json.loads((a.map_dir/'manifest.json').read_text());offset=[x-y for x,y in zip(manifest['sim_origin'],manifest['mgeo_origin'])]
 import rclpy
 from nav_msgs.msg import Odometry
 from geometry_msgs.msg import TransformStamped
 from tf2_ros import TransformBroadcaster
 from std_msgs.msg import String
 sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
 try:sock.bind(('0.0.0.0',a.status_port))
 except OSError as e:p.error(f'{e}; close the existing 9094 status receiver')
 sock.setblocking(False);rclpy.init();n=rclpy.create_node('morai_autoware_status_bridge');pub=n.create_publisher(Odometry,'/localization/kinematic_state',10);tf=TransformBroadcaster(n)
 status_pub=n.create_publisher(String,'/morai_transfer/simulator_status',10)
 count=0;last=None;start=time.monotonic();seen_map=None;fault=None;last_rx=0.;stamp=None
 def tick():
  nonlocal count,last,seen_map,fault,last_rx,stamp
  for _ in range(100):
   try:packet,_=sock.recvfrom(4096)
   except BlockingIOError:break
   parsed=parse_status(packet)
   if parsed is None or parsed[1]==stamp:continue
   stamp=parsed[1];mid=struct.unpack_from('<i',packet,41)[0];speed=struct.unpack_from('<f',packet,37)[0]/3.6
   if not math.isfinite(speed):continue
   if seen_map is None:seen_map=mid
   if mid!=seen_map:
    fault='MORAI map_id changed; restart bridge after map verification'
    status_pub.publish(String(data=json.dumps({'map_id':mid,'packet_length':len(packet),'fault':fault})));continue
   if fault:continue
   xyz=transform_pose(parsed[0],offset,0);m=Odometry();m.header.frame_id='map';m.child_frame_id='base_link';m.header.stamp=n.get_clock().now().to_msg()
   m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=xyz[:3];m.pose.pose.orientation.z=math.sin(xyz[3]/2);m.pose.pose.orientation.w=math.cos(xyz[3]/2);m.twist.twist.linear.x=float(speed)
   # Simulator ground truth. Covariance does not claim a measured localization accuracy.
   pub.publish(m);t=TransformStamped();t.header=m.header;t.child_frame_id=m.child_frame_id;t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=xyz[:3];t.transform.rotation=m.pose.pose.orientation;tf.sendTransform(t)
   status_pub.publish(String(data=json.dumps({'map_id':mid,'packet_length':len(packet),'fault':None})))
   count+=1;last=[*xyz,speed];last_rx=time.monotonic()
 n.create_timer(.02,tick)
 print(f'Status-only bridge, offset={offset}; Ctrl+C to stop. No control packets.',flush=True)
 try:
  while rclpy.ok() and (not a.seconds or time.monotonic()-start<a.seconds):rclpy.spin_once(n,timeout_sec=.1)
 except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
 finally:
  report={'messages':count,'last_pose_xyzyaw_speed':last,'map_id':seen_map,'offset_xyz':offset,'fault':fault,'status_age_seconds':None if not count else time.monotonic()-last_rx,'vehicle_control_sent':False}
  if a.report:
   with a.report.open('x') as f:json.dump(report,f,indent=2)
  print(json.dumps(report,indent=2));sock.close();n.destroy_node()
  rclpy.try_shutdown()
if __name__=='__main__':main()
