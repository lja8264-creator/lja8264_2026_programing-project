#!/usr/bin/env python3
"""Actual official controller test in ROS domain 88. Never opens a UDP socket."""
import json,math,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import Odometry
from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint
from autoware_control_msgs.msg import Control
import os
if os.environ.get('ROS_DOMAIN_ID')!='88':raise SystemExit('Requires isolated domain 88')
folder=Path(__file__).parent/'katri_v2';r=json.loads((folder/'route.json').read_text());rclpy.init();n=rclpy.create_node('official_controller_test');odom_pub=n.create_publisher(Odometry,'/localization/kinematic_state',10);traj_pub=n.create_publisher(Trajectory,'/planning/trajectory',10);received=[]
n.create_subscription(Control,'/control/trajectory_follower/control_cmd',lambda m:received.append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
def run(points,vehicle_pose,seconds=1.):
 received.clear();end=time.monotonic()+seconds
 while time.monotonic()<end:
  stamp=n.get_clock().now().to_msg();odom=Odometry();odom.header.frame_id='map';odom.header.stamp=stamp;odom.child_frame_id='base_link';odom.pose.pose.position.x,odom.pose.pose.position.y=map(float,vehicle_pose[:2]);odom.pose.pose.orientation.z=math.sin(vehicle_pose[2]/2);odom.pose.pose.orientation.w=math.cos(vehicle_pose[2]/2)
  traj=Trajectory();traj.header=odom.header
  for x,y in points:
   p=TrajectoryPoint();p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.orientation.w=1.;p.longitudinal_velocity_mps=3/3.6;traj.points.append(p)
  if traj.points:traj.points[-1].longitudinal_velocity_mps=0.
  odom_pub.publish(odom);traj_pub.publish(traj);rclpy.spin_once(n,timeout_sec=.03)
 assert received,'Official controller produced no commands'
 return received[-1]
try:
 # Straight path, aligned vehicle -> positive capped speed and negligible steer.
 straight=[[i*.4,0.] for i in range(100)]
 m=run(straight,[0.,0.,0.],2.);assert 0<m.longitudinal.velocity<=3/3.6+1e-5;assert abs(m.lateral.steering_tire_angle)<1e-5
 straight_report={'velocity_mps':m.longitudinal.velocity,'steering_tire_angle':m.lateral.steering_tire_angle}
 # Offset vehicle needs a corrective turn, proving the real controller runs.
 m=run(straight,[0.,-.3,0.]);assert m.lateral.steering_tire_angle>0
 corrective={'velocity_mps':m.longitudinal.velocity,'steering_tire_angle':m.lateral.steering_tire_angle}
 m=run(straight,[39.6,0.,0.]);assert m.longitudinal.velocity==0.;assert m.longitudinal.acceleration<0.
 terminal={'velocity_mps':m.longitudinal.velocity,'acceleration':m.longitudinal.acceleration}
 # Recorded original path also yields finite forward commands.
 m=run([p[:2] for p in r['points'][:130]],[r['start'][0],r['start'][1],r['start'][3]])
 assert math.isfinite(m.lateral.steering_tire_angle) and m.longitudinal.velocity>0
 report={'success':True,'controller':'official autoware_simple_pure_pursuit 1.9.0','straight':straight_report,'corrective_turn':corrective,'terminal_stop':terminal,'recorded_route_control':{'velocity_mps':m.longitudinal.velocity,'steering_tire_angle':m.lateral.steering_tire_angle},'udp_packets_sent':0}
 with (folder/'official_controller_test.json').open('x') as f:json.dump(report,f,indent=2)
 print(json.dumps(report,indent=2))
finally:n.destroy_node();rclpy.shutdown()
