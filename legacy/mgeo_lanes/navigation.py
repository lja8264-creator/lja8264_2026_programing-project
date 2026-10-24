"""RViz goal routing and opt-in MORAI simulator following. No perception."""
import sys,math,socket,json,time,struct
from pathlib import Path
import numpy as np
from planner import Planner
from speed_profile import SpeedProfile
from geometry_msgs.msg import PoseStamped, PoseArray
from nav_msgs.msg import Path as RosPath
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile,DurabilityPolicy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'__pycache__/camera'))
from linetrack1 import Follower
from practice1 import ctrl_packet

class Navigation:
 def __init__(self,node,map_path,drive_enabled,speed=50.,corner_speed=20.):
  if not math.isfinite(speed) or not 0<speed<=50:raise ValueError("Speed must be 0 < km/h <= 50")
  if not math.isfinite(corner_speed) or not 0<corner_speed<=speed:raise ValueError("Corner speed must be positive and <= cruise speed")
  self.speed=speed;self.corner_speed=corner_speed;self.profile=None;self.command_speed=0.
  self.node=node;self.planner=Planner(map_path/'link_set.json');self.enabled=drive_enabled
  self.pose=None;self.rx=0.;self.map_id=None;self.plan_map=None;self.follower=None;self.active=False;self.last=time.monotonic();self.reason='WAIT GOAL'
  self.waypoints=[];self.plan_xy=None;self.plan_links=[];self.plan_nodes=[];self.started=False
  self.packet_length=245
  self.sender=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
  self.pub=node.create_publisher(RosPath,'/mgeo/planned_path',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.waypoint_pub=node.create_publisher(PoseArray,'/mgeo/waypoints',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
  self.clear_srv=node.create_service(Trigger,'/mgeo/clear_route',self.clear_route)
  self.sub=node.create_subscription(PoseStamped,'/goal_pose',self.goal,10)
  self.start_srv=node.create_service(Trigger,'/mgeo/start',self.start)
  self.stop_srv=node.create_service(Trigger,'/mgeo/stop',self.stop)
  self.status_srv=node.create_service(Trigger,'/mgeo/status',self.status)
  self.timer=node.create_timer(.05,self.tick)
 def update(self,pose,speed,map_id,packet_length):self.packet_length=packet_length;self.pose=np.array([pose[0],pose[1],pose[3],speed]);self.rx=time.monotonic();self.map_id=map_id
 def packet(self,speed,steer,stop):
  legacy=ctrl_packet(speed,steer,stop)
  if self.packet_length==181:return legacy
  payload=legacy[30:-2]+struct.pack('<f',0.)
  return b'#MoraiCtrlCmd$'+struct.pack('<I',len(payload))+bytes(12)+payload+b'\r\n'
 def brake(self):
  if self.active:self.sender.sendto(self.packet(0,0,True),('127.0.0.1',9093))
  self.active=False
 def goal(self,msg):
  try:
   if self.started:raise ValueError('Route already started; stop and call /mgeo/clear_route before editing')
   if self.waypoints and self.map_id!=self.plan_map:raise ValueError('Map changed; call /mgeo/clear_route')
   if msg.header.frame_id!='mgeo_local':raise ValueError('Goal must be in mgeo_local frame')
   if self.pose is None or time.monotonic()-self.rx>.3:raise ValueError('Vehicle status missing')
   q=msg.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
   target=[msg.pose.position.x,msg.pose.position.y,yaw]
   if not np.isfinite(target).all():raise ValueError('Invalid goal')
   origin=self.waypoints[-1] if self.waypoints else self.pose
   segment,ids=self.planner.route(origin,target)
   xy=segment if self.plan_xy is None else np.vstack([self.plan_xy,segment[1:]])
   links=self.plan_links+ids
   nodes=self.plan_nodes+list(self.planner.last_nodes)
   route=np.column_stack([xy,np.zeros(len(xy)),np.full(len(xy),self.map_id)])
   self.follower=Follower(route,speed=self.speed);self.plan_map=self.map_id
   self.profile=SpeedProfile(xy,self.speed,self.corner_speed)
   path=RosPath();path.header.frame_id='mgeo_local';path.header.stamp=self.node.get_clock().now().to_msg()
   for x,y in xy:
    p=PoseStamped();p.header=path.header;p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.position.z=0.;p.pose.orientation.w=1.;path.poses.append(p)
   self.plan_xy=xy;self.plan_links=links;self.plan_nodes=nodes;self.waypoints.append(target)
   self.pub.publish(path);self.publish_waypoints()
   self.reason=f'READY {len(self.waypoints)} waypoints; Dijkstra; call /mgeo/start'
   out=Path(__file__).with_name('last_plan.json');out.write_text(json.dumps({'algorithm':'dijkstra','nodes':nodes,'links':links,'waypoints':self.waypoints,'points':xy.tolist(),'frame':'mgeo_local','goal':target},indent=2))
  except ValueError as exc:self.reason=str(exc)
  self.node.get_logger().info(self.reason)
 def publish_waypoints(self):
  msg=PoseArray();msg.header.frame_id='mgeo_local';msg.header.stamp=self.node.get_clock().now().to_msg()
  for x,y,yaw in self.waypoints:
   p=PoseStamped().pose;p.position.x=float(x);p.position.y=float(y)
   p.orientation.z=math.sin(yaw/2);p.orientation.w=math.cos(yaw/2);msg.poses.append(p)
  self.waypoint_pub.publish(msg)
 def clear_route(self,req,res):
  self.brake();self.follower=None;self.profile=None;self.plan_xy=None;self.plan_map=None
  self.waypoints=[];self.plan_links=[];self.plan_nodes=[];self.started=False
  path=RosPath();path.header.frame_id='mgeo_local';self.pub.publish(path);self.publish_waypoints()
  Path(__file__).with_name('last_plan.json').unlink(missing_ok=True)
  self.reason='WAIT GOAL: route cleared';res.success=True;res.message=self.reason;return res
 def status(self,req,res):
  res.success=True;res.message=f"{self.reason} | active={self.active} | drive_enabled={self.enabled} | status_age={time.monotonic()-self.rx:.2f}s";return res
 def start(self,req,res):
  if not self.enabled:res.message='Restart with --drive-enabled to allow simulator commands'
  elif self.follower is None or time.monotonic()-self.rx>.3:res.message='Valid plan and fresh status required'
  elif self.map_id!=self.plan_map:res.message='Map changed; plan again'
  elif self.follower.done or self.follower.fault:res.message='Plan again after finished/fault'
  else:self.active=True;self.started=True;self.command_speed=max(0.,self.pose[3]*3.6);res.success=True;res.message=f'Following at <={self.speed:g} km/h; no obstacles or traffic light handling'
  self.node.get_logger().info(res.message)
  return res
 def stop(self,req,res):self.brake();res.success=True;res.message='Stopped';return res
 def tick(self):
  now=time.monotonic();dt=min(.2,now-self.last);self.last=now
  if not self.active:return
  if now-self.rx>.3 or self.map_id!=self.plan_map:self.brake();self.reason='STATUS LOST / MAP CHANGED: stopped';return
  speed,steer,stop=self.follower.command(self.pose,self.map_id,dt)
  if not stop:
   speed=min(speed,self.profile.at(self.follower.progress),self.command_speed+1.0*dt*3.6)
   self.command_speed=speed
  else:self.command_speed=0.
  self.sender.sendto(self.packet(speed,steer,stop),('127.0.0.1',9093));self.reason=f"{self.follower.reason} target={speed:.1f} km/h (straight {self.speed:g}, corner {self.corner_speed:g})"
  if stop:self.active=False
 def close(self):self.brake();self.sender.close()
