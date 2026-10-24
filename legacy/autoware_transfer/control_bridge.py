#!/usr/bin/env python3
"""Recorded trajectory -> official Autoware control -> opt-in MORAI UDP."""
import argparse,json,math,socket,struct,time,os
from pathlib import Path
import numpy as np

def packet(speed_mps,tire_angle,stop=False,status_length=245,steer_sign=-1,max_steer_deg=36.25):
 """Autoware radians/m/s -> MORAI normalized steering/km/h velocity mode."""
 if not all(math.isfinite(v) for v in (speed_mps,tire_angle)):raise ValueError('Nonfinite control')
 steering=max(-1.,min(1.,steer_sign*tire_angle/math.radians(max_steer_deg)))
 payload=struct.pack('<BBBfffff',2,4,1 if stop else 2,0. if stop else max(0.,min(3.,speed_mps*3.6)),0.,0.,1. if stop else 0.,0. if stop else steering)
 if status_length==245:payload+=struct.pack('<f',0.)
 elif status_length!=181:raise ValueError('Unsupported MORAI status length')
 return b'#MoraiCtrlCmd$'+struct.pack('<I',len(payload))+bytes(12)+payload+b'\r\n'

class RouteWindow:
 def __init__(self,route):
  self.xyz=np.asarray(route['points'],float);self.yaw=np.asarray(route['yaw'],float);self.xy=self.xyz[:,:2]
  self.vec=np.diff(self.xy,axis=0);self.length=np.linalg.norm(self.vec,axis=1)
  if np.any(self.length<1e-6):raise ValueError('Duplicate route point')
  self.arc=np.r_[0.,np.cumsum(self.length)];self.progress=None;self.last_xy=None
 def update(self,x,y,yaw,speed,dt):
  pos=np.array([x,y]);full=self.progress is None
  if self.last_xy is not None and np.linalg.norm(pos-self.last_xy)>max(2.,abs(speed)*dt+1.):raise ValueError('Position jumped')
  low=0 if full else max(0,int(np.searchsorted(self.arc,self.progress))-3)
  high=len(self.vec) if full else min(len(self.vec),int(np.searchsorted(self.arc,self.progress+max(3.,abs(speed)*dt+1.)))+1)
  v=self.vec[low:high];a=self.xy[low:high];length=self.length[low:high]
  t=np.clip(np.sum((pos-a)*v,axis=1)/(length**2),0.,1.);q=a+t[:,None]*v;distance=np.linalg.norm(q-pos,axis=1)
  error=np.abs((np.arctan2(v[:,1],v[:,0])-yaw+math.pi)%(2*math.pi)-math.pi)
  allowed=(distance<=2.) & (error<=math.pi/4)
  if not np.any(allowed):raise ValueError(f'Route alignment failed (nearest {float(distance.min()):.1f}m)')
  score=distance+.5*error;score[~allowed]=np.inf;i=int(np.argmin(score));progress=self.arc[low+i]+t[i]*length[i]
  if self.progress is not None and progress<self.progress-1.:raise ValueError('Wrong route direction')
  self.progress=progress if full else max(self.progress,progress);self.last_xy=pos
  return self.progress
 def indices(self):
  progress=self.progress or 0.;lo=max(0,int(np.searchsorted(self.arc,progress))-3);hi=min(len(self.xyz),int(np.searchsorted(self.arc,progress+50.))+1)
  return list(range(lo,hi))

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--drive-enabled',action='store_true');p.add_argument('--map-dir',type=Path,default=Path(__file__).parent/'katri_v2');p.add_argument('--steer-sign',type=int,choices=(-1,1),default=-1);p.add_argument('--max-steer-deg',type=float,default=36.25);p.add_argument('--test-sink-port',type=int,help=argparse.SUPPRESS);a=p.parse_args()
 if a.test_sink_port and (os.environ.get('ROS_DOMAIN_ID')!='88' or a.test_sink_port==9093 or not 1024<=a.test_sink_port<=65535):p.error('Test UDP sink requires isolated domain 88 and a non-MORAI port')
 destination=('127.0.0.1',a.test_sink_port or 9093)
 if not math.isfinite(a.max_steer_deg) or a.max_steer_deg<=0:p.error('Invalid max steering')
 import rclpy
 from rclpy.qos import QoSProfile,DurabilityPolicy
 from autoware_control_msgs.msg import Control
 from autoware_planning_msgs.msg import Trajectory,TrajectoryPoint,LaneletRoute
 from nav_msgs.msg import Odometry
 from std_msgs.msg import String
 from std_srvs.srv import Trigger
 from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue
 route=json.loads((a.map_dir/'route.json').read_text());window=RouteWindow(route);rclpy.init();n=rclpy.create_node('morai_autoware_control_bridge');qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 pub=n.create_publisher(Trajectory,'/planning/trajectory',10);diag=n.create_publisher(DiagnosticArray,'/morai_transfer/status',10)
 sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
 odom=None;odom_rx=0.;cmd=None;cmd_rx=0.;status=None;status_rx=0.;active=False;started_at=0.;reason='PREVIEW: no simulator commands';expected_map=None;accepted=False;last_tick=time.monotonic();command_speed=0.;brake_until=0.
 def on_odom(m):
  nonlocal odom,odom_rx
  odom=m;odom_rx=time.monotonic()
 def on_cmd(m):
  nonlocal cmd,cmd_rx
  cmd=m;cmd_rx=time.monotonic()
 def on_status(m):
  nonlocal status,status_rx
  status=json.loads(m.data);status_rx=time.monotonic()
 def on_route(m):
  nonlocal accepted,active,reason,brake_until
  accepted=[s.preferred_primitive.id for s in m.segments]==route['lanelet_ids']
  if not accepted and active:active=False;reason='Route changed: stopped';brake_until=time.monotonic()+1.
 n.create_subscription(Odometry,'/localization/kinematic_state',on_odom,10);n.create_subscription(Control,'/control/trajectory_follower/control_cmd',on_cmd,10);n.create_subscription(String,'/morai_transfer/simulator_status',on_status,10);n.create_subscription(LaneletRoute,'/mission_planner/route',on_route,qos)
 def stop(reason_text):
  nonlocal active,reason,command_speed,brake_until
  if active:brake_until=time.monotonic()+1.
  active=False;command_speed=0.;reason=reason_text
 def values():
  if odom is None:raise ValueError('No vehicle odometry')
  q=odom.pose.pose.orientation;pos=odom.pose.pose.position;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));return pos.x,pos.y,yaw,odom.twist.twist.linear.x
 def fresh():
  now=time.monotonic()
  if odom is None or now-odom_rx>.3 or status is None or now-status_rx>.3:raise ValueError('Vehicle status lost/stale')
  stamp=odom.header.stamp
  if abs(n.get_clock().now().nanoseconds/1e9-(stamp.sec+stamp.nanosec/1e9))>.3:raise ValueError('Odometry timestamp stale')
  if status.get('fault'):raise ValueError(status['fault'])
 def start(req,res):
  nonlocal active,reason,window,expected_map,command_speed,brake_until,started_at
  try:
   if not a.drive_enabled:raise ValueError('Restart with --drive-enabled to permit MORAI commands')
   fresh()
   if not accepted:raise ValueError('Import original route into Mission Planner first')
   if cmd is None or time.monotonic()-cmd_rx>.3:raise ValueError('Autoware control missing')
   window=RouteWindow(route);window.update(*values(),.05);expected_map=status['map_id'];command_speed=max(0.,min(3/3.6,values()[3]));active=True;started_at=time.monotonic();brake_until=0.;reason='ACTIVE: official Autoware Simple Pure Pursuit, <=3km/h';res.success=True
  except ValueError as e:reason=str(e);res.success=False
  res.message=reason;return res
 def stop_srv(req,res):stop('Stopped by user');res.success=True;res.message=reason;return res
 n.create_service(Trigger,'/morai_transfer/start',start);n.create_service(Trigger,'/morai_transfer/stop',stop_srv)
 def tick():
  nonlocal last_tick,reason,command_speed
  now=time.monotonic();dt=min(.2,max(.001,now-last_tick));last_tick=now
  if active:
   try:
    fresh()
    if status['map_id']!=expected_map:raise ValueError('Map changed')
    window.update(*values(),dt)
    if window.arc[-1]-window.progress<.6:raise ValueError('FINISHED')
    if cmd is None or now-cmd_rx>.3:raise ValueError('Autoware controller lost')
    command_stamp=cmd.stamp.sec+cmd.stamp.nanosec/1e9
    if abs(n.get_clock().now().nanoseconds/1e9-command_stamp)>.3:raise ValueError('Autoware command timestamp stale')
    requested=float(cmd.longitudinal.velocity);angle=float(cmd.lateral.steering_tire_angle)
    if not math.isfinite(requested) or not math.isfinite(angle) or requested<0:raise ValueError('Invalid control command')
    command_speed=min(requested,3/3.6,command_speed+dt)
    if requested<=0:raise ValueError('Autoware requested stop')
    if now-started_at>.15:sock.sendto(packet(command_speed,angle,status_length=status['packet_length'],steer_sign=a.steer_sign,max_steer_deg=a.max_steer_deg),destination)
   except ValueError as e:stop(str(e))
  if a.drive_enabled and not active and now<brake_until:
   sock.sendto(packet(0.,0.,True,status_length=status['packet_length'] if status else 245),destination)
  traj=Trajectory();traj.header.frame_id='map';traj.header.stamp=n.get_clock().now().to_msg()
  for i in window.indices():
   point=TrajectoryPoint();point.pose.position.x,point.pose.position.y,point.pose.position.z=map(float,window.xyz[i]);point.pose.orientation.z=math.sin(window.yaw[i]/2);point.pose.orientation.w=math.cos(window.yaw[i]/2)
   remaining=float(window.arc[-1]-window.arc[i]);point.longitudinal_velocity_mps=float(min(3/3.6,math.sqrt(max(0.,2*.5*remaining))));traj.points.append(point)
  pub.publish(traj)
  msg=DiagnosticArray();msg.header.stamp=traj.header.stamp;state=DiagnosticStatus();state.name='morai_autoware_transfer';state.level=DiagnosticStatus.OK if active else DiagnosticStatus.WARN;state.message=reason;state.values=[KeyValue(key='drive_enabled',value=str(a.drive_enabled)),KeyValue(key='active',value=str(active)),KeyValue(key='route_accepted',value=str(accepted))];msg.status=[state];diag.publish(msg)
 n.create_timer(.05,tick)
 print('Autoware trajectory/control bridge. start=/morai_transfer/start; drive_enabled='+str(a.drive_enabled),flush=True)
 try:rclpy.spin(n)
 except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
 finally:
  if active and a.drive_enabled:
   for _ in range(5):sock.sendto(packet(0.,0.,True,status_length=status['packet_length'] if status else 245),destination)
  sock.close();n.destroy_node()
  rclpy.try_shutdown()
if __name__=='__main__':main()
