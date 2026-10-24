#!/usr/bin/env python3
"""Import original link sequence into the real Autoware Mission Planner."""
import argparse,json,math,time,uuid,os
from pathlib import Path

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--map-dir',type=Path,default=Path(__file__).parent/'katri_v2');p.add_argument('--test-start',action='store_true',help='Publish synthetic stationary odometry; isolated domain 87 only');p.add_argument('--report',type=Path);a=p.parse_args()
 if a.test_start and os.environ.get('ROS_DOMAIN_ID')!='87':p.error('--test-start requires ROS_DOMAIN_ID=87')
 if a.report and a.report.exists():p.error('Report already exists')
 import rclpy
 from rclpy.qos import QoSProfile,DurabilityPolicy
 from nav_msgs.msg import Odometry
 from autoware_planning_msgs.msg import LaneletPrimitive,LaneletSegment,RouteState,LaneletRoute
 from autoware_planning_msgs.srv import SetLaneletRoute
 from autoware_adapi_v1_msgs.msg import OperationModeState
 route=json.loads((a.map_dir/'route.json').read_text());rclpy.init();n=rclpy.create_node('morai_route_import');state=[None];odom=[None];received=[None];odom_rx=[0.]
 qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 n.create_subscription(RouteState,'/mission_planner/state',lambda m:state.__setitem__(0,m.state),qos)
 def on_odom(m):odom[0]=m;odom_rx[0]=time.monotonic()
 n.create_subscription(Odometry,'/localization/kinematic_state',on_odom,10)
 n.create_subscription(LaneletRoute,'/mission_planner/route',lambda m:received.__setitem__(0,m),qos)
 def pose(target,values):
  target.position.x,target.position.y,target.position.z=map(float,values[:3]);target.orientation.z=math.sin(values[3]/2);target.orientation.w=math.cos(values[3]/2)
 if a.test_start:
  op=n.create_publisher(OperationModeState,'/system/operation_mode/state',qos);pub=n.create_publisher(Odometry,'/localization/kinematic_state',10)
  def tick():
   m=Odometry();m.header.frame_id='map';m.child_frame_id='base_link';m.header.stamp=n.get_clock().now().to_msg();pose(m.pose.pose,route['start']);pub.publish(m)
   mode=OperationModeState();mode.mode=OperationModeState.STOP;mode.stamp=m.header.stamp;op.publish(mode)
  timer=n.create_timer(.1,tick)
 def wait(pred,timeout=20):
  end=time.monotonic()+timeout
  while rclpy.ok() and not pred() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
  if not pred():raise RuntimeError('Timeout waiting for Mission Planner/map/odometry')
 try:
  client=n.create_client(SetLaneletRoute,'/mission_planner/set_lanelet_route')
  if not client.wait_for_service(timeout_sec=20):raise RuntimeError('Mission Planner service missing')
  wait(lambda:state[0] is not None and state[0]!=RouteState.INITIALIZING and odom[0] is not None)
  if state[0]!=RouteState.UNSET:raise RuntimeError('Existing route preserved. Restart preview or clear it manually.')
  if time.monotonic()-odom_rx[0]>.5:raise RuntimeError('Vehicle status is stale')
  pos=odom[0].pose.pose.position
  q=odom[0].pose.pose.orientation;heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  if abs((heading-route['start'][3]+math.pi)%(2*math.pi)-math.pi)>math.pi/4:raise RuntimeError('Vehicle heading must match original route start within 45 degrees')
  if math.hypot(pos.x-route['start'][0],pos.y-route['start'][1])>3:raise RuntimeError('Vehicle must be within 3m of original route start')
  req=SetLaneletRoute.Request();req.header.frame_id='map';req.header.stamp=n.get_clock().now().to_msg();pose(req.goal_pose,route['goal']);req.uuid.uuid=list(uuid.uuid4().bytes)
  for ident in route['lanelet_ids']:
   prim=LaneletPrimitive(id=ident,primitive_type='lane');req.segments.append(LaneletSegment(preferred_primitive=prim,primitives=[prim]))
  future=client.call_async(req);wait(future.done);response=future.result()
  if not response.status.success:raise RuntimeError(f'Rejected: {response.status.code} {response.status.message}')
  wait(lambda:received[0] is not None and list(received[0].uuid.uuid)==list(req.uuid.uuid))
  actual=[s.preferred_primitive.id for s in received[0].segments]
  if actual!=route['lanelet_ids']:raise RuntimeError('Published lanelet sequence differs from original route')
  report={'success':True,'test_start':a.test_start,'route_lanelets':len(actual),'exact_link_order_preserved':True,'published_lanelet_ids':actual,'vehicle_control_sent':False}
  if a.report:
   with a.report.open('x') as f:json.dump(report,f,indent=2)
  print(json.dumps(report,indent=2));return 0
 except RuntimeError as e:print(str(e));return 1
 finally:
  n.destroy_node()
  rclpy.try_shutdown()
if __name__=='__main__':raise SystemExit(main())
