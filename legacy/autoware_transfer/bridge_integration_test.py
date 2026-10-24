#!/usr/bin/env python3
"""Exercise the real ROS bridge against an isolated UDP receiver, not MORAI."""
import json,math,os,socket,struct,time,subprocess,signal
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from autoware_planning_msgs.msg import LaneletRoute,LaneletSegment,LaneletPrimitive
if os.environ.get('ROS_DOMAIN_ID')!='88':raise SystemExit('Requires domain 88')
folder=Path(__file__).parent/'katri_v2';route=json.loads((folder/'route.json').read_text());sink=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sink.bind(('127.0.0.1',0));sink.setblocking(False);port=sink.getsockname()[1]
log=(folder/'bridge_integration.log').open('x');bridge=subprocess.Popen(['python3',str(Path(__file__).parent/'control_bridge.py'),'--drive-enabled','--test-sink-port',str(port)],stdout=log,stderr=log)
rclpy.init();n=rclpy.create_node('bridge_safety_test');odom_pub=n.create_publisher(Odometry,'/localization/kinematic_state',10);status_pub=n.create_publisher(String,'/morai_transfer/simulator_status',10);route_pub=n.create_publisher(LaneletRoute,'/mission_planner/route',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL));client=n.create_client(Trigger,'/morai_transfer/start');packets=[];mid=1;offset=0.;emit=True
m=LaneletRoute();m.header.frame_id='map'
for ident in route['lanelet_ids']:
 prim=LaneletPrimitive(id=ident,primitive_type='lane');m.segments.append(LaneletSegment(preferred_primitive=prim,primitives=[prim]))
def tick():
 if not emit:return
 p=Odometry();p.header.frame_id='map';p.child_frame_id='base_link';p.header.stamp=n.get_clock().now().to_msg();p.pose.pose.position.x=route['start'][0]+offset;p.pose.pose.position.y=route['start'][1];p.pose.pose.position.z=route['start'][2];p.pose.pose.orientation.z=math.sin(route['start'][3]/2);p.pose.pose.orientation.w=math.cos(route['start'][3]/2);odom_pub.publish(p);status_pub.publish(String(data=json.dumps({'map_id':mid,'packet_length':245,'fault':None})))
 try:
  while True:packets.append(sink.recvfrom(4096)[0])
 except BlockingIOError:pass
n.create_timer(.03,tick)
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
 # Drain UDP even if status emissions are disabled.
 try:
  while True:packets.append(sink.recvfrom(4096)[0])
 except BlockingIOError:pass
def start():
 packets.clear();f=client.call_async(Trigger.Request());end=time.monotonic()+3
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
 assert f.done();return f.result()
def moving(p):return struct.unpack_from('<BBBfffff',p,30)[2]==2
def braking(p):return struct.unpack_from('<BBBfffff',p,30)[6]==1.
try:
 assert client.wait_for_service(timeout_sec=10);spin(1.5)
 assert not packets,'Drive-enabled bridge sent packets without explicit start'
 res=start();assert not res.success,'Bridge started without accepted Autoware route'
 route_pub.publish(m);spin(.5);res=start();assert res.success,res.message;spin(.4)
 assert any(moving(p) for p in packets),'No commands reached the isolated test sink'
 active_count=len(packets)
 # Loss of MORAI status must stop even if official controller repeats commands.
 packets.clear();emit=False;spin(.7);assert any(braking(p) for p in packets),'No brake on stale status';stale=True
 emit=True;spin(.3);res=start();assert res.success,res.message;spin(.3)
 # Map ID mismatch must stop.
 packets.clear();mid=2;spin(.3);assert any(braking(p) for p in packets),'No brake on map switch';map_change=True
 mid=1;spin(.3);res=start();assert res.success,res.message;spin(.3)
 # Teleport away from the route must stop rather than retarget another link.
 packets.clear();offset=30.;spin(.3);assert any(braking(p) for p in packets),'No brake on position jump';jump=True
 report={'success':True,'test_sink_port':port,'production_port_used':False,'no_commands_before_start':True,'missing_route_start_rejected':True,'active_command_packets':active_count,'status_loss_brake':stale,'map_change_brake':map_change,'position_jump_brake':jump}
 with (folder/'bridge_safety_test.json').open('x') as f:json.dump(report,f,indent=2)
 print(json.dumps(report,indent=2))
finally:
 bridge.send_signal(signal.SIGINT)
 try:bridge.wait(timeout=5)
 except subprocess.TimeoutExpired:bridge.kill();bridge.wait()
 log.close();sink.close();n.destroy_node();rclpy.shutdown()
