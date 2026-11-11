import base64,copy,gzip,json,math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest,rclpy
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import CmdAndPoseVel,RoutePlan,LocalPlan,TrackedObstacles
from morai_merge.longitudinal_plan import speed_envelope,planned_arrival_times
from morai_merge.connector import connector,crop_committed
from morai_merge.geometry import Line
from morai_merge.execution_bundle import pack_bundle
from morai_merge.execution_context import decode_execution
from morai_merge.merge_motion import timed_motion_hits
from morai_merge.executor import MergePathExecutor
from morai_navigation.lattice_inspection import InspectionConfig
from test_merge_node import Capture


def test_connector_accounts_for_acceleration_without_exceeding_merge_end():
    line=Line([[-100.,0.],[500.,0.]])
    old=connector(line,[0.,3.5,0.,10.],200.)
    new=connector(line,[0.,3.5,0.,10.],200.,acceleration_mps2=2.,cruise_mps=110./3.6)
    assert old['transition_m']==35.
    assert new['transition_m']==pytest.approx(47.25)
    near=connector(line,[0.,3.5,0.,10.],42.,acceleration_mps2=2.,cruise_mps=110./3.6)
    assert near['transition_m']+5.<=42.


def test_receding_profile_accelerates_after_bend_and_stops_at_checked_end():
    path=connector(Line([[-100.,0.],[500.,0.]]),[0.,3.5,0.,8.],200.)
    arc,caps=speed_envelope(path,InspectionConfig(),110./3.6)
    assert caps[0]<caps[np.searchsorted(arc,40.)]
    assert caps[-1]==0.
    times=planned_arrival_times(arc,caps,8.,7.,8.,2.)
    assert np.all(np.diff(times)>=0.)
    assert np.interp(40.,arc,times)<40./7.


@pytest.fixture
def recorded_executor():
    root=Path(__file__).resolve().parents[3]
    data=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/merge_rear_false_stop_20261111.json.gz').read_bytes()))
    rclpy.init(args=['--ros-args','--params-file',str(root/'src/morai_bringup/config/lattice_follow.yaml'),
        '-p','map_path:='+str(root/'src/morai_navigation/maps/katri'),'-p','max_speed_kmh:=60.0',
        '-p','fixed_cruise_speed:=true','-p','speed_sign_highway_enabled:=true'])
    node=MergePathExecutor();node.output=Capture();node.status_pub=Capture()
    node.get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=round(data['now']*1e9)))
    read=lambda key,typ:deserialize_message(base64.b64decode(data[key]),typ)
    state=read('state',CmdAndPoseVel);route=read('route',RoutePlan)
    plan=read('plan',LocalPlan);objects=read('objects',TrackedObstacles)
    node.on_route(route);node.on_state(state);node.road_speed.on_mode(String(data=json.dumps(data['road'])))
    yield node,state,plan,objects,data['now']
    node.destroy_node();rclpy.shutdown()


def test_actual_first_stop_replays_without_a_false_rear_stop(recorded_executor):
    node,state,plan,objects,now=recorded_executor
    pose=np.array([state.pose.position.x,state.pose.position.y,
        2*math.atan2(state.pose.orientation.z,state.pose.orientation.w),state.twist.linear.x])
    path=crop_committed(dict(xy=np.array([[p.pose.position.x,p.pose.position.y]for p in plan.poses]),
        yaw=np.array([2*math.atan2(p.pose.orientation.z,p.pose.orientation.w)for p in plan.poses])),pose)
    decoded,_=decode_execution(objects,now,node.frame,1)
    rear=next(o for o in decoded if o['id']==0x40000001)
    # Original scalar-speed forecast recreated the recorded braking cause.
    assert timed_motion_hits(path,pose,[rear],node.cfg,plan.target_speed_mps).any()
    assert not timed_motion_hits(path,pose,[rear],node.cfg,plan.target_speed_mps,
        future_cruise_mps=110./3.6).any()
    original=copy.deepcopy(objects)
    node.queue_execution_bundle(String(data=pack_bundle(plan,objects)));node.tick()
    assert node.output.msg.valid and not node.output.msg.blocked,json.loads(node.status_pub.msg.data)
    assert node.output.msg.target_speed_mps==pytest.approx(plan.target_speed_mps)
    assert objects==original


def test_really_closing_rear_is_still_blocked_by_accelerating_forecast(recorded_executor):
    node,state,plan,objects,now=recorded_executor
    for ob in objects.objects:
        if ob.id in (0x40000001,10):
            ob.pose.position.y-=40.
            for p in ob.occupied_footprint:p.y-=40.
    node.queue_execution_bundle(String(data=pack_bundle(plan,objects)));node.tick()
    assert node.output.msg.blocked and not node.output.msg.valid
    assert 'COLLISION'in node.output.msg.status
