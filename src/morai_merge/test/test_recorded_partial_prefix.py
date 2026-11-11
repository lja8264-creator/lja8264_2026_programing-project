"""Recorded first brake: keep the uncertain fragment, drive a checked prefix."""
import base64,copy,gzip,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest,rclpy
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Point
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import CmdAndPoseVel,LocalPlan,RoutePlan,TrackedObstacles
from morai_merge.executor import MergePathExecutor
from morai_merge.execution_bundle import pack_bundle
from morai_merge.merge_motion import MergeMotionValidator
from morai_navigation.lattice_inspection import InspectionConfig
from test_merge_node import Capture


@pytest.fixture
def recorded_executor(request):
    filename=getattr(request,'param','partial_static_brake_20261111.json.gz')
    data=json.loads(gzip.decompress((Path(__file__).parent/'fixtures'/filename).read_bytes()))
    root=Path(__file__).resolve().parents[3]
    rclpy.init(args=['--ros-args','--params-file',str(root/'src/morai_bringup/config/lattice_follow.yaml'),
        '-p','map_path:='+str(root/'src/morai_navigation/maps/katri'),'-p','max_speed_kmh:=60.0',
        '-p','fixed_cruise_speed:=true','-p','speed_sign_highway_enabled:=true'])
    node=MergePathExecutor();node.get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=round(data['now']*1e9)))
    node.output=Capture();node.status_pub=Capture()
    node.on_route(deserialize_message(base64.b64decode(data['route']),RoutePlan))
    node.on_state(deserialize_message(base64.b64decode(data['state']),CmdAndPoseVel))
    node.road_speed.on_mode(String(data=json.dumps(data['road'])))
    scene=deserialize_message(base64.b64decode(data['scene']),TrackedObstacles)
    plan=deserialize_message(base64.b64decode(data['plan']),LocalPlan)
    try:yield node,plan,scene
    finally:node.destroy_node();rclpy.shutdown()


def test_recorded_static_partial_remains_present_but_no_longer_causes_instant_stop(recorded_executor):
    node,plan,scene=recorded_executor
    original=copy.deepcopy(scene)
    node.queue_execution_bundle(String(data=pack_bundle(plan,scene)));node.tick()
    assert scene==original
    assert any(ob.id==10 and ob.partial_observation and not ob.motion_verified for ob in node.objects.objects)
    status=json.loads(node.status_pub.msg.data)
    assert node.output.msg.valid and not node.output.msg.blocked,status
    assert node.output.msg.status.endswith(':BRAKING_PREFIX')
    evidence=status['collision_braking_prefix']
    assert evidence['model']=='MERGE_TIME_ALIGNED_EXECUTION_PREFIX' and evidence['accepted']
    assert 48<evidence['first_collision_station_m']<55
    assert 0<len(node.output.msg.poses)<len(plan.poses)
    assert 0<node.output.msg.target_speed_mps<=plan.target_speed_mps


def test_same_recorded_scene_still_blocks_a_partial_object_on_current_body(recorded_executor):
    node,plan,scene=recorded_executor
    obstacle=next(ob for ob in scene.objects if ob.id==10)
    x=node.state.pose.position.x;y=node.state.pose.position.y
    obstacle.occupied_footprint=[Point(x=x+a,y=y+b)for a,b in [(-1.,-1.),(1.,-1.),(1.,1.),(-1.,1.)]]
    obstacle.pose.position.x=x;obstacle.pose.position.y=y
    node.queue_execution_bundle(String(data=pack_bundle(plan,scene)));node.tick()
    assert node.output.msg.blocked and not node.output.msg.valid
    assert 'CURRENT_BODY_OCCUPIED'in node.output.msg.status


@pytest.mark.parametrize('recorded_executor',['committed_entry_20261111.json.gz'],indirect=True)
def test_recorded_merge_keeps_the_identical_curve_across_the_first_entry_error(recorded_executor):
    from morai_merge.connector import crop_committed,tracking_margin
    from morai_merge.execution_context import decode_execution
    node,plan,scene=recorded_executor
    node.queue_execution_bundle(String(data=pack_bundle(plan,scene)));node.tick()
    pose=np.array([node.state.pose.position.x,node.state.pose.position.y,
        2*np.arctan2(node.state.pose.orientation.z,node.state.pose.orientation.w),node.state.twist.linear.x])
    path=crop_committed(dict(xy=node.geometry[0],yaw=node.geometry[1],global_follow=False),pose)
    margin=tracking_margin(path,pose)
    assert .52<margin['lateral_error_m']<.54 and margin['heading_error_rad']<.04
    objects,_=decode_execution(node.objects,node.get_clock().now().nanoseconds/1e9,node.frame,node.route.map_id)
    assert node.validator.base.validate(path,pose,node.validator._parts(objects)[1])==(False,'ENTRY_MISMATCH')
    assert node.output.msg.valid and not node.output.msg.blocked,json.loads(node.status_pub.msg.data)
    expected=[[p.pose.position.x,p.pose.position.y]for p in plan.poses]
    assert np.array_equal(node.geometry[0],expected)
    assert node.validator.committed_tracking
    assert node.output.msg.target_speed_mps==pytest.approx(plan.target_speed_mps)


@pytest.mark.parametrize('recorded_executor',['committed_entry_20261111.json.gz'],indirect=True)
def test_first_merge_candidate_cannot_fall_back_to_the_previously_checked_ramp(recorded_executor):
    import time
    node,plan,scene=recorded_executor
    ramp=copy.deepcopy(plan);ramp.status='FOLLOW_GLOBAL'
    node.last_validated=(ramp,(np.zeros((3,2)),np.zeros(3)),time.monotonic())
    node.validated_candidate=ramp
    node.on_objects(scene);node.on_candidate(plan)
    assert node.last_validated is None and node.validated_candidate is None


@pytest.mark.parametrize('recorded_executor',['committed_entry_20261111.json.gz'],indirect=True)
def test_committed_tracking_still_checks_an_obstacle_on_the_actual_body(recorded_executor):
    node,plan,scene=recorded_executor
    obstacle=scene.objects[0];x=node.state.pose.position.x;y=node.state.pose.position.y
    obstacle.occupied_footprint=[Point(x=x+a,y=y+b)for a,b in [(-1.,-1.),(1.,-1.),(1.,1.),(-1.,1.)]]
    obstacle.pose.position.x=x;obstacle.pose.position.y=y
    obstacle.velocity.x=0.;obstacle.velocity.y=0.
    node.queue_execution_bundle(String(data=pack_bundle(plan,scene)));node.tick()
    assert node.output.msg.blocked and not node.output.msg.valid
    assert 'CURRENT_BODY_OCCUPIED'in node.output.msg.status


@pytest.mark.parametrize('lateral,expected',[(3.,True),(1.8,False)])
def test_merge_current_body_uses_physical_margin_without_path_sample_reserve(lateral,expected):
    cfg=InspectionConfig(front=3.5,rear=1.2,half_width=1.05,margin=.25,step=.5)
    base=SimpleNamespace(cfg=cfg,validate=lambda *args:(True,'VALID'))
    validator=MergeMotionValidator(base);validator.enabled=True;validator.target_mps=10.
    x=np.arange(0.,30.01,.25);path=dict(xy=np.c_[x,np.zeros(len(x))],yaw=np.zeros(len(x)))
    polygon=np.array([[-2.,lateral-1.045],[3.76,lateral-1.045],[3.76,lateral+1.045],[-2.,lateral+1.045]])
    actor=dict(id=0x40000001,center=np.r_[polygon.mean(axis=0),1.],size=np.array([5.76,2.09,1.5]),yaw=0.,
        polygon=polygon,velocity=np.array([20.,0.]),velocity_uncertainty=0.,extra_padding=.25)
    valid,reason=validator.validate(path,np.array([0.,0.,0.,10.]),[actor])
    assert valid is expected,reason
    if not expected:assert reason=='CURRENT_BODY_OCCUPIED'
