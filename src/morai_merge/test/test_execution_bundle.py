import base64,copy,gzip,json,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest,rclpy
from rclpy.time import Time
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import CmdAndPoseVel,RoutePlan,LocalPlan,TrackedObstacles
from morai_merge.execution_bundle import pack_bundle,unpack_bundle
from morai_merge.execution_context import mark_scope,decode_execution
from morai_merge.executor import MergePathExecutor
from morai_merge.connector import crop_committed
from test_merge_only_policy import merging
from test_coordinator import coordinator,feed
from test_simulator_objects import supplemented,supplement
from test_merge_node import Capture


@pytest.fixture
def pair(merging):
    n=merging;supplement(n,1000.1,[dict(id=3,x=79.6,vx=20.)]);n.tick()
    e=MergePathExecutor();e.output=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    e.on_route(n.route);e.on_state(n.state)
    yield n,e
    e.destroy_node()


def test_bundle_preserves_both_source_messages_and_decodes_atomically(pair):
    n,e=pair;candidate=copy.deepcopy(n.output.msg);objects=copy.deepcopy(n.execution_obstacles_pub.msg)
    encoded=String(data=pack_bundle(candidate,objects));e.queue_execution_bundle(encoded)
    assert e.candidate is None and e.objects is None
    e.tick()
    assert e.output.msg.valid,json.loads(e.status_pub.msg.data)
    assert e.objects==objects and candidate==n.output.msg
    assert e.bundle_generation==[candidate.header.stamp.sec,candidate.header.stamp.nanosec]
    assert e.validator.enabled and e.merge_scene_scope is not None
    assert not any(s.topic_name in ('/planning/local_plan_candidate','/safety/current_obstacles')for s in e.subscriptions)


def test_occupancy_scope_keeps_old_global_candidate_in_correct_merge_model(pair):
    n,e=pair;old=copy.deepcopy(n.output.msg);old.status='FOLLOW_GLOBAL'
    e.queue_execution_bundle(String(data=pack_bundle(old,n.execution_obstacles_pub.msg)));e.tick()
    assert e.output.msg.valid,json.loads(e.status_pub.msg.data)
    assert e.merge_candidate_tag is None and e.merge_scene_scope is not None and e.validator.enabled


def test_bundle_from_previous_route_cannot_replace_scene_or_refresh_heartbeat(pair):
    n,e=pair;e.on_objects(n.execution_obstacles_pub.msg);original=e.objects
    delayed=copy.deepcopy(n.output.msg);delayed.route_header.stamp.sec-=1
    e.merge_received_at=time.monotonic()-1.
    e.queue_execution_bundle(String(data=pack_bundle(delayed,n.execution_obstacles_pub.msg)));e.tick()
    assert e.objects is original and e.output.msg.blocked
    assert 'HEARTBEAT_STALE'in e.output.msg.status


def test_bad_bundle_cannot_start_execution(pair):
    n,e=pair;e.queue_execution_bundle(String(data='{"schema":1,"plan":"bad","objects":"bad"}'));e.tick()
    assert e.output.msg.blocked and 'INVALID_MERGE_EXECUTION_BUNDLE'in e.output.msg.status


def test_motion_proxy_direction_comes_from_same_occupancy_packet(pair):
    n,e=pair;msg=copy.deepcopy(n.objects)
    feed(n,1000.1,rear=(100.,20.));msg=copy.deepcopy(n.objects)
    msg.status='merge_proxy_ids=1'
    first,_=decode_execution(msg,1000.1,n.frame,1);assert first[0]['merge_direction_verified']
    msg.status='merge_proxy_ids=2';second,_=decode_execution(msg,1000.1,n.frame,1)
    e.validator.directional_ids={1}
    moving,_=e.validator._parts(second)
    assert not moving[0]['merge_direction_verified']


def test_coordinator_consumes_latest_sensor_batch_before_heavy_planning(merging):
    n=merging;supplement(n,1000.2);fresh=copy.deepcopy(n.objects)
    old=copy.deepcopy(fresh);old.header.stamp.sec=999;old.header.stamp.nanosec=800_000_000;n.on_objects(old)
    received=time.monotonic()-.02;n.merge_inputs.put('objects',fresh,received);n.tick()
    assert n.objects==fresh and n.objects_rx==received
    assert json.loads(n.control_status.msg.data)['canonical_input_age_s']<.05


def test_recorded_transition_rejects_generic_model_but_passes_bound_merge_model():
    data=json.loads(gzip.decompress((Path(__file__).parent/'fixtures/merge_transition_false_stop_20261111.json.gz').read_bytes()))
    root=Path(__file__).resolve().parents[3]
    rclpy.init(args=['--ros-args','--params-file',str(root/'src/morai_bringup/config/lattice_follow.yaml'),
        '-p','map_path:='+str(root/'src/morai_navigation/maps/katri'),'-p','max_speed_kmh:=60.0',
        '-p','fixed_cruise_speed:=true','-p','speed_sign_highway_enabled:=true'])
    e=None
    try:
        e=MergePathExecutor();e.get_clock=lambda:SimpleNamespace(now=lambda:Time(nanoseconds=round(data['now']*1e9)))
        e.output=Capture();e.status_pub=Capture()
        read=lambda key,typ:deserialize_message(base64.b64decode(data[key]),typ)
        state=read('state',CmdAndPoseVel);route=read('route',RoutePlan);objects=read('occupancy',TrackedObstacles);plan=read('local_last_valid',LocalPlan)
        e.on_route(route);e.on_state(state);e.road_speed.on_mode(String(data=json.dumps(data['road'])))
        q=state.pose.orientation;pose=np.array([state.pose.position.x,state.pose.position.y,
            2*np.arctan2(q.z,q.w),state.twist.linear.x])
        path=dict(xy=np.array([[p.pose.position.x,p.pose.position.y]for p in plan.poses]),
            yaw=np.array([2*np.arctan2(p.pose.orientation.z,p.pose.orientation.w)for p in plan.poses]),global_follow=True)
        decoded,_=decode_execution(objects,data['now'],state.header.frame_id,state.map_id)
        assert e.validator.base.validate(crop_committed(path,pose),pose,decoded)==(False,'FULL_BODY_COLLISION')
        mark_scope(objects,[route.header.stamp.sec,route.header.stamp.nanosec],False,23.)
        e.queue_execution_bundle(String(data=pack_bundle(plan,objects)));e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked,json.loads(e.status_pub.msg.data)
        assert e.validator.enabled and e.output.msg.target_speed_mps>0.
    finally:
        if e:e.destroy_node()
        rclpy.shutdown()


def test_fresh_bundle_is_consumed_by_staleness_retry(pair):
    n,e=pair
    old=copy.deepcopy(n.execution_obstacles_pub.msg)
    old.header.stamp.sec-=1
    e.on_objects(old)
    e._accept_merge_candidate(copy.deepcopy(n.output.msg),time.monotonic())
    e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,n.execution_obstacles_pub.msg)))
    assert e.refresh_aged_inputs(1000.1,999.1,False,True)
    assert e.objects==n.execution_obstacles_pub.msg
    assert e.bundle_generation==[n.output.msg.header.stamp.sec,n.output.msg.header.stamp.nanosec]


def test_retry_cannot_renew_expired_observations(pair):
    n,e=pair
    old=copy.deepcopy(n.execution_obstacles_pub.msg);old.header.stamp.sec-=1
    e.on_objects(old);e._accept_merge_candidate(copy.deepcopy(n.output.msg),time.monotonic())
    e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,old)))
    with pytest.raises(ValueError,match='Canonical obstacle input stale'):
        e.refresh_aged_inputs(1000.1,999.1,False,True)


def test_lattice_callback_coalesces_while_coordinator_is_busy(merging):
    n=merging;supplement(n,1000.2)
    fresh=copy.deepcopy(n.base);n.base.header.stamp.sec-=2
    n.queue_merge_base(fresh)
    n.tick()
    assert n.base==fresh
    subscription=next(s for s in n.subscriptions if s.topic_name=='/planning/lattice_plan_candidate')
    assert subscription.callback_group is n.merge_sensor_group


def test_simulator_socket_drained_before_scene_calculation(merging):
    n=merging;supplement(n,1000.2)
    original=n.simulator_feed.receive;calls=[]
    def receive():calls.append(n.latest_scene);original()
    n.simulator_feed.receive=receive
    n.tick()
    assert len(calls)==2 and calls[0]is None and calls[1]is not None
    assert n.latest_scene is not None


def test_validation_age_crossing_rechecks_entire_new_bundle(pair):
    n,e=pair
    e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,n.execution_obstacles_pub.msg)))
    original=e.validator.validate;calls=[]
    def checked(*args,**kwargs):
        result=original(*args,**kwargs);calls.append(result)
        if len(calls)==1:
            supplement(n,1000.7,[dict(id=3,x=91.6,vx=20.)]);n.tick()
            e.queue_state(copy.deepcopy(n.state))
            e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,n.execution_obstacles_pub.msg)))
        return result
    e.validator.validate=checked;e.tick()
    status=json.loads(e.status_pub.msg.data)
    assert len(calls)==2 and e.output.msg.valid and not e.output.msg.blocked,status
    assert status['validation_attempts']==2
    assert status['input_refresh_retry']['previous_sensor_age_s']==pytest.approx(.6)
    assert status['checked_sensor_age_s']==pytest.approx(0.)
    assert e.output.msg.obstacle_stamp==n.execution_obstacles_pub.msg.header.stamp


def test_short_checked_prefix_does_not_commit_an_unfinishable_merge(merging,monkeypatch):
    n=merging;supplement(n,1000.1);n.base=None
    original=n._merge_prefix
    def short(path,pose,objects,minimum_length=20.):
        result=original(path,pose,objects,minimum_length)
        if not path.get('global_follow'):
            arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(result['xy'],axis=0),axis=1))]
            keep=arc<=30.
            return dict(result,xy=result['xy'][keep],yaw=result['yaw'][keep],terminal=False)
        return result
    monkeypatch.setattr(n,'_merge_prefix',short);n.tick()
    assert n.committed is None
    assert n.output.msg.valid and n.output.msg.status=='MERGE_KEEP_LANE'
    assert n.output.msg.target_speed_mps>0.
    monkeypatch.setattr(n,'_merge_prefix',original)
    supplement(n,1000.2);n.tick()
    assert n.committed is not None and n.output.msg.valid


def test_execution_scene_uses_real_new_input_received_during_path_search(merging,monkeypatch):
    n=merging;supplement(n,1000.1)
    original=n._merge_prefix;injected=[]
    def checked(*args,**kwargs):
        result=original(*args,**kwargs)
        if not injected:
            injected.append(True);n.test_time=1000.15
            state=copy.deepcopy(n.state);state.header.stamp.nanosec=150_000_000
            objects=copy.deepcopy(n.objects);objects.header=copy.deepcopy(state.header)
            n.queue_merge_state(state);n.queue_merge_objects(objects)
        return result
    monkeypatch.setattr(n,'_merge_prefix',checked);n.tick()
    assert n.output.msg.valid
    assert n.execution_obstacles_pub.msg.header.stamp.nanosec==150_000_000
    assert n.objects.header.stamp.nanosec==150_000_000


def test_approach_scene_is_refreshed_after_busy_search_even_before_merge_zone(merging):
    n=merging;supplement(n,1000.1);old=n.objects
    newer=copy.deepcopy(old);newer.header.stamp.nanosec=150_000_000
    n.queue_merge_objects(newer)
    assert n._refresh_execution_occupancy(old)==newer
    assert old.header.stamp.nanosec==100_000_000


def test_new_bundle_is_rechecked_early_to_leave_controller_delivery_reserve(pair):
    n,e=pair;old=copy.deepcopy(n.output.msg);objects=copy.deepcopy(n.execution_obstacles_pub.msg)
    n.test_time=1000.4
    state=copy.deepcopy(n.state);state.header.stamp.nanosec=400_000_000;e.on_state(state)
    e.queue_execution_bundle(String(data=pack_bundle(old,objects)))
    original=e.validator.validate;calls=[]
    def checked(*args,**kwargs):
        result=original(*args,**kwargs);calls.append(result)
        if len(calls)==1:
            supplement(n,1000.45,[dict(id=3,x=86.6,vx=20.)]);n.tick()
            e.queue_state(copy.deepcopy(n.state))
            e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,n.execution_obstacles_pub.msg)))
        return result
    e.validator.validate=checked;e.tick();status=json.loads(e.status_pub.msg.data)
    assert e.output.msg.valid and len(calls)==2,status
    assert status['input_refresh_retry']['delivery_reserve']
    assert status['input_refresh_retry']['previous_sensor_age_s']==pytest.approx(.35)
    assert status['checked_sensor_age_s']==pytest.approx(0.)


def test_delivery_reserve_does_not_replace_scene_with_same_or_older_observation(pair):
    n,e=pair;e.on_objects(n.execution_obstacles_pub.msg);before=e.objects
    e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,n.execution_obstacles_pub.msg)))
    assert not e.refresh_proactive_inputs(1000.1,1000.1)
    assert e.objects is before and e._bundle_pending is not None
