import json,copy
from dataclasses import replace
import numpy as np
import pytest
from morai_merge.merge_motion import MergeMotionValidator
from morai_merge.merge_follow import merge_follow_target
from morai_merge.connector import connector,body_entered_lane,tracking_margin,crop_committed
from morai_merge.geometry import Line
from morai_merge.executor import MergePathExecutor
from morai_merge.candidate_display import candidate_markers
from morai_merge.execution_fusion import execution_occupancy
from test_coordinator import coordinator,feed
from test_simulator_objects import supplemented,supplement
from test_execution_fusion import moving_truth
from test_merge_core import object_at
from test_merge_node import Capture
from morai_merge.execution_bundle import pack_bundle
from std_msgs.msg import String


@pytest.fixture
def merging(supplemented):
    n=supplemented;n.dynamic_merge=True;n.validator=MergeMotionValidator(n.validator)
    n.policy=replace(n.policy,minimum_gap_m=3.,front_headway_s=0.,rear_headway_s=0.)
    n.advisor.policy=n.policy;n.advisor.merge_only_motion_policy=True
    return n


def test_snapshot_overlap_with_departing_front_car_is_not_a_merge_collision(coordinator):
    n=coordinator;feed(n,1000.);pose=np.array([40.,3.5,0.,15.]);s=n.advisor.sections[0]
    path=connector(s.target,pose,s.end_s-40.,goal=n.advisor.route.points[-1,:2]);truth,_=moving_truth(x=80.)
    assert n.validator.validate(path,pose,truth)==(False,'FULL_BODY_COLLISION')
    v=MergeMotionValidator(n.validator);v.enabled=True;v.target_mps=15.
    assert v.validate(path,pose,truth)[0]
    # Real future contact from the approaching rear remains a collision.
    rear,_=moving_truth(x=20.);rear[0]['velocity']=np.array([25.,0.])
    assert not v.validate(path,pose,rear)[0]
    stopped=copy.deepcopy(truth);stopped[0]['velocity']=np.zeros(2);stopped[0]['velocity_uncertainty']=0.
    assert v.validate(path,pose,stopped)==(False,'FULL_BODY_COLLISION')
    v.enabled=False
    assert v.validate(path,pose,truth)==n.validator.validate(path,pose,truth)


def test_follow_speed_targets_three_metre_body_gap():
    lane=Line([[-160.,0.],[350.,0.]]);pose=np.array([40.,0.,0.,15.])
    for gap,expected in [(3.,15.),(5.,16.4),(1.,13.6)]:
        actor=object_at(1,40.+3.5+2.+gap,speed=15.,height_m=0.)
        r=merge_follow_target(lane,pose,[actor],60/3.6)
        assert r['gap_m']==pytest.approx(gap)and r['target_gap_m']==3.
        assert r['target_speed_mps']==pytest.approx(expected)
    stopped=object_at(1,48.5,speed=0.,height_m=0.)
    assert merge_follow_target(lane,pose,[stopped],60/3.6)['target_speed_mps']==0.


def test_faster_lead_uncertainty_does_not_invent_current_overlap(coordinator):
    n=coordinator;feed(n,1000.)
    pose=np.array([40.,0.,0.,15.]);xy=np.c_[np.linspace(40.,140.,401),np.zeros(401)]
    path=dict(xy=xy,yaw=np.zeros(401),global_follow=False)
    truth,_=moving_truth(x=49.5);truth[0]['velocity_uncertainty']=1.
    validator=MergeMotionValidator(n.validator);validator.enabled=True;validator.target_mps=15.
    assert validator.validate(path,pose,truth)[0]


def test_three_metre_follow_converges_with_acceleration_limited_vehicle():
    lane=Line([[-1000.,0.],[5000.,0.]]);x=40.;speed=15.;lead=40.+3.5+2.+12.;gaps=[]
    for _ in range(200):
        actor=object_at(1,lead,speed=15.,height_m=0.)
        report=merge_follow_target(lane,np.array([x,0.,0.,speed]),[actor],60/3.6)
        gaps.append(report['gap_m']);speed+=float(np.clip(report['target_speed_mps']-speed,-.2,.2))
        x+=speed*.1;lead+=1.5
    assert min(gaps)>2.5 and abs(gaps[-1]-3.)<.15


def test_merge_only_passer_replay_uses_new_executor_and_returns_global(merging,tmp_path,monkeypatch):
    import test_execution_fusion
    monkeypatch.setattr(test_execution_fusion,'LocalPathExecutor',MergePathExecutor)
    test_execution_fusion.test_passing_car_rolls_then_merges_with_executor_rechecks(merging,tmp_path)


def test_orange_corridor_outline_hidden_without_removing_other_candidates(coordinator):
    n=coordinator;feed(n,1000.)
    path=dict(xy=np.array([[40.,3.5],[41.,3.5],[42.,3.5]]))
    candidates=[dict(index=0,name='KEEP_LANE',path=path,selected=True,valid=True,reason='CHECKED')]
    truth,_=moving_truth();array=candidate_markers(n.state.header,candidates,truth,.3)
    assert any(m.ns=='merge_local_candidates'for m in array.markers)
    assert not any(m.ns=='predicted_object_occupancy'for m in array.markers)


def test_private_motion_proxy_keeps_source_geometry_and_unmatched_static_obstacles(coordinator):
    n=coordinator;feed(n,1000.,rear=(100.,0.));original=copy.deepcopy(n.objects);truth,tracks=moving_truth()
    lidar=[dict(id=1,polygon=np.array([[98.,-1.],[102.,-1.],[102.,1.],[98.,1.]]),height_m=1.)]
    msg,decoded=execution_occupancy(n.objects,truth,tracks,1000.,motion_tracks=lidar)
    assert n.objects==original and msg.objects[0].occupied_footprint==original.objects[0].occupied_footprint
    assert msg.objects[0].motion_verified and msg.objects[0].velocity.x==20.
    assert len(decoded)==2
    lidar[0]['polygon']+=np.array([0.,5.])
    unchanged,_=execution_occupancy(n.objects,truth,tracks,1000.,motion_tracks=lidar)
    assert unchanged.objects[0]==original.objects[0]


def test_merge_only_candidate_reaches_merge_executor_with_front_snapshot_overlap(merging):
    n=merging;supplement(n,1000.1,[dict(id=3,x=79.6,vx=20.)]);n.tick()
    assert n.committed is not None and n.output.msg.status=='MERGE_LOCAL',json.loads(n.control_status.msg.data)
    assert not any(o['id']>=0x60000000 for o in n.latest_scene['objects'])
    e=MergePathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(n.output.msg);e.tick()
        assert e.output.msg.valid and e.output.msg.status=='FOLLOW_LOCAL',json.loads(e.status_pub.msg.data)
        assert e.validator.enabled
    finally:e.destroy_node()


def test_post_merge_global_follow_targets_three_metres_without_affecting_pre_merge(merging):
    n=merging;n.follow_section=n.advisor.sections[0]
    supplement(n,1000.1,[dict(id=3,x=208.2,vx=15.)])
    feed(n,1000.1,xy=(200.,0.),speed=15.,coverage=False);n.tick()
    assert n.output.msg.status=='MERGE_FOLLOW_GLOBAL'and n.output.msg.valid,json.loads(n.control_status.msg.data)
    assert n.follow_report['target_gap_m']==3. and n.follow_report['gap_m']==pytest.approx(3.,abs=.02)
    assert n.output.msg.target_speed_mps==pytest.approx(15.,abs=.02)
    e=MergePathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(n.output.msg);e.tick()
        assert e.output.msg.valid and e.validator.following,json.loads(e.status_pub.msg.data)
    finally:e.destroy_node()


def test_follow_continues_on_downstream_global_route_past_original_merge_lane(merging):
    n=merging;n.follow_section=replace(n.advisor.sections[0],target=Line([[-160.,0.],[210.,0.]]))
    n.follow_reference=n.advisor.route
    supplement(n,1000.1,[dict(id=3,x=228.2,vx=15.)])
    feed(n,1000.1,xy=(220.,0.),speed=15.,coverage=False);n.tick()
    assert n.output.msg.valid and n.output.msg.status=='MERGE_FOLLOW_GLOBAL',json.loads(n.control_status.msg.data)
    assert n.follow_report['gap_m']==pytest.approx(3.,abs=.02)
    assert n.follow_report['lead_speed_mps']==15.


def test_moving_away_from_target_does_not_latch_departure(merging):
    n=merging;supplement(n,1000.1);feed(n,1000.1,xy=(40.,3.2),coverage=False);n.tick()
    assert n.committed is not None
    committed=n.committed
    # Six tenths of a metre of tracking error away from the main lane, just like the
    # measured stopped car. This must not mark target-lane entry or cancel the
    # chosen merge. The fast rear car still rejects an unsafe continuation.
    supplement(n,1000.2,[dict(id=3,x=20.,vx=25.)])
    feed(n,1000.2,xy=(42.,3.8),speed=10.,coverage=False);n.tick()
    assert n.committed is committed and not committed['departed']
    assert n.output.msg.blocked and not n.output.msg.valid
    assert 'COMMITTED_RECHECK: NO_TIME_ALIGNED_LOCAL_PREFIX'in n.output.msg.status
    assert json.loads(n.control_status.msg.data)['phase']=='MERGING'


def test_committed_entry_recovery_failure_on_wide_road_never_returns_to_ramp(merging):
    from morai_navigation.lattice_road import LatticeRoad
    n=merging
    rows=copy.deepcopy(list(n.map.rows.values()))
    for row in rows:
        if row['idx']=='ramp':row.update(width_start=4.5,width_end=4.5)
    n.validator.base.road=LatticeRoad(rows,n.route.link_ids,True)
    supplement(n,1000.1);n.tick();assert n.committed
    committed=n.committed
    supplement(n,1000.2,[dict(id=3,x=20.,vx=25.)])
    feed(n,1000.2,xy=(42.,4.1),speed=10.,coverage=False);n.tick()
    assert n.committed is committed and not committed['departed']
    assert n.output.msg.blocked and not n.output.msg.valid
    assert 'COMMITTED_RECHECK: NO_TIME_ALIGNED_LOCAL_PREFIX'in n.output.msg.status
    assert json.loads(n.control_status.msg.data)['phase']=='MERGING'


def test_tracking_error_reanchors_same_merge_only_after_full_validation(merging):
    n=merging;supplement(n,1000.1);feed(n,1000.1,xy=(40.,3.2),coverage=False);n.tick();old=n.committed['path'];target=n.committed['section'].target_link
    supplement(n,1000.2);feed(n,1000.2,xy=(42.,3.8),speed=10.,coverage=False);n.tick()
    assert n.output.msg.valid and n.output.msg.status=='MERGE_LOCAL',json.loads(n.control_status.msg.data)
    assert n.committed['path']is not old and n.committed['section'].target_link==target
    assert np.allclose(n.committed['path']['xy'][0],[42.,3.8])
    assert not n.committed['departed'] and n.recovery_audit['validated']
    fixed=n.committed['path'];supplement(n,1000.3)
    feed(n,1000.3,xy=(42.,3.8),speed=10.,coverage=False);n.tick()
    assert n.committed['path']is fixed and n.recovery_audit is None


def test_failed_recovery_does_not_replace_selected_curve(merging):
    n=merging;supplement(n,1000.1);feed(n,1000.1,xy=(40.,3.2),coverage=False);n.tick();old=n.committed['path']
    supplement(n,1000.2);feed(n,1000.2,xy=(42.,3.8),speed=10.,coverage=False)
    original=n.validator.validate
    n.validator.validate=lambda path,pose,objects: ((False,'CURRENT_BODY_OCCUPIED')
        if np.allclose(path['xy'][0],pose[:2])else original(path,pose,objects))
    n.tick()
    assert n.committed['path']is old and n.output.msg.blocked
    assert 'CURRENT_BODY_OCCUPIED'in json.loads(n.control_status.msg.data)['reason']


def test_departure_uses_padded_body_including_rotated_front_corner(coordinator):
    cfg=coordinator.cfg;lane=Line([[-100.,0.],[300.,0.]])
    assert not body_entered_lane(lane,[40.,3.8,0.,10.],3.5,cfg)
    assert not body_entered_lane(lane,[40.,3.5,0.,10.],3.5,cfg)
    assert body_entered_lane(lane,[40.,3.5,-.2,10.],3.5,cfg)
    assert body_entered_lane(lane,[40.,2.,0.,10.],3.5,cfg)


def test_recovery_can_reanchor_aligned_lane_without_allowing_extra_lanes(coordinator):
    n=coordinator;lane=n.advisor.sections[0].target
    with pytest.raises(ValueError):connector(lane,[40.,.1,0.,10.],140.)
    path=connector(lane,[40.,.1,0.,10.],140.,allow_aligned=True)
    assert np.allclose(path['xy'][0],[40.,.1])
    assert n.validator.validate(path,np.array([40.,.1,0.,10.]),[])[0]
    with pytest.raises(ValueError):connector(lane,[40.,7.,0.,10.],140.,allow_aligned=True)


@pytest.fixture
def executing_merge(merging):
    n=merging;supplement(n,1000.1);n.tick()
    e=MergePathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(n.output.msg)
    yield n,e
    e.destroy_node()


def test_candidate_reception_is_independent_of_validation_lock(executing_merge):
    import threading,time
    n,e=executing_merge;arrived=threading.Event()
    def deliver():e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,n.execution_obstacles_pub.msg)));arrived.set()
    with e._merge_lock:
        e.merge_received_at=time.monotonic()-1.
        worker=threading.Thread(target=deliver);worker.start()
        assert arrived.wait(.5),'Reception waited for the validation lock'
        worker.join(timeout=.5)
    e.tick()
    assert e.output.msg.valid,json.loads(e.status_pub.msg.data)
    assert e.merge_received_at>time.monotonic()-.35
    assert not any(s.topic_name=='/planning/local_plan_candidate'for s in e.subscriptions)
    subs=[s for s in e.subscriptions if s.topic_name=='/merge_advisor/execution_bundle']
    assert len(subs)==1 and subs[0].callback_group is e.sensor_group


def test_queued_old_candidate_does_not_renew_source_deadline(executing_merge):
    import time
    n,e=executing_merge
    e._merge_pending=(n.output.msg,time.monotonic()-.4)
    e.tick()
    assert e.output.msg.blocked and 'HEARTBEAT_STALE'in e.output.msg.status


def test_old_route_queue_cannot_refresh_current_source(executing_merge):
    import time
    n,e=executing_merge;e.merge_received_at=time.monotonic()-1.
    delayed=copy.deepcopy(n.output.msg);delayed.route_header.stamp.sec-=1
    e.queue_merge_candidate(delayed);e.tick()
    assert e.output.msg.blocked and 'HEARTBEAT_STALE'in e.output.msg.status


def test_fresh_blocked_candidate_is_not_bypassed_by_queue(executing_merge):
    n,e=executing_merge;blocked=copy.deepcopy(n.output.msg)
    blocked.valid=False;blocked.blocked=True;blocked.status='MERGE: CURRENT_BODY_OCCUPIED'
    e.queue_merge_candidate(blocked);e.tick()
    assert e.output.msg.blocked and 'CURRENT_BODY_OCCUPIED'in e.output.msg.status


@pytest.mark.parametrize('xy,yaw',[( (42.,3.55),0.),((42.,3.3),-.08)])
def test_tracking_refresh_precedes_hard_entry_failure(merging,xy,yaw):
    n=merging;supplement(n,1000.1);feed(n,1000.1,xy=(40.,3.2),coverage=False);n.tick()
    old=n.committed['path'];target=n.committed['section'].target_link
    supplement(n,1000.2);feed(n,1000.2,xy=xy,yaw=yaw,speed=15.,coverage=False);n.tick()
    assert n.output.msg.valid and n.committed['path']is not old,json.loads(n.control_status.msg.data)
    assert n.committed['section'].target_link==target
    assert n.recovery_audit['reason']=='PREEMPTIVE_TRACKING_REFRESH'and n.recovery_audit['validated']
    assert n.tracking_audit['entry_distance_m']<.5 and n.tracking_audit['heading_error_rad']<.25
    assert np.allclose(n.committed['path']['xy'][0],xy)


def test_failed_preemptive_refresh_retains_still_valid_curve(merging,monkeypatch):
    n=merging;supplement(n,1000.1);feed(n,1000.1,xy=(40.,3.2),coverage=False);n.tick();old=n.committed['path']
    original=n._merge_prefix
    def reject_new(path,pose,objects,minimum_length=20.):
        if np.allclose(path['xy'][0],pose[:2]):raise ValueError('OUTSIDE_MAPPED_ROAD')
        return original(path,pose,objects,minimum_length)
    monkeypatch.setattr(n,'_merge_prefix',reject_new)
    supplement(n,1000.2);feed(n,1000.2,xy=(42.,3.55),speed=15.,coverage=False);n.tick()
    assert n.output.msg.valid and n.output.msg.target_speed_mps>0.
    assert n.committed['path']is old and n.recovery_audit['retained_valid_path']
    assert not n.recovery_audit['validated']


def test_entered_merge_can_recover_past_merge_node_on_same_checked_lane(merging):
    n=merging;supplement(n,1000.1);n.tick();target=n.committed['section'].target_link
    supplement(n,1000.2);feed(n,1000.2,xy=(178.,.6),speed=10.,coverage=False)
    n.advisor.progress=n.advisor.route.project([177.,0.]).station
    n.advisor.previous_pose=np.array([177.,0.,0.,10.]);n.advisor.previous_time=1000.1
    n.tick()
    assert n.output.msg.valid,json.loads(n.control_status.msg.data)
    assert n.committed['departed']and n.committed['section'].target_link==target
    assert n.recovery_audit['reason']=='ENTRY_MISMATCH'and n.recovery_audit['validated']
    assert np.allclose(n.committed['path']['xy'][0],[178.,.6])


def test_following_global_reference_is_reanchored_before_entry_limit(merging):
    n=merging;n.follow_section=n.advisor.sections[0];n.follow_reference=n.advisor.route
    supplement(n,1000.1,[dict(id=3,x=220.,vx=15.)])
    feed(n,1000.1,xy=(200.,.35),speed=15.,coverage=False);n.tick()
    assert n.output.msg.valid and n.output.msg.status=='MERGE_FOLLOW_GLOBAL',json.loads(n.control_status.msg.data)
    assert n.recovery_audit['reason']=='PREEMPTIVE_TRACKING_REFRESH'
    assert np.allclose([n.output.msg.poses[0].pose.position.x,n.output.msg.poses[0].pose.position.y],[200.,.35])


def test_straight_sampling_alone_does_not_request_repeated_refresh():
    xy=np.c_[np.arange(0.,100.1,.5),np.zeros(201)];path=dict(xy=xy,yaw=np.zeros(201))
    for x in np.arange(1.,5.,.1):assert not tracking_margin(path,[x,0.,0.,110/3.6])['refresh']


def test_refreshed_curve_survives_executor_pose_delay_that_rejects_old_curve(merging):
    n=merging;supplement(n,1000.1);feed(n,1000.1,xy=(40.,3.2),coverage=False);n.tick();old=n.committed['path']
    supplement(n,1000.2);feed(n,1000.2,xy=(42.,3.55),speed=15.,coverage=False);n.tick()
    assert n.recovery_audit['reason']=='PREEMPTIVE_TRACKING_REFRESH'
    # New telemetry arrives one cycle later. Old geometry would already stop
    # the unchanged final validator; the proactively anchored curve still fits.
    feed(n,1000.3,xy=(44.,3.78),yaw=.11,speed=15.,coverage=False)
    e=MergePathExecutor();e.output=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg)
        pose=np.array([44.,3.78,.11,15.])
        assert e.validator.base.validate(crop_committed(old,pose),pose,[])==(False,'ENTRY_MISMATCH')
        e.on_candidate(n.output.msg);e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked,json.loads(e.status_pub.msg.data)
        assert e.output.msg.target_speed_mps>0.
    finally:e.destroy_node()
