import copy,json
import numpy as np
import pytest
from morai_merge.execution_fusion import execution_occupancy
from morai_merge.simulator_objects import parse_objects,simulator_scene
from morai_navigation.local_path_executor import LocalPathExecutor
from test_coordinator import coordinator,feed
from test_simulator_objects import supplemented,supplement,packet
from test_merge_node import Capture


def moving_truth(x=100.,t=1000.):
    old=parse_objects(packet([dict(id=3,x=x-2.,vx=20.)],t-.1),round((t-.1)*1e9))
    new=parse_objects(packet([dict(id=3,x=x,vx=20.)],t),round(t*1e9))
    return simulator_scene(new,t,(0,0,0,0),old)


def test_private_union_keeps_complete_original_lidar_records_and_source_message(coordinator):
    n=coordinator;feed(n,1000.,rear=(100.,0.));original=copy.deepcopy(n.objects)
    truth,gap=moving_truth();msg,decoded=execution_occupancy(n.objects,truth,gap,1000.)
    assert n.objects==original and msg.header==original.header
    assert msg.objects[0].occupied_footprint==original.objects[0].occupied_footprint
    assert msg.objects[0].last_observed_stamp==original.objects[0].last_observed_stamp
    assert msg.objects[0]==original.objects[0]
    assert len(decoded)==2 and len(msg.objects)==2
    assert np.allclose(decoded[1]['velocity'],[20.,0.])
    assert np.min(decoded[1]['polygon'][:,0])<=98.
    assert np.max(decoded[1]['polygon'][:,0])>=103.3


def test_private_union_rejects_mismatched_or_stale_simulator_records(coordinator):
    n=coordinator;feed(n,1000.,rear=(100.,0.));truth,gap=moving_truth()
    for uncertain in [[dict(gap[0],id=123)],gap+gap]:
        with pytest.raises(ValueError,match='TRACK_MISMATCH'):
            execution_occupancy(n.objects,truth,uncertain,1000.)
    with pytest.raises(ValueError,match='STALE'):
        execution_occupancy(n.objects,truth,gap,1000.4)


def test_moving_front_shadow_uses_checked_prefix_and_reaches_original_executor(supplemented):
    n=supplemented;supplement(n,1000.1,[dict(id=3,x=109.6,vx=20.)])
    feed(n,1000.1,speed=10.,coverage=False,rear=(110.,0.));n.tick()
    assert n.committed is not None,json.loads(n.control_status.msg.data)
    assert n.output.msg.valid and not n.output.msg.blocked
    full=n.committed['path'];scene=n.latest_scene
    assert n.validator.validate(full,scene['pose'],scene['objects'])==(False,'FULL_BODY_COLLISION')
    assert len(n.output.msg.poses)<len(full['xy'])
    assert n.execution_obstacles_pub.msg.objects[0]==n.objects.objects[0]
    assert n.execution_obstacles_pub.msg.objects[1].velocity.x==pytest.approx(20.)
    e=LocalPathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg)
        e.on_candidate(n.output.msg);e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked,json.loads(e.status_pub.msg.data)
    finally:e.destroy_node()


def test_supplement_loss_invalidates_executor_scene_after_commit(supplemented):
    n=supplemented;supplement(n,1000.1);n.tick();assert n.committed
    feed(n,1000.6,coverage=True);n.tick()
    assert not n.execution_obstacles_pub.msg.valid and n.output.msg.blocked


def test_waiting_ramp_keeps_canonical_scene_and_ends_before_target_lane(supplemented):
    n=supplemented;supplement(n,1000.1,[dict(id=3,x=40.,vx=20.)]);n.tick()
    assert n.committed is None and n.output.msg.valid
    assert n.execution_obstacles_pub.msg.header==n.objects.header
    assert len(n.execution_obstacles_pub.msg.objects)==2
    end=n.output.msg.poses[-1].pose.position
    section=n.advisor.sections[0]
    assert section.end_s-n.advisor.wait_ends[section.key]>=25.
    for pose in n.output.msg.poses:
        xy=np.array([pose.pose.position.x,pose.pose.position.y])
        assert abs(section.target.project(xy).lateral)>section.width/2+n.cfg.half_width+n.cfg.margin
    assert end.x<n.base.poses[-1].pose.position.x or end.y>0.


def test_new_obstacle_on_own_ramp_still_blocks_waiting_path(supplemented):
    n=supplemented;supplement(n,1000.1,[dict(id=3,x=40.,vx=20.)])
    feed(n,1000.1,coverage=False,rear=(45.,0.))
    for pt in n.objects.objects[0].occupied_footprint:pt.y+=3.5
    n.objects.objects[0].pose.position.y=3.5
    n.tick()
    assert n.output.msg.blocked and n.committed is None


def test_object_absent_from_simulator_list_remains_in_merge_collision_proof(supplemented):
    n=supplemented;supplement(n,1000.1)
    feed(n,1000.1,speed=12.,coverage=False,rear=(70.,0.))
    n.objects.objects[0].motion_verified=False;n.objects.objects[0].partial_observation=True
    n.tick()
    assert n.last_report['gap']['safe'] and n.last_report['merge_allowed']
    assert len(n.latest_scene['objects'])==1
    assert n.committed is None and n.output.msg.status=='FOLLOW_LOCAL'
    assert 'CONNECTOR_REJECTED'in json.loads(n.control_status.msg.data)['reason']
    assert n.execution_obstacles_pub.msg.header==n.objects.header
    assert n.execution_obstacles_pub.msg.objects==n.objects.objects


def test_passing_car_rolls_then_merges_with_executor_rechecks(supplemented,tmp_path):
    n=supplemented;x=20.;y=3.5;yaw=0.;speed=12.;actor=0.;trace=[];started=False
    e=LocalPathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    e.on_route(n.route)
    try:
        for i in range(220):
            t=1000.1+i*.1
            feed(n,t,xy=(x,y),yaw=yaw,speed=speed,coverage=False,rear=(actor,0.))
            n.objects.objects[0].motion_verified=False
            for offset in [.06,.02]:
                frame=parse_objects(packet([dict(id=3,x=actor-22.*offset,vx=22.)],t-offset),round((t-offset)*1e9))
                n.simulator_feed.frames.append(frame)
            n.simulator_feed.advancing=2;n.tick()
            e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(n.output.msg);e.tick()
            row=dict(t=t,x=x,y=y,speed=speed,merge=n.last_report.get('state'),
                     phase=json.loads(n.control_status.msg.data),executor=e.output.msg.status)
            trace.append(row)
            assert n.output.msg.valid and e.output.msg.valid,row
            started=started or n.committed is not None
            if started and n.committed is None:break
            target=min(12.,e.output.msg.target_speed_mps)
            speed+=max(-.15,min(.2,target-speed))
            if n.committed is None:x+=speed*.1
            else:
                curve=n.committed['path'];xy=curve['xy'];a=curve['yaw']
                arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
                at=int(np.argmin(np.linalg.norm(xy-[x,y],axis=1)));s=arc[at]+speed*.1
                x=float(np.interp(s,arc,xy[:,0]));y=float(np.interp(s,arc,xy[:,1]));yaw=float(np.interp(s,arc,a))
            actor+=22.*.1
        (tmp_path/'rolling_executor_trace.json').write_text(json.dumps(trace,indent=2))
        assert started and n.committed is None,trace[-1]
        assert min(row['speed']for row in trace)>5.
        assert any(row['phase']['phase']=='WAIT_GAP_ROLLING'for row in trace)
        assert trace[-1]['phase']['phase']=='RETURNED_GLOBAL'
    finally:e.destroy_node()


def test_physical_velocity_does_not_overproject_current_position_under_simulator_lag(coordinator):
    from morai_merge.execution_context import decode_execution
    from test_coordinator import feed
    n=coordinator;feed(n,1000.)
    truth,tracks=moving_truth(x=100.,t=1000.2)
    tracks[0]['observation_velocity']=np.array([8.,0.])
    message,decoded=execution_occupancy(n.objects,truth,tracks,1000.2,motion_tracks=[])
    expected=truth[0]['center'][:2]
    assert np.allclose(decoded[0]['center'][:2],expected)
    assert np.allclose(decoded[0]['velocity'],[20.,0.])
    later,_=decode_execution(message,1000.3,n.frame,1)
    assert np.allclose(later[0]['center'][:2],expected+[.8,0.])
    assert np.allclose(later[0]['velocity'],[20.,0.])
    assert message.header.stamp==n.objects.header.stamp


def test_time_aligned_serialized_scan_associates_without_raw_support(coordinator):
    from morai_merge.simulator_objects import matched_truth
    from test_coordinator import feed
    n=coordinator;feed(n,1000.,rear=(98.,0.))
    truth,tracks=moving_truth(x=102.,t=1000.2)
    tracks[0]['observation_velocity']=np.array([20.,0.])
    tracks[0]['state_time_s']=1000.2
    lidar=dict(id=1,polygon=np.array([[96.,-1.],[100.,-1.],[100.,1.],[96.,1.]]),
        height_m=1.,observation_stamp_s=1000.)
    assert matched_truth(lidar,tracks)is tracks[0]
    message,decoded=execution_occupancy(n.objects,truth,tracks,1000.2,motion_tracks=[lidar])
    assert message.objects[0].motion_verified
    assert np.allclose(decoded[0]['velocity'],[20.,0.])
    assert np.allclose(decoded[0]['center'][:2],[102.,0.])
    # A nearby unmatched obstacle must keep its stationary occupancy.
    lidar['polygon']+=np.array([0.,5.])
    untouched,_=execution_occupancy(n.objects,truth,tracks,1000.2,motion_tracks=[lidar])
    assert untouched.objects[0]==n.objects.objects[0]


def test_padded_partial_detection_uses_measured_box_for_motion_binding(coordinator):
    from morai_navigation.planning_occupancy import occupancy_message
    from morai_common.occupancy import decode_occupancy
    from test_merge_node import stamp
    n=coordinator
    measured=dict(id=7,center=np.array([98.,1.4,1.]),size=np.array([2.,.4,.02]),
        yaw=0.,velocity=np.zeros(2),extra_padding=.7,partial=True)
    original=occupancy_message([measured],stamp(1000.),n.frame,1,1000.)
    n.on_objects(original);decoded,_=decode_occupancy(original,1000.2,n.frame,1)
    truth,tracks=moving_truth(x=102.,t=1000.2)
    tracks[0].update(observation_velocity=np.array([20.,0.]),state_time_s=1000.2)
    message,decoded=execution_occupancy(original,truth,tracks,1000.2,motion_tracks=n._gap_objects(decoded,1000.2))
    assert message.objects[0].motion_verified
    assert message.objects[0].occupied_footprint==original.objects[0].occupied_footprint
    assert np.allclose(decoded[0]['velocity'],[20.,0.])
    assert original.objects[0].velocity.x==0. and not original.objects[0].motion_verified
