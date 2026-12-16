import copy,json
import numpy as np
import pytest
from morai_merge.motion_corridors import motion_corridors
from morai_merge.execution_fusion import execution_occupancy
from morai_merge.simulator_objects import parse_objects,simulator_scene
from morai_common.collision import collides
from morai_navigation.local_path_executor import LocalPathExecutor
from test_coordinator import coordinator,feed
from test_simulator_objects import supplemented,supplement,packet
from test_execution_fusion import moving_truth
from test_merge_node import Capture
from test_merge_node import stamp


def test_predicted_object_sweeps_between_start_and_end_without_retaining_old_trails():
    truth,tracks=moving_truth(x=10.)
    corridors,_=motion_corridors(truth,tracks,3.5)
    c=corridors[0]
    assert c['id']>=0x60000000 and c['corridor_of']==truth[0]['id']
    # The current footprint is rear-axle referenced, not centre referenced.
    assert c['polygon'][:,0].min()==pytest.approx(truth[0]['polygon'][:,0].min())
    assert c['polygon'][:,0].max()>=83.3
    assert np.allclose(c['velocity'],[0.,0.])
    assert c['extra_padding']==truth[0]['extra_padding']
    assert c['polygon'][:,0].max()>=83.3+.25*3.5
    new,new_tracks=moving_truth(x=110.)
    after,_=motion_corridors(new,new_tracks,3.5)
    assert after[0]['id']==c['id'] and after[0]['polygon'][:,0].min()>107.
    assert motion_corridors([],[],3.5)==([],[])


def test_unverified_motion_is_not_extrapolated_into_a_clear_trajectory():
    truth,tracks=moving_truth();tracks[0]['motion_verified']=False
    assert motion_corridors(truth,tracks,3.5)==([],[])
    with pytest.raises(ValueError):motion_corridors(truth,tracks,20.)


def test_parallel_passer_speed_cadence_error_does_not_fill_adjacent_ramp(coordinator):
    n=coordinator;truth,tracks=moving_truth(x=40.)
    tracks[0]['observation_velocity']=np.array([10.,0.])
    corridors,_=motion_corridors(truth,tracks,3.5)
    path=np.c_[np.linspace(40.,120.,200),np.full(200,3.5)]
    assert not collides(path,np.zeros(200),corridors,n.cfg)
    assert collides(path-[0.,3.5],np.zeros(200),corridors,n.cfg)


@pytest.mark.parametrize('cadence',[.1,.5,1.,1.5])
def test_simulator_clock_rate_does_not_inflate_prediction(cadence):
    truth,tracks=moving_truth(x=40.)
    baseline=motion_corridors(truth,tracks,3.)[0][0]
    tracks[0]['observation_velocity']*=cadence
    actual=motion_corridors(truth,tracks,3.)[0][0]
    assert np.allclose(actual['polygon'],baseline['polygon'])
    assert actual['prediction_uncertainty_mps']==pytest.approx([.25,.05])


def test_direction_error_and_sensor_speed_error_remain_in_corridor():
    truth,tracks=moving_truth()
    tracks[0]['observation_velocity']=np.array([10.,1.])
    turning=motion_corridors(truth,tracks,3.)[0][0]
    assert turning['prediction_uncertainty_mps'][1]>2.
    tracks[0]['observation_velocity']*=.5
    assert np.allclose(motion_corridors(truth,tracks,3.)[0][0]['polygon'],turning['polygon'])
    # A same-clock sensor speed disagreement is still genuine uncertainty.
    truth[0].pop('velocity_frame')
    sensor=motion_corridors(truth,tracks,3.)[0][0]
    assert sensor['prediction_uncertainty_mps'][0]==pytest.approx(15.)


def test_inconsistent_moving_observation_is_rejected():
    truth,tracks=moving_truth()
    tracks[0]['observation_velocity']=np.zeros(2)
    with pytest.raises(ValueError,match='INVALID_MOVING_OBSERVATION'):
        motion_corridors(truth,tracks,3.)


def test_future_lateral_uncertainty_does_not_expand_the_current_body_into_ramp(coordinator):
    n=coordinator;truth,tracks=moving_truth(x=0.)
    ob=truth[0]
    # Southbound mainline car moves slightly east, away from the ramp. A
    # measured lateral rate residual still enlarges its FUTURE footprint.
    polygon=ob['polygon'];ob['polygon']=np.c_[201.+polygon[:,1],1700.-polygon[:,0]]
    ob['center']=np.array([201.,1700.,0.]);ob['yaw']=-np.pi/2
    ob['velocity']=np.array([.6,-16.]);tracks[0]['observation_velocity']=np.array([1.,-16.])
    corridor=motion_corridors(truth,tracks,3.5)[0]
    pose=np.array([197.,1700.,-np.pi/2,12.])
    assert not collides(pose[None,:2],pose[None,2],corridor,n.cfg)
    path=np.c_[np.full(200,197.),np.linspace(1700.,1620.,200)]
    assert not collides(path,np.full(200,-np.pi/2),corridor,n.cfg)
    # A real predicted move towards our ramp must remain blocked.
    ob['velocity']=np.array([-2.,-16.]);tracks[0]['observation_velocity']=ob['velocity'].copy()
    approaching=motion_corridors(truth,tracks,3.5)[0]
    assert collides(path,np.full(200,-np.pi/2),approaching,n.cfg)


def test_waiting_snapshot_keeps_lidar_and_adds_static_swept_object_occupancy(coordinator):
    n=coordinator;feed(n,1000.,rear=(100.,0.));original=copy.deepcopy(n.objects)
    truth,tracks=moving_truth()
    message,decoded=execution_occupancy(n.objects,truth,tracks,1000.,prediction_horizon_s=3.5,static_simulator=True)
    assert n.objects==original and message.objects[0]==original.objects[0]
    assert len(decoded)==3 and len(message.objects)==3
    assert all(np.linalg.norm(o['velocity'])==0. for o in decoded)
    assert 'corridors=1'in message.status
    with pytest.raises(ValueError,match='STALE'):
        execution_occupancy(n.objects,truth,tracks,1000.4,prediction_horizon_s=3.5,static_simulator=True)


def test_derived_observation_ns_never_rounds_after_original_epoch_header(coordinator):
    from builtin_interfaces.msg import Time
    from morai_common.occupancy import stamp_seconds
    n=coordinator;feed(n,1000.,rear=(100.,0.))
    for ns in [123456789,987654321,921654870,20,999999999]:
        n.objects.header.stamp=Time(sec=1794318000,nanosec=ns)
        n.objects.objects[0].last_observed_stamp=n.objects.header.stamp
        now=stamp_seconds(n.objects.header.stamp);truth,tracks=moving_truth(t=now)
        msg,_=execution_occupancy(n.objects,truth,tracks,now,prediction_horizon_s=3.5)
        for item in msg.objects:
            observed=item.last_observed_stamp.sec*10**9+item.last_observed_stamp.nanosec
            assert observed<=1794318000*10**9+ns


def test_merge_fusion_keeps_original_lidar_deadline_but_does_not_extend_gt_deadline(coordinator):
    n=coordinator;feed(n,1000.,rear=(100.,0.));truth,tracks=moving_truth(t=1000.35)
    assert execution_occupancy(n.objects,truth,tracks,1000.35)[0].valid
    with pytest.raises(ValueError,match='LIDAR_INPUT_STALE'):
        execution_occupancy(n.objects,truth,tracks,1000.51)


def test_world_frame_object_info_does_not_require_unrelated_ego_pose_interpolation(supplemented):
    n=supplemented;supplement(n,1000.1);n.history.clear();n.tick()
    assert n.committed is not None and n.output.msg.valid
    assert n.simulator_audit['pose_binding']=='CURRENT_VALIDATED_MAP_STATE'


def test_far_object_on_own_local_path_keeps_checked_approach_and_original_executor(coordinator):
    n=coordinator;feed(n,1000.,speed=5.,coverage=False,rear=(100.,0.))
    for pt in n.objects.objects[0].occupied_footprint:pt.y+=3.5
    n.objects.objects[0].pose.position.y=3.5;n.tick()
    assert n.committed is None and n.output.msg.valid and n.output.msg.status=='FOLLOW_LOCAL'
    assert n.output.msg.target_speed_mps>=5.
    assert n.output.msg.poses[-1].pose.position.x<98.
    e=LocalPathExecutor();e.output=Capture();e.path_pub=Capture();e.status_pub=Capture();e.get_clock=n.get_clock
    try:
        e.on_route(n.route);e.on_state(n.state);e.on_objects(n.execution_obstacles_pub.msg);e.on_candidate(n.output.msg);e.tick()
        assert e.output.msg.valid and e.output.msg.target_speed_mps>0.
    finally:e.destroy_node()


def test_current_body_obstacle_is_never_ignored_for_distance(coordinator):
    n=coordinator;feed(n,1000.,speed=5.,coverage=False,rear=(43.,0.))
    for pt in n.objects.objects[0].occupied_footprint:pt.y+=3.5
    n.objects.objects[0].pose.position.y=3.5;n.tick()
    assert n.output.msg.blocked and n.output.msg.target_speed_mps==0.


def test_execution_uses_local_window_and_rechecks_future_geometry_when_it_enters_window(coordinator):
    from morai_merge.connector import connector,crop_committed
    n=coordinator;feed(n,1000.)
    pose=np.array([40.,3.5,0.,15.]);section=n.advisor.sections[0]
    path=connector(section.target,pose,section.end_s-40.,goal=n.advisor.route.points[-1,:2])
    # An infeasible tail outside the current 100 m local window must not make
    # the clear current lane-change prefix disappear. It remains unexecutable
    # when it later enters the window; no geometric samples are repaired here.
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path['xy'],axis=0),axis=1))]
    i=int(np.searchsorted(arc,120.));path['yaw'][i:i+2]+=1.
    assert n.validator.validate(path,pose,[])[1]=='STEERING_LIMIT'
    prefix=n._merge_prefix(path,pose,[])
    assert len(prefix['xy'])<len(path['xy']) and n.validator.validate(prefix,pose,[])[0]
    later=np.r_[path['xy'][i-40],path['yaw'][i-40],10.]
    with pytest.raises(ValueError,match='STEERING_LIMIT'):
        n._merge_prefix(crop_committed(path,later),later,[])


def test_predicted_crossing_blocks_merge_candidate_then_clears_after_object_passes(supplemented):
    n=supplemented
    # Currently outside both lanes, but its swept footprint crosses them.
    supplement(n,1000.1,[dict(id=3,x=80.,y=-10.,vx=0.,vy=5.,heading=90.)]);n.tick()
    scene=n.latest_scene
    present=[o for o in scene['objects']if o['id']<0x60000000]
    corridors=[o for o in scene['objects']if o['id']>=0x60000000]
    assert corridors
    path=n.merge_candidate_path
    assert not collides(path['xy'],path['yaw'],present,n.cfg)
    assert collides(path['xy'],path['yaw'],corridors,n.cfg)
    assert n.committed is None and n.output.msg.valid and n.output.msg.target_speed_mps>0.
    status=json.loads(n.candidate_status_pub.msg.data)
    assert status['candidates'][0]['selected'] and status['candidates'][0]['valid']
    assert not status['candidates'][1]['valid'] and not status['candidates'][1]['selected']
    before=corridors[0]['polygon'].copy()
    for i in range(1,41):
        supplement(n,1000.1+i*.1,[dict(id=3,x=80.,y=-10.+i*.5,vx=0.,vy=5.,heading=90.)])
    n.tick()
    assert n.committed is not None,json.loads(n.control_status.msg.data)
    assert n.output.msg.valid and n.output.msg.status=='FOLLOW_LOCAL'
    after=[o for o in n.latest_scene['objects']if o['id']>=0x60000000][0]['polygon']
    assert before[:,1].min()<0. and after[:,1].min()>5.
    status=json.loads(n.candidate_status_pub.msg.data)
    assert status['candidates'][1]['selected'] and status['candidates'][1]['valid']
    # The selected blue line is exactly the executed finite local path.
    selected=next(m for m in n.candidate_markers_pub.msg.markers if m.ns=='merge_local_candidates'and m.id==1)
    assert len(selected.points)==len(n.output.msg.poses)
    assert all(p.x==q.pose.position.x and p.y==q.pose.position.y for p,q in zip(selected.points,n.output.msg.poses))
