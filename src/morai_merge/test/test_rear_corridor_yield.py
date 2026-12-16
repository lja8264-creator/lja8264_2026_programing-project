import json,copy
import numpy as np
import pytest
from morai_merge.rear_yield import RearCorridorYield, rear_prediction_line
from morai_merge.connector import connector
from morai_merge.geometry import Line
from morai_merge.gap import Policy
from morai_navigation.lattice_inspection import InspectionConfig
from morai_merge.execution_context import mark_scope,read_scope
from vehicle_state_interface_msgs.msg import TrackedObstacles
from test_merge_node import stamp
from test_accelerating_admission import long_merging
from test_simulator_objects import supplement
from test_coordinator import feed


def actor(x,speed=27.):
    polygon=np.array([[x-2.5,-1.],[x+3.5,-1.],[x+3.5,1.],[x-2.5,1.]])
    ob=dict(id=0x40000001,source_id=1,polygon=polygon,center=np.array([x+.5,0.,1.]),
        size=np.array([6.,2.,1.5]),velocity=np.array([speed,0.]),velocity_uncertainty=.25,
        yaw=0.,extra_padding=.25,turn_rate=0.)
    track=dict(id=ob['id'],motion_verified=True,partial=False,coasting=False,
        observation_velocity=np.array([speed,0.]))
    return ob,track


def inputs():
    target=Line([[-200.,0.],[1000.,0.]])
    section=type('Section',(),dict(target=target,width=3.5))()
    pose=np.array([40.,3.5,0.,15.]);cfg=InspectionConfig();policy=Policy(minimum_gap_m=3.)
    path=connector(target,pose,180.)
    return section,pose,cfg,policy,path


def test_rear_swept_overlap_holds_one_speed_until_the_entire_passer_is_ahead():
    section,pose,cfg,policy,path=inputs();gate=RearCorridorYield();coverage=dict(valid=True,occluded=False,rear_m=150.)
    ob,track=actor(20.)
    result=gate.update(section,pose,[ob],[track],coverage,path,1000.,cfg,policy)
    assert not result['admission_clear']and result['hold_speed_mps']==15.
    assert result['overlap_ids']==[ob['id']]and gate.corridors
    pose[3]=14.8;ob,track=actor(43.)
    result=gate.update(section,pose,[ob],[track],coverage,path,1000.1,cfg,policy)
    assert not result['admission_clear']and result['hold_speed_mps']==15.
    ob,track=actor(53.)
    result=gate.update(section,pose,[ob],[track],coverage,path,1000.2,cfg,policy)
    assert result['admission_clear']and result['passed_ids']==[ob['id']]
    assert result['target_speed_mps']==policy.cruise_mps


def test_highway_prediction_line_stays_inside_bend():
    lane = Line([[0., 0.], [10., 0.], [30., 10.]])
    obstacle, _ = actor(2., 25.)
    obstacle['velocity'][1] = -2.
    line = rear_prediction_line(lane, 3.5, obstacle, 1.45)
    assert line.shape == (2, 2)
    assert np.allclose(line[:, 1], 0.)
    assert 10. < line[1, 0] < 14.
    assert all(lane.project(point).distance <= 1.71 for point in np.linspace(*line, 100))


def test_highway_blocks_displayed_rear_sweep_even_when_arrival_times_differ():
    section, pose, cfg, _, path = inputs()
    policy = Policy(cruise_mps=100. / 3.6)
    section.key = 'ramp'
    pose[3] = 24.
    gate = RearCorridorYield(1.45, speed_match_on_ramp=True)
    coverage = dict(valid=True, occluded=False, rear_m=150.)
    obstacle, track = actor(25., 24.)
    result = gate.update(section, pose, [obstacle], [track], coverage, path,
                         1000., cfg, policy, highway=True)
    assert result['prediction_overlap_ids'] == [obstacle['id']]
    assert np.allclose(gate.corridors[0]['prediction_path'], [[25.5, 0.], [60.3, 0.]])
    assert result['reason'] == 'WAIT_REAR_PREDICTION_OVERLAP'
    assert not result['admission_clear']
    assert result['target_speed_mps'] == pose[3]
    obstacle, track = actor(-10., 24.)
    for elapsed, allowed in [(1.99, False), (2., True)]:
        result = gate.update(section, pose, [obstacle], [track], coverage, path,
                             1000. + elapsed, cfg, policy, highway=True)
        assert not result['prediction_overlap_ids']
        assert result['admission_clear'] is allowed


def test_highway_yield_survives_clear_frames_but_never_overrides_a_new_hazard():
    section,pose,cfg,policy,path=inputs()
    section.key = 'ramp'
    gate = RearCorridorYield(speed_match_on_ramp=True)
    coverage = dict(valid=True, occluded=False, rear_m=150.)

    def decide(now, position):
        obstacle, track = actor(position)
        return gate.update(section, pose, [obstacle], [track], coverage, path,
                           now, cfg, policy, highway=True)

    assert not decide(1000., 20.)['admission_clear']
    assert not decide(1000.5, 25.)['admission_clear']
    assert decide(1001.99, 53.)['reason'] == 'HIGHWAY_YIELD_HOLD'
    assert decide(1002., 53.)['admission_clear']
    assert not decide(1002.1, 30.)['admission_clear']
    assert not decide(1004.2, 30.)['admission_clear']
    assert decide(1004.3, 53.)['admission_clear']


@pytest.mark.parametrize('entry_kmh, expected_kmh', [(84.7, 84.7), (62., 62.), (0., 0.), (105., 100.)])
def test_highway_yield_target_does_not_ratchet_down(entry_kmh, expected_kmh):
    section, pose, cfg, policy, path = inputs()
    section.key = 'ramp'
    policy = Policy(cruise_mps=100. / 3.6)
    gate = RearCorridorYield(speed_match_on_ramp=True)
    coverage = dict(valid=True, occluded=False, rear_m=150.)
    for elapsed, speed, position in [(0., entry_kmh, 37.), (.5, 0., 53.), (1.9, 0., 53.)]:
        pose[3] = speed / 3.6
        obstacle, track = actor(position)
        result = gate.update(section, pose, [obstacle], [track], coverage, path,
                             1000. + elapsed, cfg, policy, highway=True)
        assert not result['admission_clear']
        assert result['target_speed_mps'] * 3.6 == pytest.approx(expected_kmh)
        assert result['highway_yield_target_mps'] == result['target_speed_mps']


def test_front_distance_does_not_participate_in_rear_corridor_admission():
    section,pose,cfg,policy,path=inputs();gate=RearCorridorYield();ob,track=actor(60.,5.)
    result=gate.update(section,pose,[ob],[track],dict(valid=True,occluded=False,rear_m=150.),path,1000.,cfg,policy)
    assert result['admission_clear']and not result['front_distance_following']
    assert result['target_speed_mps']==policy.cruise_mps


def test_missing_rear_coverage_holds_speed_instead_of_granting_a_merge():
    section,pose,cfg,policy,path=inputs();gate=RearCorridorYield()
    result=gate.update(section,pose,[],[],None,path,1000.,cfg,policy)
    assert not result['admission_clear']and result['hold_speed_mps']==15.
    assert result['reason']=='WAIT_REAR_OBSERVATION'


def test_rear_yield_scope_is_bound_to_the_original_route_and_scan():
    msg=TrackedObstacles();msg.header.frame_id='mgeo_local';msg.header.stamp=stamp(1000.);msg.map_id=1;msg.valid=True
    mark_scope(msg,[999,0],False,23.,rear_yield=True)
    assert read_scope(msg,1000.1,[999,0],'mgeo_local',1)['rear_yield']
    assert read_scope(msg,1000.1,[998,0],'mgeo_local',1)is None
    assert read_scope(msg,1000.6,[999,0],'mgeo_local',1)is None


def test_connected_policy_keeps_ramp_speed_then_merges_after_the_rear_car_passes(long_merging):
    n=long_merging;n.rear_policy_enabled=True
    initial=1000.1;committed=False;waited=0
    for i in range(35):
        t=initial+i*.1;ego=40.+15.*i*.1;rear=20.+27.*i*.1
        supplement(n,t,[dict(id=3,x=rear,vx=27.)]);feed(n,t,xy=(ego,3.5),speed=15.,coverage=False);n.tick()
        status=json.loads(n.control_status.msg.data)
        if n.committed is not None:
            assert n.output.msg.status=='MERGE_LOCAL'and n.output.msg.target_speed_mps>=15.,status
            assert n.follow_report is None
            committed=True;break
        waited+=1
        assert n.output.msg.valid and not n.output.msg.blocked,status
        assert n.output.msg.status=='MERGE_KEEP_LANE'
        assert n.output.msg.target_speed_mps==pytest.approx(15.),status
    assert waited>=10 and committed


def test_connected_new_policy_does_not_cap_merge_to_a_pulling_away_front_car(long_merging):
    n=long_merging;n.rear_policy_enabled=True
    supplement(n,1000.1,[dict(id=3,x=120.,vx=20.)]);n.tick()
    status=json.loads(n.control_status.msg.data)
    assert n.committed is not None and n.output.msg.valid,status
    assert n.follow_report is None and n.last_report['gap']['merge_speed_cap_mps']==n.max_speed
    assert status['rear_corridor_policy']['front_distance_following']is False


def test_new_merge_mode_keeps_current_body_collision_protection(long_merging):
    n=long_merging;n.rear_policy_enabled=True
    supplement(n,1000.1,[]);n.tick();assert n.committed is not None
    supplement(n,1000.2,[dict(id=3,x=40.,y=3.5,vx=1.)]);n.tick()
    assert n.committed is not None and n.output.msg.blocked
    assert 'CURRENT_BODY_OCCUPIED'in n.output.msg.status


def test_clear_rear_corridor_is_not_vetoed_by_hypothetical_rear_braking_forecasts(long_merging):
    n=long_merging;n.rear_policy_enabled=True
    supplement(n,1000.1,[dict(id=3,x=0.,vx=27.)]);n.tick()
    status=json.loads(n.control_status.msg.data)
    assert status['rear_corridor_policy']['admission_clear'],status
    assert n.committed is not None and n.output.msg.valid,status
    assert n.validator.rear_yield_admission and n.output.msg.target_speed_mps>=15.


def test_reanchoring_does_not_move_the_original_lateral_completion_goal(long_merging):
    n=long_merging;n.rear_policy_enabled=True
    supplement(n,1000.1,[]);n.tick();assert n.committed is not None
    goal=n.committed['lateral_goal_station']
    n.committed['path']['merge_target_station']=goal+100.
    xy=n.committed['section'].target.at(goal+1.)[:2]
    for i,x in enumerate([60.,80.,100.,float(xy[0])]):
        t=1000.1+(i+1)*1.4
        supplement(n,t,[]);feed(n,t,xy=(x,0.),speed=15.,coverage=False);n.tick()
    status=json.loads(n.control_status.msg.data)
    assert n.committed is not None and n.committed['lateral_goal_station']==goal
    assert n.follow_section is not None and n.output.msg.status=='MERGE_LOCAL_FOLLOW',status


@pytest.mark.parametrize('station,departed',[(46.,False),(70.,True)])
def test_valid_world_curve_is_kept_despite_soft_tracking_refresh(long_merging,station,departed):
    n=long_merging;n.rear_policy_enabled=True
    supplement(n,1000.1,[]);n.tick();original=n.committed['path']
    path=original['xy'];yaw=original['yaw'];i=int(np.argmin(abs(path[:,0]-station)))
    supplement(n,1002.1,[]);feed(n,1002.1,xy=path[i],yaw=yaw[i],speed=15.,coverage=False);n.tick()
    assert n.committed['departed']is departed and n.committed['path']is original
    i+=2
    supplement(n,1002.2,[]);feed(n,1002.2,xy=path[i]+[0.,.2],yaw=yaw[i]+.08,speed=15.,coverage=False);n.tick()
    status=json.loads(n.control_status.msg.data)
    assert n.output.msg.valid and n.committed['path']is original,status
    assert status['tracking']['refresh']and status['tracking']['retained_world_curve']


@pytest.mark.parametrize('lateral,valid',[(.6,True),(1.1,False)])
def test_committed_curve_is_not_reanchored_on_tracking_error(long_merging,lateral,valid):
    n=long_merging;n.rear_policy_enabled=True
    supplement(n,1000.1,[]);n.tick();original=n.committed['path']
    i=int(np.argmin(abs(original['xy'][:,0]-70.)))
    yaw=original['yaw'][i];normal=np.array([-np.sin(yaw),np.cos(yaw)])
    xy=original['xy'][i]+lateral*normal
    supplement(n,1002.1,[]);feed(n,1002.1,xy=xy,yaw=yaw,speed=15.,coverage=False);n.tick()
    status=json.loads(n.control_status.msg.data)
    assert n.committed['path']is original and n.recovery_audit is None,status
    assert n.output.msg.valid is valid,status
    if valid:assert n.tracking_audit['retained_world_curve']
    else:assert 'ENTRY_MISMATCH'in n.output.msg.status


def test_rear_admission_uses_constant_width_despite_lateral_velocity_error():
    section, pose, cfg, policy, path = inputs()
    section.key = 'ramp'
    obstacle, track = actor(25., 24.)
    obstacle['velocity'][1] = 1.2
    track['observation_velocity'][1] = -1.5
    gate = RearCorridorYield(1.45)
    audit = gate.update(section, pose, [obstacle], [track],
                        dict(valid=True, occluded=False, rear_m=150.),
                        path, 1000., cfg, policy, highway=True)
    corridor = gate.corridors[0]
    assert np.allclose(corridor['polygon'], [[22.5, -1.], [63.6625, -1.],
                                             [63.6625, 1.], [22.5, 1.]])
    assert audit['prediction_overlap_ids'] == [obstacle['id']]
    assert not audit['admission_clear']
    assert obstacle['velocity'][1] == 1.2


def test_rear_rectangle_reserves_body_width_before_bend():
    from morai_merge.motion_corridors import motion_corridors
    lane = Line([[-10., 0.], [10., 0.], [30., 10.]])
    ob, track = actor(2., 25.)
    corridor = motion_corridors([ob], [track], 1.45, rear_lane=lane, lane_width=3.5)[0][0]
    polygon = corridor['polygon']
    assert polygon.shape == (4, 2)
    assert np.allclose(polygon[:, 1], [-1., -1., 1., 1.])
    assert 10. < polygon[:, 0].max() < 12.
    assert polygon[:, 0].max() == pytest.approx(corridor['prediction_path'][-1, 0] + 3.)
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        assert all(lane.project(p).distance <= 1.75 for p in np.linspace(a, b, 50))


def test_highway_veto_includes_tail_beyond_transition():
    section, pose, cfg, policy, _ = inputs()
    section.key = 'ramp'
    obstacle, track = actor(25., 24.)
    xy = np.array([[40., 3.5], [42., 3.5], [46., 3.5], [49., 3.5], [58., 0.]])
    path = dict(xy=xy, yaw=np.zeros(len(xy)), transition_m=2.)
    gate = RearCorridorYield(1.45, speed_match_on_ramp=True)
    result = gate.update(section, pose, [obstacle], [track],
                         dict(valid=True, occluded=False, rear_m=150.),
                         path, 1000., cfg, policy, highway=True)
    assert result['prediction_overlap_ids'] == [obstacle['id']]
    assert not result['admission_clear']


def test_new_overlap_revokes_pending_highway_entry(long_merging):
    node = long_merging
    node.rear_policy_enabled = True
    node.merge_zone_active = True
    section, pose, cfg, policy, path = inputs()
    section.key = 'ramp'
    node.committed = dict(path=path, section=section, departed=False)
    node.merge_in_progress = True
    ob, track = actor(25., 24.)
    scene = dict(section=section, pose=pose, objects=[ob], gap_objects=[track],
                 coverage=dict(valid=True, occluded=False, rear_m=150.))
    node._entry_braking_conflict = lambda *args: False
    report = node._rear_admission({}, scene, 1000.)
    assert node.rear_policy_audit['prediction_overlap_ids'] == [ob['id']]
    assert not report['merge_allowed'] and not node.last_intent['valid']
    assert node.committed is None and not node.merge_in_progress
