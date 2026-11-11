import json,copy
import numpy as np
import pytest
from morai_merge.rear_yield import RearCorridorYield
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
