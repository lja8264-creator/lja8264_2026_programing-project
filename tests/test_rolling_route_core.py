"""New coordinator acceptance: global, early avoid, progress and return."""
import numpy as np
import pytest
from morai_navigation.rolling_route_core import RollingRouteSelector,SpeedHorizon
from morai_navigation.lattice_inspection import InspectionConfig,inspect_candidates
from morai_navigation.turn_connector import TurnSettings
from morai_common.collision import trajectory_collides


class Road:
    def contains(self,points,yaw):return bool(np.isfinite(points).all() and np.max(np.abs(points[...,1]))<7.)


def scene(horizon=35.):
    ref=np.c_[np.arange(0.,180.25,.25),np.zeros(721)]
    cfg=InspectionConfig(front=3.5,rear=1.2,half_width=1.05,cruise_mps=30/3.6,
        minimum_horizon_m=horizon,maximum_horizon_m=100.)
    core=RollingRouteSelector(ref,Road(),cfg,turn_settings=TurnSettings(enabled=False),
        obstacle_follow_gap_m=2.,progressive_prefix_enabled=True)
    return core,np.zeros(4)


def obstacle(x,y=0.,width=2.,ident=1):
    return dict(id=ident,center=np.array([x,y,1.]),size=np.array([4.,width,2.]),yaw=0.)


def update(core,pose,objects):
    result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
    out=core.update(result,pose,objects,1.,1)
    if out['path'] is not None:
        assert core.validate(out['path'],pose,objects)==(True,'VALIDATED')
        assert not trajectory_collides(out['path']['xy'],out['path']['yaw'],objects,core.cfg,pose[3])
        blue=[p for p in result['paths'] if p['state']=='BLUE']
        assert len(blue)==1
        np.testing.assert_array_equal(blue[0]['xy'],out['path']['xy'])
    return result,out


def test_clear_lane_follows_immutable_global_without_side_search():
    core,pose=scene();result,out=update(core,pose,[])
    assert core.phase=='GLOBAL' and out['state']=='FOLLOW_GLOBAL' and out['speed_mps']>0.
    assert out['path']['offset']==0. and result['rolling_planner']['candidate_count']==0


def test_distant_obstacle_is_approached_in_original_lane():
    core,pose=scene();_,out=update(core,pose,[obstacle(80.)])
    assert core.phase=='APPROACH' and out['path']['offset']==0. and out['speed_mps']>0.


def test_near_obstacle_gets_connected_pass_before_reaching_it():
    core,pose=scene();_,out=update(core,pose,[obstacle(25.)])
    assert core.phase=='AVOID' and out['speed_mps']>0.
    assert abs(out['path']['offset'])>=2.6
    assert np.linalg.norm(out['path']['xy'][0]-pose[:2])<1e-8
    assert core.pass_station>25.


def test_lateral_pass_reserves_tracking_error_against_observed_polygon():
    from dataclasses import replace
    core,pose=scene();item=obstacle(25.,width=1.8)
    item['polygon']=np.array([[23.,-.9],[27.,-.9],[27.,.9],[23.,.9]])
    _,out=update(core,pose,[item]);path=out['path']
    assert abs(path['offset'])>=2.95
    assert path['tracking_buffer_m']>=.75
    assert not trajectory_collides(path['xy'],path['yaw'],[item],
        replace(core.cfg,margin=core.cfg.margin+.75),pose[3])


def test_clear_committed_world_curve_is_retained_instead_of_reshaped():
    core,pose=scene();objects=[obstacle(25.)]
    _,first=update(core,pose,objects);original=first['path']['xy'].copy()
    sample=12;pose[:2]=original[sample];pose[2]=first['path']['yaw'][sample];pose[3]=1.
    _,next_plan=update(core,pose,objects)
    assert next_plan['path']['retained']
    np.testing.assert_allclose(next_plan['path']['xy'][:10],original[sample-1:sample+9])


def test_gap_between_obstacle_and_actual_adjacent_lane_edge_is_used():
    from morai_navigation.lattice_road import LatticeRoad
    core,pose=scene();rows=[]
    for key,y,left,right in [('a',0.,'b','c'),('b',3.5,None,'a'),('c',-3.5,'a',None)]:
        rows.append(dict(idx=key,points=[[-20.,y,0.],[200.,y,0.]],width_start=3.5,width_end=3.5,
            can_move_left_lane=bool(left),left_lane_change_dst_link_idx=left,
            can_move_right_lane=bool(right),right_lane_change_dst_link_idx=right))
    core.road=LatticeRoad(rows,['a'])
    item=obstacle(25.,width=1.8)
    item['polygon']=np.array([[23.,-.9],[27.,-.9],[27.,.9],[23.,.9]])
    _,out=update(core,pose,[item])
    assert core.phase=='AVOID' and not out['path']['rolling_partial']
    assert abs(out['path']['offset'])==pytest.approx(3.25)


def test_every_slot_blocked_chooses_more_distant_right_corridor():
    core,pose=scene(100.)
    pose[3]=3.
    objects=[obstacle(35.,3.9,3.,1),obstacle(40.,0.,3.,2),obstacle(70.,-3.9,3.,3)]
    result,out=update(core,pose,objects)
    assert core.phase=='PROGRESS' and out['path']['offset']<0.
    assert result['rolling_planner']['comparison_forward_m']>55.
    assert out['path']['rolling_forward']<=result['rolling_planner']['candidate_horizon_m'] and out['speed_mps']>0.


def test_distant_red_slots_do_not_override_clear_near_global_window():
    core,pose=scene(100.)
    objects=[obstacle(60.,3.9,3.,1),obstacle(65.,0.,3.,2),obstacle(80.,-3.9,3.,3)]
    advisory=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
    assert all(p['obstacle_blocked'] for p in advisory['paths'])
    result,out=update(core,pose,objects)
    assert core.phase=='APPROACH' and out['path']['offset']==0.
    assert result['rolling_planner']['candidate_horizon_m']==28.
    assert result['rolling_planner']['observation_horizon_m']==100.


def test_horizon_grows_with_speed_but_shrinks_gradually():
    policy=SpeedHorizon()
    assert policy.update(0.,0.,180.,0.)==28.
    medium=policy.update(30/3.6,1.,180.,0.)
    fast=policy.update(50/3.6,2.,180.,0.)
    assert 28.<medium<fast<=100.
    assert policy.update(0.,2.2,180.,0.)==pytest.approx(fast-.6)
    assert policy.update(0.,2.4,10.,0.)==10.


def test_high_speed_window_covers_braking_and_return_maneuver():
    core,pose=scene();pose[3]=50/3.6;core.prefix_deceleration=1.
    result,out=update(core,pose,[])
    assert result['rolling_planner']['candidate_horizon_m']==100.
    assert out['speed_mps']>0. and core.phase=='GLOBAL'


def test_passed_encounter_returns_then_resumes_global():
    core,pose=scene();core.pass_station=30.;core.phase='AVOID'
    pose[:]=[45.,2.6,0.,3.]
    _,out=update(core,pose,[])
    assert core.phase=='RETURN' and out['state']=='RETURN_GLOBAL' and out['path']['offset']==0.
    for x,y in [(50.,2.,),(55.,1.3),(60.,.6),(65.,.2),(70.,0.)]:
        pose[:]=[x,y,0.,3.]
        _,out=update(core,pose,[])
    assert core.phase=='GLOBAL' and core.pass_station is None and out['speed_mps']>0.


def test_untrackable_long_path_does_not_hide_other_options():
    core,pose=scene(100.)
    core.progress_guard=lambda path,*args:0. if abs(path['offset'])<2.6 else .5
    objects=[obstacle(35.,3.9,3.,1),obstacle(40.,0.,3.,2),obstacle(70.,-3.9,3.,3)]
    _,out=update(core,pose,objects)
    assert out['path'] is not None and 0.<out['speed_mps']<=.5


def test_occupied_current_body_and_invalid_input_cannot_be_reported_as_blue():
    core,pose=scene();result,out=update(core,pose,[obstacle(0.,width=20.)])
    assert out['path'] is None and out['speed_mps']==0.
    result['input_valid']=False
    assert core.update(result,pose,[],1.,1)['path'] is None


def test_avoidance_begins_before_a_stopped_car_uses_up_its_entry_distance():
    core,pose=scene()
    result,out=update(core,pose,[obstacle(32.)])
    assert core.phase=='AVOID' and not out['path']['rolling_partial']
    assert result['rolling_planner']['approach_trigger_m']>=30.
    assert abs(out['path']['offset'])>=2.6


def test_low_speed_short_entry_can_replace_a_collision_truncated_dead_end():
    core,pose=scene();objects=[obstacle(13.,width=1.8)]
    for index in range(16):
        result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
        out=core.update(result,pose,objects,1.+index*.2,index+1)
        assert result['rolling_planner']['short_transition_attempts']<=8
        if out['path'] is not None and out['path'].get('short_transition') and not out['path']['rolling_partial']:break
    path=out['path']
    assert path is not None and path.get('short_transition') and not path['rolling_partial']
    assert path['transition_m']<16. and 2.<out['speed_mps']<=core.cfg.cruise_mps
    assert core.validate(path,pose,objects)==(True,'VALIDATED')
    from dataclasses import replace
    assert not trajectory_collides(path['xy'],path['yaw'],objects,replace(core.cfg,margin=core.cfg.margin+.75),0.)


def test_retained_short_entry_releases_crawl_limit_on_clear_straight_tail():
    core,pose=scene();objects=[obstacle(13.,width=1.8)]
    for index in range(16):
        result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
        out=core.update(result,pose,objects,1.+index*.2,index+1)
        if out['path'] is not None and out['path'].get('short_transition') and not out['path']['rolling_partial']:break
    assert out['path'] is not None and out['path'].get('short_transition')
    path=out['path'];index=int(np.argmin(abs(path['xy'][:,0]-20.)))
    pose[:2]=path['xy'][index];pose[2]=path['yaw'][index];pose[3]=2.
    kept=core.committed(pose,objects,20.,60.)
    assessed=core.assess(kept,pose,objects,20.)
    assert assessed is not None and assessed.get('short_transition')
    assert assessed['rolling_cap']>=30/3.6


def test_short_entry_speed_still_obeys_controller_clearance_preview():
    core,pose=scene();core.progress_guard=lambda *args:.8
    objects=[obstacle(13.,width=1.8)]
    for index in range(16):
        result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
        out=core.update(result,pose,objects,1.+index*.2,index+1)
        if out['path'] is not None and out['path'].get('short_transition') and not out['path']['rolling_partial']:break
    assert out['path'] is not None and out['path'].get('short_transition')
    assert 0.<out['speed_mps']<=.8


def test_short_search_is_not_used_at_road_speed_and_reports_its_rejections():
    core,pose=scene();pose[3]=8.
    result,out=update(core,pose,[obstacle(7.,width=20.)])
    assert out['path'] is None
    assert result['rolling_planner']['short_transition_attempts']==0
    assert result['rolling_planner']['rejection_counts']


def test_far_road_tail_does_not_discard_a_checked_near_adjacent_lane_prefix():
    class Taper:
        def contains(self,points,yaw):
            return bool(np.isfinite(points).all() and np.max(np.abs(points[...,1]))<7. and
                np.all((points[...,0]<22.) | (np.abs(points[...,1])<1.7)))
    core,pose=scene();core.road=Taper()
    path=core.curve(pose,0.,28.,3.25,16.)
    assert core.validate(path,pose,[])[1]=='OUTSIDE_MAPPED_ROAD'
    path.update(tracking_buffer_m=.75)
    prefix,audit=core.checked_progress_prefix(path,pose,[],0.)
    assert prefix is not None and prefix['shape_prefix'] and audit['accepted']
    assert core.validate(prefix,pose,[])==(True,'VALIDATED')
    assert prefix['end_station']<path['end_station']
    assert core.finite_prefix_speed(prefix,pose,2.)>0.


def test_short_prefix_never_cuts_away_an_invalid_start_or_occupied_body():
    core,pose=scene();path=core.curve(pose,0.,28.,3.25,16.)
    assert core.checked_progress_prefix(path,pose,[obstacle(0.,width=20.)],0.)[0] is None
    path=dict(path,xy=path['xy']+[0.,3.])
    assert core.checked_progress_prefix(path,pose,[],0.)[0] is None


def test_red_advisory_slots_cannot_force_a_new_search_over_a_safe_committed_curve():
    core,pose=scene();objects=[obstacle(25.)];_,first=update(core,pose,objects)
    index=12;pose[:2]=first['path']['xy'][index];pose[2]=first['path']['yaw'][index];pose[3]=1.
    result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
    for candidate in result['paths']:candidate['obstacle_blocked']=True
    out=core.update(result,pose,objects,2.,2)
    assert out['path'] is not None and out['path']['retained']
    assert core.validate(out['path'],pose,objects)==(True,'VALIDATED')


def test_short_transition_lengths_retain_speed_and_dynamics_floor():
    from morai_navigation.lane_change_transition import low_speed_transitions,transition_length
    assert low_speed_transitions(0.,3.25,16.)==(14.,12.,10.,8.)
    assert low_speed_transitions(4.,3.25,20.)==()
    assert low_speed_transitions(0.,0.,16.)==()
    for length in low_speed_transitions(3.,3.25,16.):
        assert length>=transition_length(3.,3.25,8.)


def test_curved_map_entry_is_pose_anchored_without_a_first_sample_steering_jump():
    angle=np.arange(0.,1.501,.005);radius=40.
    reference=np.c_[radius*np.sin(angle),radius*(1.-np.cos(angle))]
    from morai_navigation.lattice_core import projection,wrap
    core,_=scene();core=RollingRouteSelector(reference,core.road,core.cfg,turn_settings=TurnSettings(enabled=False))
    yaw=.137;origin=np.array([radius*np.sin(yaw),radius*(1.-np.cos(yaw))])
    pose=np.r_[origin+.8*np.array([-np.sin(yaw),np.cos(yaw)]),yaw,2.]
    station,*_=projection(reference,pose)
    path=core.curve(pose,station,28.,3.25,16.)
    np.testing.assert_allclose(path['xy'][0],pose[:2],atol=1e-10)
    assert abs(float(wrap(path['yaw'][0]-pose[2])))<.01
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path['xy'],axis=0),axis=1))]
    assert np.max(np.abs(np.gradient(path['yaw'],arc)))<core.cfg.max_curvature


def test_occupied_destination_is_reported_without_moving_the_user_goal():
    base,pose=scene();reference=np.c_[np.arange(0.,20.25,.25),np.zeros(81)]
    core=RollingRouteSelector(reference,base.road,base.cfg,turn_settings=TurnSettings(enabled=False))
    goal=core.reference[-1].copy();result,out=update(core,pose,[obstacle(20.,ident=42)])
    assert result['rolling_planner']['goal_body_occupied']
    assert result['rolling_planner']['goal_blocking_obstacle_ids']==[42]
    np.testing.assert_array_equal(core.reference[-1],goal)
    assert not out['terminal']
