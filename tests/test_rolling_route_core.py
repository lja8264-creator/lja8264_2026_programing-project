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
