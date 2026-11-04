"""Finite forward progress is permission for a checked subset, never its tail."""
import json
from pathlib import Path

import numpy as np
import pytest

from morai_common.collision import trajectory_collides
from morai_navigation.lattice_inspection import InspectionConfig,inspect_candidates
from morai_navigation.lattice_road import LatticeRoad
from morai_navigation.local_route_core import LocalRouteSelector
from morai_navigation.maneuver_connector import ManeuverSettings


class Road:
    def contains(self,*args):return True


def obstacle(x,y=0.,width=4.,ident=1):
    return dict(id=ident,center=np.array([x,y,1.]),size=np.array([2.,width,2.]),yaw=0.)


def straight(speed=0.):
    ref=np.c_[np.arange(0.,100.25,.25),np.zeros(401)]
    cfg=InspectionConfig(front=3.5,rear=1.2,half_width=1.05,cruise_mps=50/3.6,
        minimum_horizon_m=35.,maximum_horizon_m=100.)
    core=LocalRouteSelector(ref,Road(),cfg,progressive_prefix_enabled=True,obstacle_follow_gap_m=2.)
    return core,np.array([0.,0.,0.,speed])


def path(offset=0.,length=80.):
    xy=np.c_[np.arange(0.,length+.01,.25),np.full(int(length/.25)+1,offset)]
    return dict(xy=xy,yaw=np.zeros(len(xy)),offset=offset,end_station=length,global_follow=offset==0.)


def test_collision_tail_becomes_finite_checked_stopping_space():
    core,pose=straight()
    objects=[obstacle(41.)]
    source=path()
    chosen,audit=core.checked_progress_prefix(source,pose,objects,0.)
    assert chosen is not None and audit['accepted']
    assert 30.<audit['available_m']<41.
    assert core.validate(chosen,pose,objects)==(True,'VALIDATED')
    assert chosen['progressive_prefix'] and chosen['braking_prefix'] and not chosen['terminal']
    assert len(chosen['xy'])<len(source['xy'])
    assert chosen['end_station']<=chosen['xy'][-1,0]+1e-6
    assert audit['target_speed_mps']<=core.finite_prefix_speed(chosen,pose,core.cfg.cruise_mps)


def test_current_body_collision_never_gets_progress_permission():
    core,pose=straight()
    chosen,_=core.checked_progress_prefix(path(),pose,[obstacle(0.)],0.)
    assert chosen is None


def test_measured_speed_must_fit_stopping_space():
    core,pose=straight(speed=13.)
    chosen,_=core.checked_progress_prefix(path(),pose,[obstacle(15.)],0.)
    assert chosen is None


def test_impossible_entry_and_offroad_are_not_rescued():
    core,pose=straight()
    source=path();source['yaw']=np.full(len(source['xy']),1.)
    assert core.checked_progress_prefix(source,pose,[obstacle(41.)],0.)[0] is None
    core.road=type('NoRoad',(),{'contains':lambda *args:False})()
    assert core.checked_progress_prefix(path(),pose,[obstacle(41.)],0.)[0] is None


def test_new_obstacle_invalidates_the_previously_clear_prefix():
    core,pose=straight()
    source,_=core.checked_progress_prefix(path(),pose,[obstacle(41.)],0.)
    chosen,_=core.checked_progress_prefix(source,pose,[obstacle(41.),obstacle(5.,ident=2)],0.)
    assert chosen is None or len(chosen['xy'])<len(source['xy'])
    if chosen is not None:assert core.validate(chosen,pose,[obstacle(41.),obstacle(5.,ident=2)])[0]


def recorded(filename='progressive_obstacle_scene.json'):
    root=Path(__file__).resolve().parents[1]
    data=json.loads((root/'tests/fixtures'/filename).read_text())
    objects=data['objects']
    for obj in objects:
        for key in ('center','size','polygon','velocity'):
            if key in obj:obj[key]=np.array(obj[key])
    ref=np.array(data['reference']);pose=np.array(data['pose'])
    cfg=InspectionConfig(front=3.5,rear=1.2,half_width=1.05,cruise_mps=50/3.6,
        minimum_horizon_m=35.,maximum_horizon_m=100.,horizon_time_s=8.)
    road=LatticeRoad(json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text()),data['links'])
    core=LocalRouteSelector(ref,road,cfg,smooth_avoidance_enabled=True,
        early_avoidance_search_enabled=True,cruise_lane_change_enabled=True,
        avoidance_distance_enabled=True,fixed_cruise_speed=True,obstacle_follow_gap_m=2.,
        progressive_prefix_enabled=True,maneuver_settings=ManeuverSettings(enabled=False))
    return core,pose,objects


def test_recorded_stop_selects_longest_clear_corridor_and_marks_exact_prefix_blue():
    core,pose,objects=recorded()
    def update():
        result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
        return result,core.update(result,pose,objects,1.,1)
    core.progressive_prefix_enabled=False
    _,before=update();assert before['path'] is None
    core.progressive_prefix_enabled=True
    result,after=update();chosen=after['path']
    assert chosen is not None and chosen['progressive_prefix'] and after['speed_mps']>0.
    audit=result['progressive_prefix_search']
    reaches=[x['available_m'] for x in audit['candidates'] if 'available_m' in x]
    assert audit['chosen']['available_m']>=max(reaches)-2.
    assert audit['chosen']['available_m']>45.
    assert core.validate(chosen,pose,objects)==(True,'VALIDATED')
    assert not trajectory_collides(chosen['xy'],chosen['yaw'],objects,core.cfg,pose[3])
    blue=[p for p in result['paths'] if p['state']=='BLUE']
    assert len(blue)==1 and blue[0]['execution_valid']
    np.testing.assert_array_equal(blue[0]['xy'],chosen['xy'])
    # A fresh replan keeps a still-valid world path rather than stopping just
    # because its complete future remains obstructed.
    _,again=update()
    assert again['path'] is not None and again['speed_mps']>0.


def test_all_red_selects_far_right_even_with_shorter_valid_left_commitment():
    ref=np.c_[np.arange(0.,140.25,.25),np.zeros(561)]
    cfg=InspectionConfig(front=3.5,rear=1.2,half_width=1.05,
        minimum_horizon_m=100.,maximum_horizon_m=100.)
    pose=np.zeros(4)
    core=LocalRouteSelector(ref,Road(),cfg,smooth_avoidance_enabled=True,
        avoidance_distance_enabled=True,progressive_prefix_enabled=True,
        maneuver_settings=ManeuverSettings(enabled=False))
    # Left and center are blocked nearby; the right is obstructed much later.
    objects=[obstacle(35.,3.9,3.,1),obstacle(40.,0.,3.,2),obstacle(70.,-3.9,3.,3)]
    clear=inspect_candidates(pose,[],cfg,ref,reference_source='GLOBAL_PATH')
    left=clear['paths'][5]
    keep=left['xy'][:,0]<=25.
    core.active=dict(xy=left['xy'][keep],yaw=left['yaw'][keep],offset=2.6,
        end_station=25.,global_follow=False,window_limited=True,
        braking_prefix=True,progressive_prefix=True)
    assert core.validate(core.active,pose,objects)[0]
    result=inspect_candidates(pose,objects,cfg,ref,reference_source='GLOBAL_PATH')
    assert all(p['obstacle_blocked'] for p in result['paths'])
    out=core.update(result,pose,objects,1.,1)
    selected=out['path']
    assert selected is not None and selected['offset']<0.
    assert selected['progress_validation']['available_m']>60.
    reaches=[v['available_m'] for v in result['progressive_prefix_search']['candidates'] if 'available_m'in v]
    assert selected['progress_validation']['available_m']==max(reaches)
    blue=[p for p in result['paths'] if p['state']=='BLUE']
    assert len(blue)==1 and blue[0]['offset_m']<0.
    np.testing.assert_array_equal(blue[0]['xy'],selected['xy'])
    assert core.validate(selected,pose,objects)==(True,'VALIDATED')


def test_longer_untrackable_prefix_does_not_hide_shorter_drivable_one():
    core,pose,objects=recorded()
    calls=[]
    def preview(path,pose,objects,target):
        available=path['progress_validation']['available_m'];calls.append(available)
        return 0. if available>45. else min(.6,target)
    core.progress_guard=preview
    result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
    out=core.update(result,pose,objects,1.,1)
    assert out['path'] is not None and 0.<out['speed_mps']<=.6
    assert max(calls)>45. and out['path']['progress_validation']['available_m']<=45.
    assert out['path']['progress_validation']['tracking_speed_mps']==.6
    assert any(v.get('reason')=='CONTROLLER_PREVIEW_NO_PROGRESS'
        for v in result['progressive_prefix_search']['candidates'])


@pytest.mark.parametrize('commanded',[None,.07098])
def test_recorded_zero_guard_stop_has_a_shorter_controller_feasible_option(commanded):
    from morai_common.safety import VehicleEnvelope
    from morai_navigation.guard_speed_preview import guard_speed_preview,GuardPreviewSettings
    from morai_navigation.pursuit_geometry import PurePursuitSettings
    core,pose,objects=recorded('guard_zero_prefix_scene.json')
    core.prefix_reaction=.85;core.prefix_deceleration=1.
    settings=GuardPreviewSettings(planning_deceleration_mps2=1.,near_samples_m=(.5,3.),
        controller_rollout=True,controller_rollout_full_horizon=True)
    pursuit=PurePursuitSettings(curvature_lookahead=True,turn_preview_angle=.35,
        steering_rate_per_second=2.,acceleration_mps2=2.)
    envelope=VehicleEnvelope(front=3.5,rear=1.2,half_width=1.05,continuous_polygon_sweep=True)
    def preview(path,pose,objects,target):
        return guard_speed_preview(path['xy'],path['yaw'],pose,objects,envelope,target,.5,
            settings,pursuit_settings=pursuit,commanded_curvature=commanded)['speed_limit_mps']
    core.progress_guard=preview
    result=inspect_candidates(pose,objects,core.cfg,core.reference,reference_source='GLOBAL_PATH')
    out=core.update(result,pose,objects,1.,1)
    assert out['path'] is not None and 0.<out['speed_mps']<1.
    assert out['path']['progress_validation']['available_m']<4.
    assert preview(out['path'],pose,objects,out['speed_mps'])>0.
    assert core.validate(out['path'],pose,objects)==(True,'VALIDATED')
