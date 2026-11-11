import math
from dataclasses import replace
import numpy as np
import pytest
from morai_merge.geometry import Line,joined
from morai_merge.map_sections import MergeMap,Section
from morai_merge.gap import Policy,assess,MergeAdvisor


def link(key,points,a,b,**kw):
    return dict(idx=key,points=np.asarray(points).tolist(),from_node_idx=a,to_node_idx=b,
                width_start=3.5,width_end=3.5,**kw)


def scene(y=3.5,height=0.,length=180.):
    x=np.arange(0.,length+.1,1.);u=np.clip((x-length+50.)/50.,0.,1.)
    ramp=np.c_[x,y*(1-10*u**3+15*u**4-6*u**5),np.zeros(len(x))]
    rows=[link('ramp',ramp,'r','join'),
          link('main',[[-160,0,height],[length,0,height]],'m','join'),
          link('out',[[length,0,0],[length+170,0,0]],'join','end')]
    route=joined([rows[0],rows[2]]);m=MergeMap(rows)
    return m,route,m.sections(route,['ramp','out'])


def object_at(key,x,y=0.,speed=15.,verified=True,halfwidth=1.,**kw):
    return dict(id=key,polygon=np.array([[x-2,y-halfwidth],[x+2,y-halfwidth],
        [x+2,y+halfwidth],[x-2,y+halfwidth]]),velocity=np.array([speed,0.]),
        motion_verified=verified,**kw)


def coverage():return dict(valid=True,occluded=False,front_m=100.,rear_m=150.)
def ego(x=40.,v=15.):return np.array([x,3.5,0.,v])


def test_map_finds_merge_and_route_selects_downstream_lane():
    m,route,sections=scene();assert len(sections)==1
    s=sections[0]
    assert s.target_link=='main' and s.downstream_route_lane=='out'
    assert s.start_s<5 and s.end_s>180 and s.adjacent_distance_m==pytest.approx(3.5)


def test_unambiguous_route_eight_metres_after_merge_still_selects_target_lane():
    m,r,ss=scene();end=ss[0].end_s
    short=Line(r.slice(0.,end+8.))
    result=m.sections(short,['ramp','out'])
    assert len(result)==1 and result[0].downstream_route_lane=='out'
    assert not m.sections(Line(r.slice(0.,end+.5)),['ramp','out'])


def test_parallel_road_without_merge_topology_is_not_merge():
    m,r,_=scene();rows=list(m.rows.values());rows[1]=dict(rows[1],to_node_idx='other')
    assert not MergeMap(rows).sections(r,['ramp','out'])


@pytest.mark.parametrize('case',['opposing','crossing','overpass','far'])
def test_wrong_roads_are_not_merge_candidates(case):
    m,r,_=scene();rows=list(m.rows.values())
    if case=='opposing':rows[1]=dict(rows[1],points=[[350,0,0],[180,0,0]])
    if case=='crossing':rows[1]=dict(rows[1],points=[[180,-150,0],[180,0,0]])
    if case=='overpass':rows[1]=dict(rows[1],points=[[-160,0,10],[180,0,10]])
    if case=='far':return assertion_no_far()
    assert not MergeMap(rows).sections(r,['ramp','out'])

def assertion_no_far():assert not scene(10.)[2]


def test_immediate_lane_is_selected_without_crossing_two_lanes():
    m,r,_=scene();rows=list(m.rows.values())
    # Another incoming lane converges from farther away; immediate main lane wins.
    x=np.arange(-160.,180.1);u=np.clip((x-130.)/50.,0.,1.)
    inner=np.c_[x,-3.5*(1-10*u**3+15*u**4-6*u**5),np.zeros(len(x))]
    rows.append(link('inner',inner,'i','join'))
    sections=MergeMap(rows).sections(r,['ramp','out'])
    assert len(sections)==1 and sections[0].target_link=='main'


def test_safe_front_and_rear_gap_and_ttc():
    _,_,ss=scene();result=assess(ss[0],ego(),[object_at(1,110),object_at(2,-30)],coverage())
    assert result['safe'] and result['speed_matched']
    assert result['front']['id']==1 and result['rear']['id']==2
    assert result['rear']['ttc_s']is None


def test_fast_rear_cannot_be_ignored():
    _,_,ss=scene();result=assess(ss[0],ego(),[object_at(2,10,speed=25.)],coverage())
    assert not result['safe'] and result['rear']['ttc_s']<3.


def test_distant_faster_rear_is_checked_as_well_as_nearest():
    _,_,ss=scene();result=assess(ss[0],ego(),[object_at(2,0,speed=15.),object_at(3,-20,speed=25.)],coverage())
    assert result['rear']['id']==2 and 3 in result['checked_ids']
    assert not result['safe']


def test_straddling_and_overlapping_footprints_block():
    _,_,ss=scene();result=assess(ss[0],ego(),[object_at(1,40,y=2.,halfwidth=1.2)],coverage())
    assert not result['safe'] and result['overlap_ids']==[1]


@pytest.mark.parametrize('fault',['motion','coasting','partial','occluded','short_rear','missing'])
def test_unknown_or_insufficient_rear_view_never_approves_empty_lane(fault):
    _,_,ss=scene();objects=[object_at(1,-20)];c=coverage()
    if fault=='motion':objects[0]['motion_verified']=False
    if fault=='coasting':objects[0]['coasting']=True
    if fault=='partial':objects[0]['partial']=True
    if fault=='occluded':c['occluded']=True
    if fault=='short_rear':c['rear_m']=10.
    if fault=='missing':c=None
    assert not assess(ss[0],ego(),objects,c)['safe']


def test_adjacent_unrelated_lane_object_is_not_target_lane_vehicle():
    _,_,ss=scene();result=assess(ss[0],ego(),[object_at(1,40,y=7.)],coverage())
    assert result['safe'] and result['front']is None and result['rear']is None


def test_merge_waits_for_acceleration_and_mainline_speed_match():
    _,r,ss=scene();a=MergeAdvisor(r,ss)
    assert a.update(ego(0),[],coverage(),(1,0),1.)['state']=='ACCELERATE_IN_LANE'
    a=MergeAdvisor(r,ss)
    out=a.update(ego(10,v=5.),[],coverage(),(1,100),1.1)
    assert not out['merge_allowed']
    a=MergeAdvisor(r,ss)
    assert a.update(ego(40,v=15.),[object_at(2,100.,speed=10.)],coverage(),(1,0),1.)['state']=='MATCH_MAINLINE_SPEED'


def test_only_advancing_scans_confirm_and_new_hazard_withdraws_reference():
    _,r,ss=scene();a=MergeAdvisor(r,ss)
    for t in [1.,1.2,1.4]:
        out=a.update(ego(),[],coverage(),(1,0),t)
        assert not out['merge_allowed']
    a=MergeAdvisor(r,ss)
    for t,ns in [(1.,0),(1.2,200000000),(1.4,400000000)]:out=a.update(ego(),[],coverage(),(1,ns),t)
    assert out['state']=='MERGE_READY' and out['reference_request']
    out=a.update(ego(),[object_at(2,10,speed=25.)],coverage(),(1,500000000),1.5)
    assert not out['merge_allowed'] and not out['reference_request']


def test_end_of_acceleration_lane_brakes_instead_of_forcing_merge():
    _,r,ss=scene();a=MergeAdvisor(r,ss)
    # Reinitialization represents a fresh route/start near the end.
    out=a.update(np.array([178.,.01,0.,10.]),[],None,(1,0),1.)
    assert out['state']=='WAIT_AT_END' and out['recommended_speed_mps']==0
    assert not out['merge_allowed']


def test_early_map_preview_reports_distance_without_requesting_change():
    _,r,ss=scene();ss=[replace(ss[0],start_s=30.)];a=MergeAdvisor(r,ss)
    out=a.update(ego(0),[],None,(1,0),1.)
    assert out['state']=='APPROACH_MERGE' and out['distance_to_start_m']>20
    assert not out['merge_allowed']

def test_object_cutting_into_target_lane_during_change_is_not_ignored():
    _,_,ss=scene();o=object_at(1,40,y=7.);o['velocity']=np.array([15.,-2.])
    assert not assess(ss[0],ego(),[o],coverage())['safe']


def test_uncertain_velocity_reduces_future_rear_gap():
    _,_,ss=scene();o=object_at(2,-10,speed=15.)
    assert assess(ss[0],ego(),[o],coverage())['safe']
    o['velocity_uncertainty_mps']=5.
    assert not assess(ss[0],ego(),[o],coverage())['safe']


def test_policy_cannot_use_nonfinite_or_zero_gap_parameters():
    for p in [Policy(rear_ttc_s=0.),Policy(front_headway_s=float('nan')),Policy(confirm_scans=True)]:
        with pytest.raises(ValueError):p.validate()

def test_pose_teleport_requires_a_new_route_instead_of_reusing_gap_confirmation():
    _,r,ss=scene();a=MergeAdvisor(r,ss)
    a.update(ego(40),[],coverage(),(1,0),1.)
    with pytest.raises(ValueError,match='POSE_CHANGE_REQUIRES_NEW_ROUTE'):
        a.update(ego(60),[],coverage(),(1,100000000),1.1)
    with pytest.raises(ValueError,match='POSE_CHANGE_REQUIRES_NEW_ROUTE'):
        a.update(ego(40),[],coverage(),(1,200000000),1.2)

def test_actual_katri_route_has_single_adjacent_merge_target():
    import json
    from pathlib import Path
    root=Path(__file__).resolve().parents[3]
    rows=json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text())
    d=json.loads((Path(__file__).parent/'fixtures/katri_merge_route.json').read_text())
    ss=MergeMap(rows).sections(Line(d['points']),d['links'])
    assert len(ss)==1
    assert ss[0].ramp_link=='A219BS010093' and ss[0].target_link=='A219BS010094'
    assert ss[0].downstream_route_lane=='A219BS010430'
    assert ss[0].end_s-ss[0].start_s>60.

def test_loop_or_crossing_projection_cannot_silently_choose_a_different_branch():
    line=Line([[0,0],[20,0],[20,20],[0,20],[0,0],[20,0]])
    with pytest.raises(ValueError,match='Ambiguous centreline projection'):
        line.project([10,0],unique=True)
    assert line.project([10,0],previous=5.,forward=20.,unique=True).station==pytest.approx(10.)

def test_stationary_signed_speed_noise_does_not_inhibit_ramp_travel():
    _,route,sections=scene();advisor=MergeAdvisor(route,sections)
    out=advisor.update(ego(40.,v=-1e-6),[],None,(1,0),1.)
    assert out['state']=='WAIT_PERCEPTION' and out['recommended_speed_mps']>0.
    with pytest.raises(ValueError,match='Invalid merge pose'):
        MergeAdvisor(route,sections).update(ego(40.,v=-.5),[],None,(1,0),1.)

def test_end_wait_has_zero_target_instead_of_asymptotic_creep():
    _,route,sections=scene();s=sections[0];a=MergeAdvisor(route,sections)
    point=route.at(s.end_s-5.1)
    out=a.update(np.array([point[0],point[1],route.heading(s.end_s-5.1),0.]),[],None,(1,0),1.)
    assert out['state']=='WAIT_AT_END' and out['recommended_speed_mps']==0.

def test_curve_tracking_heading_error_before_zone_does_not_inhibit_normal_route():
    from dataclasses import replace
    _,route,sections=scene();sections=[replace(sections[0],start_s=100.)]
    out=MergeAdvisor(route,sections).update(np.array([40.,3.5,.8,10.]),[],None,(1,0),1.)
    assert out['state']=='APPROACH_MERGE' and not out['merge_allowed']
