import numpy as np
import pytest
from morai_merge.gap import Policy,MergeAdvisor,assess
from morai_merge.rolling_wait import RollingWait
from test_merge_core import scene,ego,object_at,coverage
from test_coordinator import coordinator,feed


def immediate():return Policy(minimum_acceleration_distance_m=0.,confirm_s=0.,confirm_scans=1)


def test_stopped_car_on_target_lane_does_not_stop_clear_ramp():
    _,route,sections=scene();advisor=MergeAdvisor(route,sections,immediate())
    result=advisor.update(ego(20.,15.),[object_at(1,50.,speed=0.)],coverage(),(1,0),1.)
    assert not result['merge_allowed'] and result['state']=='ROLLING_WAIT'
    assert result['recommended_speed_mps']>=12.
    assert result['gap']['front']['speed_mps']==0.


def test_alongside_car_holds_merge_but_keeps_ramp_moving():
    _,route,sections=scene();a=MergeAdvisor(route,sections,immediate())
    result=a.update(ego(20.,15.),[object_at(1,20.,speed=20.)],coverage(),(1,0),1.)
    assert result['gap']['overlap_ids']==[1] and not result['merge_allowed']
    assert result['recommended_speed_mps']>=12.
    assert result['rolling_wait']['forecast_only']


def test_passing_car_is_allowed_to_go_by_then_merges_from_a_fresh_gap():
    _,route,sections=scene(length=280.);p=immediate();a=MergeAdvisor(route,sections,p)
    x=20.;v=15.;car=0.;history=[]
    for i in range(180):
        t=1.+i*.1
        result=a.update(ego(x,v),[object_at(1,car,speed=20.)],coverage(),(i+1,0),t)
        history.append((x,v,result))
        if result['merge_allowed']:break
        target=min(15.,result['recommended_speed_mps'])
        v+=max(-2.*.1,min(2.*.1,target-v));x+=v*.1;car+=20.*.1
    assert result['merge_allowed'],result
    assert i>20 and min(r[1]for r in history)>=12.-1e-6
    assert all(not r[2]['merge_allowed']for r in history[:-1])
    assert result['gap']['safe'] and result['gap']['front']['id']==1
    assert any(r[2].get('rolling_wait',{}).get('active')for r in history)


def test_safe_later_forecast_never_approves_an_unsafe_current_gap():
    _,route,sections=scene();a=MergeAdvisor(route,sections,immediate())
    r=a.update(ego(20.,15.),[object_at(1,0.,speed=20.)],coverage(),(1,0),1.)
    assert r['rolling_wait']['predicted_gap_after_s']is not None
    assert not r['gap']['safe'] and not r['merge_allowed']


def test_slow_lead_can_be_passed_on_ramp_before_merging_ahead():
    _,route,sections=scene();a=MergeAdvisor(route,sections,immediate())
    x=20.;v=15.;car=50.
    for i in range(100):
        result=a.update(ego(x,v),[object_at(1,car,speed=0.)],coverage(),(i+1,0),1.+i*.1)
        if result['merge_allowed']:break
        assert result['recommended_speed_mps']>0.
        x+=v*.1
    assert result['merge_allowed'] and result['gap']['rear']['id']==1
    assert result['gap']['merge_speed_cap_mps']==pytest.approx(60/3.6)


def test_speed_matching_has_direction_and_rear_car_cannot_set_zero_speed_cap():
    _,_,sections=scene()
    r=assess(sections[0],ego(40.,15.),[object_at(1,0.,speed=0.)],coverage(),immediate())
    assert r['safe'] and r['speed_matched'] and r['merge_speed_cap_mps']==pytest.approx(60/3.6)
    r=assess(sections[0],ego(40.,10.),[object_at(1,100.,speed=20.)],coverage(),immediate())
    assert r['safe'] and r['speed_matched']
    r=assess(sections[0],ego(40.,15.),[object_at(1,100.,speed=10.)],coverage(),immediate())
    assert r['safe'] and not r['speed_matched']


def test_repeated_gap_replanning_does_not_staircase_speed_to_zero():
    p=immediate();wait=RollingWait();minimum=15.
    gap=dict(safe=False,traffic=[dict(id=1,verified=True,lo_m=-4.,hi_m=1.,speed_mps=24.,sigma_mps=0.)])
    speed=15.
    for i in range(200):
        result=wait.update(gap,speed,80.,i*.1,p)
        speed=min(speed,result['speed_cap_mps']);minimum=min(minimum,speed)
    assert 12.-1e-6<=minimum<=13.


def test_yield_speed_reduction_is_gentle_and_end_bound_can_still_stop():
    _,route,sections=scene();p=immediate();a=MergeAdvisor(route,sections,p)
    previous=None
    for i in range(20):
        result=a.update(ego(20.,15.),[object_at(1,0.,speed=20.)],coverage(),(i+1,0),1.+i*.1)
        cap=result['rolling_wait']['speed_cap_mps']
        if previous is not None:assert previous-cap<=p.gap_wait_deceleration_mps2*.1+1e-8
        previous=cap
    a=MergeAdvisor(route,sections,p);at=sections[0].end_s-5.1;point=route.at(at)
    result=a.update(np.r_[point[:2],route.heading(at),0.],[],coverage(),(1,0),1.)
    assert result['state']=='WAIT_AT_END' and result['recommended_speed_mps']==0.


def test_coordinator_defers_to_valid_ramp_path_without_stopping_for_target_car(coordinator):
    n=coordinator;feed(n,1000.,rear=(70.,0.));n.tick()
    assert n.committed is None and n.output.msg.valid and not n.output.msg.blocked
    assert n.output.msg.status=='FOLLOW_LOCAL' and n.output.msg.target_speed_mps>=12.
    assert n.output.msg.header==n.base.header


def test_rejected_connector_does_not_apply_target_lane_lead_speed_to_ramp(coordinator):
    n=coordinator;n.policy=immediate();n.advisor.policy=n.policy
    feed(n,1000.,speed=1.,rear=(70.,1.))
    validate=n.validator.validate
    n.validator.validate=lambda path,*args:validate(path,*args)if path.get('global_follow')else(False,'OUTSIDE_MAPPED_ROAD')
    n.tick()
    assert n.last_report['merge_allowed'] and n.committed is None
    assert n.output.msg.valid and n.output.msg.status=='FOLLOW_LOCAL'
    assert 1.<n.output.msg.target_speed_mps<=n.base.target_speed_mps


def test_safe_distant_rear_does_not_force_50kmh_ego_to_accelerate_before_merge():
    _,route,sections=scene();a=MergeAdvisor(route,sections,immediate())
    result=a.update(ego(20.,13.8),[object_at(1,-40.,speed=60/3.6)],coverage(),(1,0),1.)
    assert result['gap']['safe'] and result['gap']['rear']['safe']
    assert result['merge_allowed'] and result['gap']['speed_matched']


def test_raw_scan_support_can_associate_with_older_execution_packets_missing_support(coordinator):
    from types import SimpleNamespace
    from morai_common.occupancy import decode_occupancy
    from morai_navigation.planning_occupancy import occupancy_message
    from morai_merge.simulator_objects import parse_objects,simulator_scene,fuse_gap_objects
    from vehicle_state_interface_msgs.msg import LidarObstacles
    from test_merge_node import stamp
    from test_simulator_objects import packet
    n=coordinator
    support=np.array([[39.,-.7,0.],[41.,-.7,1.],[41.,.7,1.],[39.,.7,0.]])
    raw=dict(id=17,source_id=17,center=np.array([40.,0.,.5]),size=np.array([2.,1.4,1.]),
             yaw=0.,velocity=np.zeros(2),extra_padding=1.,support=support)
    msg=occupancy_message([raw],stamp(1000.),n.frame,1,1000.)
    assert np.allclose([[p.x,p.y,p.z]for p in msg.objects[0].observed_points],support)
    # Older producers omitted measured support. The same-scan raw fallback
    # remains supported while current producers preserve it on the wire.
    msg.objects[0].observed_points=[]
    n.objects=msg;n.raw=LidarObstacles();n.raw.header.stamp=msg.header.stamp
    n.support_buffer=SimpleNamespace(decode=lambda *args:[raw])
    decoded,_=decode_occupancy(msg,1000.,n.frame,1)
    gap=dict(id=0,polygon=decoded[0]['polygon'],height_m=.5,motion_verified=False)
    previous=parse_objects(packet([dict(id=1,x=40.)],999.9),999_900_000_000)
    _,truth=simulator_scene(parse_objects(packet([dict(id=1,x=40.)]),1000_000_000_000),1000.,(0,0,0,0),previous)
    assert len(fuse_gap_objects([gap],truth))==2
    enriched=n._observed_gap_support(decoded,[gap],1000.)
    assert np.array_equal(enriched[0]['observed_points'],support[:,:2])
    assert len(fuse_gap_objects(enriched,truth))==1
    assert 'observed_points'not in gap and np.array_equal(gap['polygon'],decoded[0]['polygon'])
    n.raw.header.stamp=stamp(999.9)
    assert n._observed_gap_support(decoded,[gap],1000.)==[gap]
    # The canonical bridge can lag behind the newest raw scan. Join the exact
    # historical scan rather than requiring unrelated callbacks to coincide.
    import copy
    matched=copy.deepcopy(n.raw);matched.header.stamp=msg.header.stamp
    n.raw_history.append(matched)
    assert np.array_equal(n._observed_gap_support(decoded,[gap],1000.)[0]['observed_points'],support[:,:2])


def test_transient_stop_does_not_lock_ramp_to_walking_speed_forever():
    p=immediate();wait=RollingWait();speed=1.
    gap=dict(safe=False,traffic=[dict(id=1,verified=True,lo_m=-70.,hi_m=-64.,speed_mps=25.,sigma_mps=.25)])
    for i in range(70):
        advice=wait.update(gap,speed,180.,10.+i*.1,p,wait_distance=150.)
        speed+=max(-.2,min(.2,advice['speed_cap_mps']-speed))
        assert advice['forecast_only'] and advice['active']
    assert speed>=.85*(.5*p.cruise_mps)
    assert not gap['safe']


def test_ramp_recovery_never_overrides_wait_lane_end_bound():
    from morai_merge.rolling_wait import lane_end_speed_limit
    p=immediate();wait=RollingWait()
    gap=dict(safe=False,traffic=[])
    advice=wait.update(gap,0.,100.,1.,p,wait_distance=p.end_buffer_m)
    assert lane_end_speed_limit(p.end_buffer_m,p)==0.
    assert advice['forecast_only']
    # The advisor still owns the final zero speed at the bounded waiting end.
    _,route,sections=scene();a=MergeAdvisor(route,sections,p)
    point=route.at(sections[0].end_s-5.1)
    result=a.update(np.r_[point[:2],route.heading(sections[0].end_s-5.1),0.],[],coverage(),(1,0),1.)
    assert not result['merge_allowed'] and result['recommended_speed_mps']==0.


def acceleration_case():
    from dataclasses import replace
    p=replace(immediate(),minimum_gap_m=3.,front_headway_s=0.,rear_headway_s=0.)
    gap=dict(safe=False,traffic=[dict(id=1,verified=True,lo_m=-21.,hi_m=-15.,speed_mps=15.,sigma_mps=0.)])
    return p,gap


def test_acceleration_profile_wins_when_it_opens_a_gap_earlier_than_current_speed():
    p,gap=acceleration_case();wait=RollingWait()
    keep=wait._slot(10.,10.,200.,gap,p,150.)
    faster=wait._slot(p.cruise_mps,10.,200.,gap,p,150.)
    assert faster==2. and keep==5.5
    advice=wait.update(gap,10.,200.,1.,p,150.)
    assert advice['action']=='ACCELERATE_ON_RAMP'
    assert advice['target_speed_mps']==p.cruise_mps
    assert advice['predicted_gap_after_s']==faster
    assert advice['forecast_ego_speed_mps']==14.
    assert advice['forecast_ego_advance_m']==24.
    assert advice['planned_acceleration_mps2']==p.gap_wait_acceleration_mps2
    assert advice['forecast_only'] and not gap['safe']


def test_keep_speed_hold_does_not_hide_an_earlier_acceleration_slot():
    p,gap=acceleration_case();wait=RollingWait()
    wait.target=wait.cap=10.;wait.last_time=1.;wait.hold_until=3.
    advice=wait.update(gap,10.,200.,1.1,p,150.)
    assert advice['action']=='ACCELERATE_ON_RAMP' and not advice['held']
    assert advice['speed_cap_mps']==pytest.approx(10.2)


def test_acceleration_forecast_cannot_use_space_after_the_bounded_ramp_end():
    p,gap=acceleration_case();wait=RollingWait()
    assert wait._slot(p.cruise_mps,10.,200.,gap,p,15.)is None
    advice=wait.update(gap,10.,200.,1.,p,15.)
    assert advice['predicted_gap_after_s']is None
    assert advice['planned_acceleration_mps2']<=0.


def test_accelerates_on_ramp_then_approves_only_after_measured_gap_is_safe():
    p,_=acceleration_case();_,route,sections=scene();advisor=MergeAdvisor(route,sections,p)
    advisor.merge_only_motion_policy=True
    initial=advisor.update(ego(40.,10.),[object_at(1,23.,speed=15.)],coverage(),(1,0),1.)
    assert not initial['gap']['safe'] and not initial['merge_allowed']
    assert initial['rolling_wait']['action']=='ACCELERATE_ON_RAMP'
    assert initial['recommended_speed_mps']>10.
    later=advisor.update(ego(64.,14.),[object_at(1,53.,speed=15.)],coverage(),(2,0),3.)
    assert later['gap']['safe'] and later['merge_allowed']
