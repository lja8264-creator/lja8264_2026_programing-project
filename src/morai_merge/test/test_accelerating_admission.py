import time,json
from dataclasses import replace
import pytest
from morai_merge.simulator_objects import ObjectReceiver
from morai_merge.merge_motion import MergeMotionValidator
from test_merge_core import scene
from test_coordinator import feed
from test_simulator_objects import supplement
from test_merge_node import Capture
from morai_merge.geometry import joined
from morai_merge.map_sections import MergeMap
import test_coordinator


@pytest.fixture
def long_merging(tmp_path,monkeypatch):
    def long_scene():
        m,_,_=scene();rows=list(m.rows.values())
        rows[2]=dict(rows[2],points=[[180.,0.,0.],[1000.,0.,0.]])
        m=MergeMap(rows);route=joined([rows[0],rows[2]])
        return m,route,m.sections(route,['ramp','out'])
    monkeypatch.setattr(test_coordinator,'scene',long_scene)
    generator=test_coordinator.coordinator.__wrapped__(tmp_path);n=next(generator)
    n.simulator_enabled=True;n.simulator_feed=ObjectReceiver(port=0,peer_port=0)
    n.simulator_transform=(0.,0.,0.,0.);n.simulator_transform_at=time.monotonic()
    n.simulator_route_ns=1000_000_000_000;n.simulator_pub=Capture();n.lidar_coverage_pub=Capture()
    n._update_simulator_transform=lambda:None
    n.dynamic_merge=True;n.validator=MergeMotionValidator(n.validator)
    n.max_speed=110./3.6;n.cfg.cruise_mps=n.max_speed;n.cfg.step=.5;n.road_highway=True;n.local_horizon=450.
    n.policy=replace(n.policy,minimum_acceleration_distance_m=0.,confirm_s=0.,confirm_scans=1,
        minimum_gap_m=3.,front_headway_s=0.,rear_headway_s=0.,cruise_mps=n.max_speed,
        maximum_mainline_speed_mps=36.)
    n.advisor.policy=n.policy;n.advisor.merge_only_motion_policy=True
    n.map.downstream_preview=900.;n.on_route(n.route)
    yield n
    try:next(generator)
    except StopIteration:pass


def test_accelerating_world_curve_can_enter_when_constant_speed_gap_rejects(long_merging):
    n=long_merging;supplement(n,1000.1,[dict(id=3,x=19.5,vx=19.)]);n.tick()
    assert not n.last_report['gap']['safe'],n.last_report
    status=json.loads(n.control_status.msg.data)
    assert status['acceleration_admission']['accepted'],status
    assert n.committed is not None and n.output.msg.status=='MERGE_LOCAL',status
    assert n.output.msg.target_speed_mps>=15.


def test_close_fast_rear_does_not_get_approved_by_acceleration_option(long_merging):
    n=long_merging;supplement(n,1000.1,[dict(id=3,x=30.,vx=27.)]);n.tick()
    assert not n.last_report['gap']['safe']
    assert n.committed is None
    assert not json.loads(n.control_status.msg.data)['acceleration_admission']['accepted']


def test_unknown_motion_cannot_gain_acceleration_permission(long_merging):
    n=long_merging;supplement(n,1000.1,[dict(id=3,x=20.,vx=19.)])
    n.simulator_feed.frames.clear();n.simulator_feed.advancing=0;n.tick()
    assert n.committed is None
    assert not(n.admission_audit or {}).get('accepted')


def test_acceleration_entry_respects_distinct_confirmation_scans(long_merging):
    n=long_merging;n.policy=replace(n.policy,confirm_scans=2,confirm_s=.1);n.advisor.policy=n.policy
    supplement(n,1000.1,[dict(id=3,x=19.5,vx=19.)]);n.tick()
    assert n.committed is None
    n.tick();assert n.committed is None
    supplement(n,1000.3,[dict(id=3,x=19.5,vx=19.)]);n.tick()
    assert n.committed is not None,json.loads(n.control_status.msg.data)


def test_checked_committed_curve_is_not_canceled_by_constant_speed_gap_flag(long_merging):
    n=long_merging;supplement(n,1000.1,[dict(id=3,x=19.5,vx=19.)]);n.tick()
    committed=n.committed;assert committed is not None
    supplement(n,1000.2,[dict(id=3,x=21.4,vx=19.)])
    feed(n,1000.2,xy=(41.5,3.5),speed=15.2,coverage=False);n.tick()
    status=json.loads(n.control_status.msg.data)
    assert not n.last_report['gap']['safe']
    assert n.committed is committed and status['phase']=='MERGING',status
    assert n.output.msg.valid and n.output.msg.status=='MERGE_LOCAL'


def test_committed_merge_does_not_return_to_ramp_when_coarse_gap_toggles(long_merging,monkeypatch):
    n=long_merging;supplement(n,1000.1,[]);n.tick()
    committed=n.committed;assert committed is not None
    original_tick=n.advisor.update
    unsafe=[False]
    def update(*args,**kwargs):
        report=original_tick(*args,**kwargs)
        if unsafe[0] and report.get('gap'):
            report['gap']=dict(report['gap'],safe=False,reason='GAP_UNSAFE')
        return report
    monkeypatch.setattr(n.advisor,'update',update)
    def no_ramp_fallback(*args,**kwargs):
        pytest.fail('Committed merge called the original-lane fallback')
    monkeypatch.setattr(n,'_normal',no_ramp_fallback)
    for i in range(1,7):
        unsafe[0]=bool(i%2)
        supplement(n,1000.1+i*.1,[])
        feed(n,1000.1+i*.1,xy=(40.+i*.3,3.5),coverage=False)
        n.tick();status=json.loads(n.control_status.msg.data)
        assert n.committed is committed and not committed['departed']
        assert status['phase']=='MERGING' and n.output.msg.valid,status
        assert n.output.msg.status=='MERGE_LOCAL'


def test_committed_merge_collision_blocks_without_discarding_target(long_merging,monkeypatch):
    n=long_merging;supplement(n,1000.1,[]);n.tick()
    committed=n.committed;assert committed is not None
    supplement(n,1000.2,[])
    def collision(*args,**kwargs):raise ValueError('MERGE_PREDICTED_BODY_COLLISION')
    monkeypatch.setattr(n,'_committed_prefix',collision)
    n.tick();status=json.loads(n.control_status.msg.data)
    assert n.committed is committed and n.merge_in_progress
    assert status['phase']=='MERGING' and n.output.msg.blocked
    assert 'MERGE_PREDICTED_BODY_COLLISION'in n.output.msg.status


def test_close_slow_front_still_prevents_accelerating_lane_entry(long_merging):
    n=long_merging;supplement(n,1000.1,[dict(id=3,x=48.,vx=2.)]);n.tick()
    assert n.committed is None
    assert not(n.admission_audit or {}).get('accepted')
