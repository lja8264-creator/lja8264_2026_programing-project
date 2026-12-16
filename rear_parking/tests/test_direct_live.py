import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from parking_rl.direct_live import DirectTrialController,sha
from parking_rl.geometry import rotation

ROOT=Path('rear_parking/reports/ppo_live_v1')

@pytest.fixture
def controller():
    c=DirectTrialController(ROOT/'report.json',ROOT/'trajectory.json')
    try:yield c
    finally:c.close()


def observed(c,gear=4):
    s=c.initial;p=np.array([s['x'],s['y']])@rotation(c.world_yaw).T+c.origin;yaw=s['yaw']+c.world_yaw
    state=dict(header=dict(stamp=dict(sec=100,nanosec=0),frame_id='mgeo_local'),status=1,map_id=1,status_packet_length=245,
        pose=dict(position=dict(x=p[0],y=p[1]),orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))),twist=dict(linear=dict(x=0.)))
    tel=dict(stamp_sec=100.,map_id=1,frame_id='mgeo_local',packet_length=245,gear=gear,front_steer_angle_deg_raw=0.,length_m=4.47,width_m=1.82,wheelbase_m=2.7)
    return state,tel


def test_ppo_commands_from_first_decision_with_no_setup(controller,monkeypatch):
    c=controller;s,t=observed(c);c.observe(s,t,[],100.02,[.02,.02]);c.check_start()
    assert c.reference is None and c.gate is None
    monkeypatch.setattr(c.rear,'predict',lambda obs:np.array([.4,-.6]))
    result=c.decision(1.)
    assert result['reason']=='ppo_parking'
    assert result['steer']==pytest.approx(.4*c.c['max_steer']) and result['speed']==-.25
    assert c.setup_decisions==0 and c.ppo_decisions==1
    c.decision(1.2);assert c.ppo_decisions==1
    with pytest.raises(ValueError,match='DEADLINE'):c.decision(2.)


def test_predicted_path_does_not_control_observed_actor(controller):
    c=controller;assert not hasattr(c,'path')
    # Even a deliberately unrelated diagnostic path cannot enter the controller.
    c.path=np.full((3,3),100.)
    s,t=observed(c);info=c.observe(s,t,[],100.02,[.02,.02])
    assert info['path_error_m'] is None and info['path_yaw_error_rad'] is None
    s['pose']['position']['x']+=100.
    with pytest.raises(ValueError,match='OUTSIDE'):c.observe(s,t,[],100.02,[.02,.02])


def test_map_braking_guard_vetoes_instead_of_producing_alternative_action(controller,monkeypatch):
    c=controller;before=c.action.copy()
    monkeypatch.setattr(c.env,'drivable',SimpleNamespace(covers_many=lambda bodies,margin:np.zeros(len(bodies),bool),forbidden_hits=lambda body,padding:[]))
    with pytest.raises(ValueError,match='BRAKING_SWEEP_OUTSIDE'):c.map_braking_clear(-.25,.2,.1)
    np.testing.assert_array_equal(c.action,before)


def test_p_gear_actor_selects_reverse_but_guard_brakes_until_ack(controller,monkeypatch):
    from parking_rl.trial_core import GearGuard
    c=controller;s,t=observed(c,gear=1);c.observe(s,t,[],100.02,[.02,.02]);seen=[]
    def actor(obs):seen.append(obs.copy());return np.array([0.,-.5])
    monkeypatch.setattr(c.rear,'predict',actor)
    result=c.decision(1.)
    assert seen[0][8]==0. and result['reason']=='ppo_select_gear'
    assert result['speed']==-.25 and c.ppo_decisions==1
    g=GearGuard(post_ack_dwell_s=1.)
    assert g.apply(0.,1,result['speed'],result['steer'],1.)['stop']
    request=g.apply(0.,1,result['speed'],result['steer'],1.6)
    assert request['gear']==2 and request['stop']
    assert g.apply(0.,2,result['speed'],result['steer'],1.7)['stop']
    assert g.apply(0.,2,result['speed'],result['steer'],2.5)['stop']
    assert not g.apply(0.,2,result['speed'],result['steer'],2.71)['stop']


def test_gear_and_steering_preparation_do_not_replace_unexecuted_motion(controller,monkeypatch):
    c=controller;s,t=observed(c,gear=1);c.observe(s,t,[],100.02,[.02,.02])
    calls=[]
    def actor(obs):
        calls.append(obs.copy())
        return np.array([0. if len(calls)==1 else 1.,-.6])
    monkeypatch.setattr(c.rear,'predict',actor)
    command=c.decision(1.)
    for now,reason in [(1.,'BRAKE_BEFORE_SHIFT'),(1.4,'WAIT_GEAR_ACK'),
            (1.8,'GEAR_SETTLING'),(2.2,'GEAR_SETTLING'),(2.6,'WAIT_LAUNCH_STEERING')]:
        assert c.defer_prepared_motion(now,command,dict(reason=reason,stop=True))
        command=c.decision(now+.04)
        assert command['steer']==0.
    assert len(calls)==1
    assert not c.defer_prepared_motion(2.7,command,dict(reason='READY',stop=False))
    c.decision(3.1)
    assert len(calls)==2


def test_policy_selected_stop_keeps_its_normal_decision_interval(controller,monkeypatch):
    c=controller;s,t=observed(c);c.observe(s,t,[],100.02,[.02,.02])
    calls=[]
    def actor(obs):calls.append(obs.copy());return np.array([0.,0.])
    monkeypatch.setattr(c.rear,'predict',actor)
    command=c.decision(1.)
    assert not c.defer_prepared_motion(1.1,command,dict(reason='GEAR_SETTLING',stop=True))
    c.decision(1.5)
    assert len(calls)==2


def test_changed_trajectory_cannot_be_used_as_trial(tmp_path):
    report=json.loads((ROOT/'report.json').read_text());trace=json.loads((ROOT/'trajectory.json').read_text())
    trace['steps'][0]['controller']='setup'
    path=tmp_path/'trajectory.json';path.write_text(json.dumps(trace))
    report['trajectory_sha256']=sha(path);r=tmp_path/'report.json';r.write_text(json.dumps(report))
    with pytest.raises(ValueError,match='Non-PPO'):DirectTrialController(r,path)


def test_online_preparation_checks_actor_without_simulated_drive(tmp_path,monkeypatch):
    from parking_rl.direct_live import prepare
    from parking_rl.env import ParkingEnv
    config='rear_parking/configs/ppo_map_catalog_v4/config.yaml'
    bundle='rear_parking/configs/ppo_map_catalog_v4/warm_start'
    # Reuse a recorded real commissioning input, never generate sensor feedback.
    snapshot=Path('rear_parking/reports/rviz_parking_A18CBH/selector/click_1182640181971/snapshot.json')
    if not snapshot.exists():pytest.skip('Recorded MORAI snapshot unavailable')
    def forbidden_step(*args,**kwargs):raise AssertionError('Online preparation must not simulate a drive')
    monkeypatch.setattr(ParkingEnv,'step',forbidden_step)
    output=tmp_path/'online'
    report,actor=prepare(config,bundle,snapshot,'bay_26',output,online=True,keep_actor=True)
    trace=json.loads((output/'trajectory.json').read_text())
    assert report['preparation_mode']=='online_inference'
    assert report['expected_task_failure'] is None
    assert report['result']==dict(reason='not_simulated',elapsed=0.,task_success_verified=False)
    assert len(trace['steps'])==1 and trace['steps'][0]['inference_only']
    assert 'reward' not in trace['steps'][0]
    def forbidden_reload(*args,**kwargs):raise AssertionError('Frozen actor loaded twice')
    monkeypatch.setattr('parking_rl.direct_live.FrozenRear',forbidden_reload)
    controller=DirectTrialController(output/'report.json',output/'trajectory.json',actor=actor)
    assert controller.rear is actor
    try:assert controller.reference is None and not hasattr(controller,'path')
    finally:controller.close()


def test_disabled_live_map_regions_do_not_brake_but_bounds_and_freshness_do(controller,monkeypatch):
    c=controller;c.map_region_veto=False
    c.env.config.setdefault('direct_ppo',{})['live_map_region_veto']=False
    def must_not_check(*args,**kwargs):raise AssertionError('Disabled polygon veto called')
    monkeypatch.setattr(c.env.drivable,'covers',must_not_check)
    monkeypatch.setattr(c.env.drivable,'covers_many',must_not_check)
    monkeypatch.setattr(c.env.drivable,'forbidden_hits',must_not_check)
    s,t=observed(c);c.observe(s,t,[],100.02,[.02,.02])
    assert c.map_braking_clear(-.25,0.,.1)['map_region_veto_enabled'] is False
    with pytest.raises(ValueError,match='STALE'):c.observe(s,t,[],101.,[.02,.02])
    s['pose']['position']['x']+=1000.
    with pytest.raises(ValueError,match='OUTSIDE'):c.observe(s,t,[],100.02,[.02,.02])
    with pytest.raises(ValueError,match='OUTSIDE_MAP'):c.map_braking_clear(.25,0.,.1)


def test_live_map_switch_does_not_change_training_boundary_checks():
    from parking_rl.direct_live import LiveParkingEnv,map_region_veto
    from parking_rl.env import ParkingEnv,load_config
    config=load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml')
    assert map_region_veto(config) is False
    assert LiveParkingEnv._outside is not ParkingEnv._outside
    config['direct_ppo']['live_map_region_veto']='false'
    with pytest.raises(ValueError,match='boolean'):map_region_veto(config)
