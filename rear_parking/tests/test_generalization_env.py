import copy
import math
import numpy as np
import pytest
from parking_rl.env import ParkingEnv
from parking_rl.generalization_env import GeneralizationParkingEnv,GuardedActuator
from parking_rl.model import State


def configured(config):
    c=copy.deepcopy(config);base=ParkingEnv(c)
    try:
        base.reset(seed=10,options=dict(stage=1))
        anchor=dict(stage=1,bay_index=0,state=base.state.to_dict(),start_kind='anchor')
    finally:base.close()
    c['direct_ppo']=dict(training_starts=[anchor],balanced_scenarios=True)
    c['generalization_training']=dict(focus_target=c['layout']['bays'][0]['id'],
        position_jitter_m=.2,yaw_jitter_deg=3.,park_start_probability=0.)
    return c,anchor


def test_continuous_starts_are_reproducible_and_not_a_finite_bank(config):
    c,anchor=configured(config);a=GeneralizationParkingEnv(c);b=GeneralizationParkingEnv(c)
    try:
        left=[];right=[]
        for i in range(10):
            a.reset(seed=87 if i==0 else None);b.reset(seed=87 if i==0 else None)
            left.append(a.initial_state.copy());right.append(b.initial_state.copy())
            assert abs(a.state.x-anchor['state']['x'])<=.2
            assert abs(a.state.y-anchor['state']['y'])<=.2
            assert not a._outside() and not a._collision()
        assert left==right
        assert len({(s['x'],s['y'],s['yaw']) for s in left})==10
        assert all((s['x'],s['y'])!=(anchor['state']['x'],anchor['state']['y']) for s in left)
    finally:a.close();b.close()


def test_explicit_validation_pose_is_never_jittered(config):
    c,anchor=configured(config);env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=1,options=anchor);assert env.initial_state==anchor['state']
        env.reset(seed=2,options=anchor);assert env.initial_state==anchor['state']
    finally:env.close()


def test_guarded_step_shifts_only_at_standstill_and_logs_one_policy_step(config):
    c,anchor=configured(config);env=GeneralizationParkingEnv(c)
    try:
        anchor=dict(anchor,initial_wire_gear=1);env.reset(seed=1,options=anchor)
        assert env.state.gear==0
        obs,reward,terminated,truncated,info=env.step(np.array([0.,.2],np.float32))
        assert np.isfinite(obs).all() and math.isfinite(reward)
        assert env.actuator.wire==4 and env.state.gear==1
        assert info['episode_step']==1 and info['guarded_step_seconds']>1.
        assert env.sim['dt']==c['simulation']['dt']
    finally:env.close()


def test_zero_policy_command_is_not_overridden_by_a_motion_command(config):
    c,anchor=configured(config);env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=2,options=anchor);before=env.state.pose().copy()
        for _ in range(3):env.step(np.zeros(2,np.float32))
        np.testing.assert_allclose(env.state.pose(),before,atol=1e-8)
        assert env.state.speed==0.
    finally:env.close()


def test_legacy_environment_actuator_is_unchanged(config):
    env=ParkingEnv(config)
    try:
        env.reset(seed=3)
        assert not isinstance(env.actuator,GuardedActuator)
    finally:env.close()


def test_per_target_retention_rejects_hidden_regression_in_same_average():
    from parking_rl.auto_train import retention_not_worse
    old=dict(aggregate=dict(success_rate=.5),targets=dict(a=dict(success_rate=1.),b=dict(success_rate=0.)))
    new=dict(aggregate=dict(success_rate=.5),targets=dict(a=dict(success_rate=0.),b=dict(success_rate=1.)))
    assert retention_not_worse(new,old,0.)
    assert not retention_not_worse(new,old,0.,per_target=True)


def test_three_workers_focus_on_parallel_group_and_one_retains_other_group(config):
    from parking_rl.direct_ppo import DirectParkingEnv
    c=copy.deepcopy(config);base=ParkingEnv(c);starts=[]
    try:
        for index in (0,1):
            base.reset(seed=10+index,options=dict(stage=1,bay_index=index))
            starts.append(dict(stage=1,bay_index=index,state=base.state.to_dict(),start_kind='anchor'))
    finally:base.close()
    ids=[c['layout']['bays'][i]['id'] for i in (0,1)]
    c['direct_ppo']=dict(training_starts=starts,focus_worker_fraction=.75,scenario_worker_pools=[
        dict(name='parallel_focus',target_ids=[ids[0]]),dict(name='ordinary_parking',target_ids=[ids[1]])])
    selected=[]
    for worker in range(4):
        env=DirectParkingEnv(c)
        try:
            env.set_worker_index(worker,4);env.reset(seed=3);selected.append(env.bay['id'])
        finally:env.close()
    assert selected==[ids[0],ids[0],ids[0],ids[1]]
