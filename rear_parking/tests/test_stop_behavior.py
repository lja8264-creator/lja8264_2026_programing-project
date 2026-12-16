import math
import numpy as np
import pytest
from parking_rl.stop_behavior import StopBehavior

RULE=dict(grace_s=1.5,progress_m=.1,progress_yaw_rad=math.radians(2),rate=-.25,max_cost=6.)


def test_brief_command_without_pose_progress_does_not_erase_repeated_stops():
    m=StopBehavior(RULE,[0.,0.,0.])
    assert m.update([0.,0.,0.],1.,stationary=True,stop_requested=True)==0.
    assert m.update([.005,0.,0.],.5,stationary=False,stop_requested=False)==0.
    assert m.update([.005,0.,0.],1.,stationary=True,stop_requested=True)==pytest.approx(-.125)


@pytest.mark.parametrize('pose',[[.11,0.,0.],[0.,0.,math.radians(3)]])
def test_real_position_or_heading_progress_resets_the_grace(pose):
    m=StopBehavior(RULE,[0.,0.,0.]);m.update([0.,0.,0.],1.5,stationary=True,stop_requested=True)
    assert m.update(pose,.5,stationary=False,stop_requested=False)==0.
    assert m.wait==0.
    assert m.update(pose,1.,stationary=True,stop_requested=True)==0.


def test_gear_steering_and_pilot_time_is_excluded():
    m=StopBehavior(RULE,[0.,0.,0.])
    assert m.update([0.,0.,0.],5.,stationary=True,stop_requested=True,protected_seconds=5.)==0.
    assert m.wait==0.


def test_success_hold_is_exempt_and_episode_cost_is_bounded():
    m=StopBehavior(RULE,[0.,0.,0.])
    assert m.update([0.,0.,0.],100.,stationary=True,stop_requested=True,success=True)==0.
    assert m.update([0.,0.,0.],100.,stationary=True,stop_requested=True)==-6.
    assert m.update([0.,0.,0.],100.,stationary=True,stop_requested=True)==0.


def test_invalid_observation_does_not_accumulate_wait():
    m=StopBehavior(RULE,[0.,0.,0.])
    assert m.update([0.,0.,0.],10.,stationary=True,stop_requested=True,eligible=False)==0.
    assert m.wait==0.


def test_new_reward_never_forces_the_stationary_vehicle_to_move(config):
    from test_generalization_env import configured
    from parking_rl.generalization_env import GeneralizationParkingEnv
    c,anchor=configured(config);c['unproductive_stop_training']=RULE.copy();c['simulation']['horizon']=20.
    env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=2,options=anchor);initial=env.state.pose().copy();cost=0.
        for _ in range(math.ceil(5./c['simulation']['dt'])):
            _,_,_,_,info=env.step(np.zeros(2,np.float32));cost+=info['reward_terms']['unproductive_stop']
        assert cost<0.
        np.testing.assert_array_equal(env.state.pose(),initial)
        assert env.state.speed==0.
    finally:env.close()


def test_actual_virtual_gear_dwell_is_not_charged_as_policy_wait(config):
    from test_generalization_env import configured
    from parking_rl.generalization_env import GeneralizationParkingEnv
    c,anchor=configured(config);c['unproductive_stop_training']=RULE.copy();c['simulation']['horizon']=20.
    ready=GeneralizationParkingEnv(c);shifting=GeneralizationParkingEnv(c)
    try:
        ready.reset(seed=2,options=anchor)
        shifting.reset(seed=2,options=dict(anchor,initial_wire_gear=1))
        cost_ready=cost_shifting=0.
        for _ in range(math.ceil(2.4/c['simulation']['dt'])):
            a=ready.step(np.zeros(2,np.float32));b=shifting.step(np.zeros(2,np.float32))
            cost_ready+=a[4]['reward_terms']['unproductive_stop']
            cost_shifting+=b[4]['reward_terms']['unproductive_stop']
        assert cost_ready<0. and cost_shifting==0.
        assert shifting.actuator.protected_seconds>1.
    finally:ready.close();shifting.close()


def test_prolonged_policy_stall_ends_only_the_simulated_training_attempt(config):
    from test_generalization_env import configured
    from parking_rl.generalization_env import GeneralizationParkingEnv
    c,anchor=configured(config);c['simulation']['horizon']=20.
    c['unproductive_stop_training']=dict(RULE,stall_timeout_s=2.,stall_failure_penalty=-8.)
    env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=2,options=anchor);pose=env.state.pose().copy()
        for _ in range(100):
            _,_,term,trunc,info=env.step(np.zeros(2,np.float32))
            if term or trunc:break
        assert term and not trunc and info['reason']=='policy_stall' and not info['is_success']
        assert info['reward_terms']['policy_stall']==-8.
        np.testing.assert_array_equal(env.state.pose(),pose)
        assert env.state.speed==0.
    finally:env.close()


def test_stall_termination_does_not_apply_to_other_target_ids(config):
    from test_generalization_env import configured
    from parking_rl.generalization_env import GeneralizationParkingEnv
    c,anchor=configured(config);c['simulation']['horizon']=20.
    c['unproductive_stop_training']=dict(RULE,stall_timeout_s=2.,stall_failure_penalty=-8.,stall_target_ids=['another_bay'])
    env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=2,options=anchor)
        for _ in range(math.ceil(3./c['simulation']['dt'])):
            _,_,term,trunc,info=env.step(np.zeros(2,np.float32))
            assert not term and not trunc
            assert info['reward_terms']['policy_stall']==0.
    finally:env.close()
