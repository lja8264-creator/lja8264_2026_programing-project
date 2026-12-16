import copy
import math
import pytest
from parking_rl.model import State
from parking_rl.env import load_config
from parking_rl.execution_model import ExecutionActuator


def vehicle():
    return load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml')['vehicle']


def actuator(mode='continuous_low_speed'):
    return ExecutionActuator(vehicle(),dict(gear_ack_delay_s=.08842676499989466,
        control_period_s=.04,steering_mode=mode))


def test_explicit_reverse_ack_precedes_post_ack_braking_dwell_and_motion():
    a=actuator();s=State(gear=1)
    for _ in range(70):a.update(s,0.,-.2,.01)
    assert s.gear==-1 and a.switches==1 and abs(s.speed)<1e-4
    for _ in range(80):a.update(s,0.,-.2,.01)
    assert abs(s.speed)<1e-4  # real supervisor's 1s post-ACK hold
    for _ in range(100):a.update(s,0.,-.2,.01)
    assert s.speed<-.03 and a.switches==1


def test_continuous_mode_changes_steering_without_forcing_speed_or_direction():
    a=actuator();s=State(steer=-.5,gear=-1)
    a.update(s,.5,-.07,.01)
    assert -.5<s.steer<.5
    assert a.command['speed']==-.07 and not a.command['stop']
    b=actuator('settle_before_motion');other=State(steer=-.5,gear=-1)
    b.update(other,.5,-.07,.01)
    assert b.command['stop'] and b.command['speed']==0.


def test_bad_ack_model_rejected_without_mutating_vehicle_config():
    original=vehicle();before=copy.deepcopy(original)
    with pytest.raises(ValueError,match='ACK'):
        ExecutionActuator(original,dict(gear_ack_delay_s=-.1))
    assert original==before


def test_training_reset_uses_declared_bank_and_guarded_actuator():
    from parking_rl.execution_model import ExecutionParkingEnv
    c=load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml')
    selected=copy.deepcopy(c['direct_ppo']['training_starts'][0])
    c['direct_ppo']['training_starts']=[selected]
    c['execution_model']=dict(gear_ack_delay_s=.09,steering_mode='continuous_low_speed')
    env=ExecutionParkingEnv(c)
    try:
        env.reset(seed=5)
        assert env.initial_state==selected['state']
        assert isinstance(env.actuator,ExecutionActuator)
        assert env.actuator.launch.steering_mode=='continuous_low_speed'
    finally:env.close()


def test_identified_kinematics_do_not_change_physical_geometry_or_observation_scales():
    from parking_rl.execution_model import ExecutionParkingEnv
    c=load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml')
    before=copy.deepcopy(c['vehicle'])
    c['execution_model']=dict(gear_ack_delay_s=.09,effective_wheelbase_m=2.8555944233572506,
        effective_wheelbase_range_m=[2.77,2.91])
    env=ExecutionParkingEnv(c)
    try:
        env.reset(seed=99,options=c['direct_ppo']['training_starts'][0])
        assert 2.77<=env.kinematic_wheelbase()<=2.91
        assert env.c==before and env.c['wheelbase']==2.7
        first=env.kinematic_wheelbase()
        env.reset(seed=99,options=c['direct_ppo']['training_starts'][0])
        assert env.kinematic_wheelbase()==first
    finally:env.close()
