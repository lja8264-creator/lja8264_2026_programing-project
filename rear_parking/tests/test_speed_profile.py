import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.geometry import rotation
from parking_rl.learning import load_policy,train
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.live_view import TrainingReplay

ROOT=Path('rear_parking/configs/ppo_forward_entry_v4_speed')


def configured(config):
    c=copy.deepcopy(config)
    c['simulation'].update(command_speed_cap_mps=.5,parking_speed_cap_mps=.35,
        parking_slowdown_distance_m=6.,parking_speed_transition_m=2.,bounds=[-100.,100.,-100.,100.])
    c['layout']['obstacles']=[]
    return c


def reset_at_distance(env,distance):
    bay=env.config['layout']['bays'][0]
    goal=np.array([bay['x'],bay['y']])-rotation(bay['yaw'])@[(env.c['front']-env.c['rear'])/2,0.]
    return env.reset(seed=3,options=dict(stage=1,bay_index=0,
        state=dict(x=float(goal[0]+distance),y=float(goal[1]),yaw=0.,gear=1)))


@pytest.mark.parametrize('distance,cap',[(4.,.35),(6.,.35),(7.,.425),(8.,.5),(12.,.5)])
def test_profile_caps_both_directions_by_observed_goal_distance(config,distance,cap):
    e=ParkingEnv(configured(config))
    try:
        reset_at_distance(e,distance)
        assert e.command_speed_cap()==pytest.approx(cap)
        e.step([0.,1.]);assert e.last_action[1]*e.c['max_speed']==pytest.approx(cap)
        reset_at_distance(e,distance)
        e.step([0.,-1.]);assert e.last_action[1]*e.c['max_speed']==pytest.approx(-cap)
    finally:e.close()


@pytest.mark.parametrize('distance,expected',[(3.,.35),(12.,.5)])
def test_actual_steady_movement_uses_new_speed_limits(config,distance,expected):
    e=ParkingEnv(configured(config))
    try:
        reset_at_distance(e,distance);initial=e.state.x
        for _ in range(40):
            _,_,term,trunc,_=e.step([0.,1.])
            assert not(term or trunc)
        assert e.state.speed==pytest.approx(expected,abs=.005)
        assert e.state.x-initial>expected*3.
    finally:e.close()


@pytest.mark.parametrize('key,value',[('parking_speed_cap_mps',.6),('parking_speed_cap_mps',-.1),
    ('parking_speed_transition_m',0.),('parking_slowdown_distance_m',math.nan)])
def test_invalid_profile_is_rejected(config,key,value):
    c=configured(config);c['simulation'][key]=value
    with pytest.raises(ValueError,match='speed profile'):ParkingEnv(c)


def test_explicit_speed_adaptation_preserves_actor_and_stats():
    c=load_config(ROOT/'config.yaml')
    source=Path(json.loads((ROOT/'provenance.json').read_text())['source'])
    previous=load_config(source/'config.yaml')
    with pytest.raises(ValueError,match='schema/scales'):load_policy(source,c)
    old,on=load_policy(source,previous);new,nn=load_policy(ROOT/'warm_start',c)
    try:
        raw=np.random.default_rng(33).uniform(-1.,1.,(20,65)).astype('float32')
        np.testing.assert_array_equal(old.predict(on.normalize_obs(raw),deterministic=True)[0],
                                      new.predict(nn.normalize_obs(raw),deterministic=True)[0])
        np.testing.assert_array_equal(on.obs_rms.mean,nn.obs_rms.mean)
        np.testing.assert_array_equal(on.obs_rms.var,nn.obs_rms.var)
        assert new.num_timesteps==old.num_timesteps and not nn.training
    finally:on.close();nn.close()


def test_new_speed_training_replays_exactly_and_keeps_forward_entry(tmp_path):
    c=load_config(ROOT/'config.yaml')
    c['training'].update(n_steps=16,batch_size=8,n_epochs=1,checkpoint_every=1000,eval_every=1000,stop_file=str(tmp_path/'STOP'))
    c['simulation']['horizon']=1.
    report=train(c,tmp_path/'run',16,ROOT/'validation.json',ROOT/'warm_start',env_factory=DirectParkingEnv)
    assert report['environment_steps']==16
    replay=TrainingReplay(tmp_path/'run')
    try:
        replay.poll();assert replay.follow() and replay.max_verified_error<1e-8
        assert replay.current['state']['gear']==1
        assert replay.env.state.speed>.25
        assert replay.env.command_speed_cap()==.5
        assert replay.follow(logged_state=True)
        assert replay.env.command_speed_cap()==.5
    finally:replay.close()
