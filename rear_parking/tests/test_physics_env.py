import copy
import math
import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env
from parking_rl.model import State,Actuator,integrate,footprint
from parking_rl.geometry import intersects,rectangle,contained
from parking_rl.env import ParkingEnv
from parking_rl.providers import encode


@pytest.mark.parametrize('speed,steer,sign',[(1,.3,1),(-1,.3,-1),(1,-.3,-1),(-1,-.3,1)])
def test_bicycle_signed_turn_and_radius(config,speed,steer,sign):
    s=State();dt=.01
    for _ in range(100):integrate(s,speed,steer,dt,config['vehicle']['wheelbase'])
    radius=config['vehicle']['wheelbase']/math.tan(steer)
    assert np.sign(s.yaw)==sign
    assert s.x==pytest.approx(radius*math.sin(speed/radius),abs=1e-10)
    assert s.y==pytest.approx(radius*(1-math.cos(speed/radius)),abs=1e-10)


def test_actuator_limits_and_stop_before_shift(config):
    c=config['vehicle'];a=Actuator(c);s=State(speed=1.)
    previous=s.speed;previous_steer=s.steer
    for _ in range(300):
        old_gear=s.gear
        a.update(s,1.,-1.,.02)
        assert abs(s.speed-previous)<=c['deceleration']*.02+1e-9
        assert abs(s.steer-previous_steer)<=c['steer_rate']*.02+1e-9
        if old_gear!=s.gear:assert abs(s.speed)<=c['gear_stop_speed']
        previous=s.speed;previous_steer=s.steer
    assert s.speed<-.9 and s.gear==-1 and a.switches==1


def test_full_body_collision_and_containment(config):
    poly=footprint(State(yaw=.6),config['vehicle'])
    corner=poly[0];tiny=rectangle(*corner,0,.02,.02,.04)
    assert intersects(poly,tiny)
    bay=config['layout']['bays'][0]
    assert not contained(footprint(State(x=1.),config['vehicle']),bay)
    assert contained(footprint(State(x=-1.345),config['vehicle']),bay)


def test_thin_obstacle_swept_collision(config):
    c=copy.deepcopy(config);c['simulation'].update(dt=1.,sub_dt=1.,sweep_resolution=.03)
    # 1 cm wall lies strictly between start/end front bumper positions.
    c['layout']['obstacles']=[dict(kind='wall',x=4.05,y=0.,yaw=0.,depth=.01,width=3.,stage=1)]
    env=ParkingEnv(c);env.reset(seed=1,options={'state':dict(x=0.,speed=1.4)})
    _,_,term,trunc,info=env.step([0,1])
    assert term and not trunc and info['reason']=='collision'
    assert env.state.x<.48


def test_success_requires_reverse_full_body_alignment_stop_hold(config):
    env=ParkingEnv(config);env.reset(seed=2,options={'state':dict(x=-1.345,gear=-1)})
    for _ in range(6):obs,reward,term,trunc,info=env.step([0,0])
    assert term and not trunc and info['reason']=='success' and reward>90
    assert sum(info['reward_terms'].values())==pytest.approx(reward)
    with pytest.raises(RuntimeError):env.step([0,0])
    env.reset(seed=2,options={'state':dict(x=1.,gear=-1)})
    assert not env.success_geometry()
    env.reset(seed=2,options={'state':dict(x=-1.345,gear=1)})
    assert not env.success_geometry()
    env.state.gear=-1;env.state.speed=.2
    assert not env.success_geometry()
    env.state.speed=0.;env.state.yaw=.3
    assert not env.success_geometry()


def test_timeout_reset_seed_and_action_validation(config):
    config['simulation']['horizon']=.2
    env=ParkingEnv(config);obs,info=env.reset(seed=7)
    obs2,info2=env.reset(seed=7);assert np.array_equal(obs,obs2) and info==info2
    for _ in range(2):_,reward,t,tr,info=env.step([0,0]);assert reward<0
    assert not t and tr and info['reason']=='timeout'
    env.reset(seed=7)
    with pytest.raises(ValueError):env.step([float('nan'),0])
    with pytest.raises(ValueError):env.step([1])


def test_outside_and_invalid_reset(config):
    env=ParkingEnv(config)
    with pytest.raises(ValueError):env.reset(options={'state':dict(x=12.)})
    env.reset(seed=1,options={'state':dict(x=8.,speed=1.4)})
    for _ in range(10):
        _,_,t,tr,info=env.step([0,1])
        if t or tr:break
    assert t and not tr and info['reason']=='out_of_bounds'


@pytest.mark.parametrize('stage',range(1,6))
def test_valid_random_resets(config,stage):
    env=ParkingEnv(config)
    for seed in range(30):
        obs,_=env.reset(seed=seed,options={'stage':stage})
        assert not env._collision() and not env._outside() and env.observation_space.contains(obs)


def test_env_checker(config):
    check_env(ParkingEnv(config),skip_render_check=True)


def test_observation_does_not_leak_reward_truth(config):
    config['perception']['source']='noisy';config['perception']['dropout']=0
    env=ParkingEnv(config);env.reset(seed=5)
    for _ in range(3):env.step([0,0])
    obs=encode(env.estimate,env.c,env.sim['bounds'])
    env.goal+=100
    assert np.array_equal(obs,encode(env.estimate,env.c,env.sim['bounds']))


def test_dropout_memory_not_visibility(config):
    config['perception'].update(source='noisy',delay_s=0.,dropout=0.,memory_ttl=.5)
    env=ParkingEnv(config);env.reset(seed=1);assert env.estimate.valid
    env.provider.c['dropout']=1.
    env.step([0,0]);assert not env.estimate.visible and env.estimate.valid
    for _ in range(6):env.step([0,0])
    assert not env.estimate.valid
    _,_,_,_,info=env.step([0,1]);assert info['safety_stop']
    assert abs(env.state.speed)<1e-3


def test_stationary_and_oscillation_no_free_reward(config):
    config['simulation']['horizon']=3.
    env=ParkingEnv(config);env.reset(seed=4)
    total=0.
    for _ in range(30):total+=env.step([0,0])[1]
    assert total<0
    env.reset(seed=4);start=env.errors();progress=0.
    for action in ([[1,1]]*8+[[-1,-1]]*8)*5:
        _,_,t,tr,info=env.step(action)
        progress+=info['reward_terms']['position']+info['reward_terms']['angle']
        if t or tr:break
    end=env.errors()
    expected=2*(start[0]-end[0])+.7*(start[1]-end[1])
    assert progress==pytest.approx(expected)


def test_full_rotation_cannot_accumulate_position_angle_reward(config):
    config['simulation'].update(horizon=100.,bounds=[-30,30,-30,30])
    env=ParkingEnv(config);env.reset(seed=8,options={'state':dict(x=10.,speed=1.4,steer=config['vehicle']['max_steer'])})
    initial=env.errors();progress=0.;angle_traveled=0.;previous=env.state.yaw
    from parking_rl.geometry import wrap
    for _ in range(600):
        _,_,t,tr,info=env.step([1,1]);angle_traveled+=abs(wrap(env.state.yaw-previous));previous=env.state.yaw
        progress+=info['reward_terms']['position']+info['reward_terms']['angle']
        if angle_traveled>=2*math.pi or t or tr:break
    final=env.errors()
    assert angle_traveled>=2*math.pi
    assert progress==pytest.approx(2*(initial[0]-final[0])+.7*(initial[1]-final[1]))
    assert abs(progress)<.25
