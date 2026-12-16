import copy
import math
import pytest
from parking_rl.idle_reward import idle_cost
from parking_rl.env import ParkingEnv
from test_speed_profile import reset_at_distance


def cost(previous,elapsed,**kwargs):
    values=dict(stopped=True,zero_command=True,eligible=True,rate=-.1,grace=3.)
    values.update(kwargs)
    return idle_cost(previous,elapsed,**values)


def test_only_time_beyond_grace_is_charged_and_independent_of_step_size():
    assert cost(0.,3.)==(3.,0.)
    assert cost(2.9,.2)==pytest.approx((3.1,-.01))
    for step in [.1,.5,1.]:
        timer=penalty=0.
        for _ in range(round(10/step)):
            timer,value=cost(timer,step);penalty+=value
        assert timer==pytest.approx(10.) and penalty==pytest.approx(-.7)


@pytest.mark.parametrize('exemption',[{'stopped':False},{'zero_command':False},{'eligible':False}])
def test_movement_gear_request_validity_or_success_exemption_resets_timer(exemption):
    assert cost(10.,.5,**exemption)==(0.,0.)


def test_idle_penalty_does_not_force_a_vehicle_action_or_change_physics(config):
    c=copy.deepcopy(config);c['reward']['idle']=-.1;c['simulation']['idle_grace_s']=3.
    c['simulation']['bounds']=[-100.,100.,-100.,100.];c['layout']['obstacles']=[]
    env=ParkingEnv(c)
    try:
        reset_at_distance(env,8.);initial=env.state.pose().copy();total=0.
        for _ in range(40):
            _,_,term,trunc,info=env.step([0.,0.]);total+=info['reward_terms']['idle']
            assert not (term or trunc)
        assert total==pytest.approx(-.1,abs=1e-8)
        assert env.state.speed==0.
        assert (env.state.pose()==initial).all()
        assert env.last_action[1]==0.
    finally:env.close()


def test_success_hold_and_requested_gear_change_are_not_penalized(config):
    c=copy.deepcopy(config);c['reward']['idle']=-.1;c['simulation']['idle_grace_s']=0.
    env=ParkingEnv(c)
    try:
        reset_at_distance(env,0.);env.state.gear=-1;env.estimate.vehicle.gear=-1
        assert env.success_geometry()
        _,_,_,_,info=env.step([0.,0.]);assert info['reward_terms']['idle']==0.
        reset_at_distance(env,8.)
        _,_,_,_,info=env.step([0.,-.5])
        assert info['reward_terms']['idle']==0.
    finally:env.close()


@pytest.mark.parametrize('rate,grace',[(.1,3.),(-.1,-1.),(math.nan,3.)])
def test_bad_idle_reward_rejected(config,rate,grace):
    c=copy.deepcopy(config);c['reward']['idle']=rate;c['simulation']['idle_grace_s']=grace
    with pytest.raises(ValueError,match='idle reward'):ParkingEnv(c)
