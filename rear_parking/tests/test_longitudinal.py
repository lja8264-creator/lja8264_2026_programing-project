import copy
import math
import numpy as np
import pytest
from parking_rl.longitudinal import SecondOrderLongitudinal
from parking_rl.model import State,Actuator


def candidate_config(base):
    c=copy.deepcopy(base['vehicle']);c.update(acceleration=8.,deceleration=8.,longitudinal_model='second_order_v1')
    c['longitudinal_response']=dict(schema='second_order_v1',natural_frequency=8.,damping=.25,delay_s=.1,stop_gain=12.)
    return c


def test_delay_overshoot_and_settling_without_velocity_teleport(config):
    c=candidate_config(config);plant=SecondOrderLongitudinal(c);v=0.;values=[]
    for _ in range(800):v=plant.update(v,.5,.01);values.append(v)
    assert max(abs(x) for x in values[:10])==0.
    assert .52<max(values)<c['max_speed']
    assert abs(values[-1]-.5)<.001
    assert np.max(abs(np.diff([0.,*values])))/.01<=8.+1e-8


def test_stop_cancels_pending_delayed_torque_and_stays_stopped(config):
    c=candidate_config(config);plant=SecondOrderLongitudinal(c);v=0.
    for _ in range(4):v=plant.update(v,.7,.01)
    for _ in range(400):v=plant.update(v,0.,.01)
    assert v==0. and plant.acceleration==0.


def test_reverse_waits_for_stop_and_gear_dwell(config):
    c=candidate_config(config);a=Actuator(c);s=State(speed=.4,gear=1);switched=False
    for _ in range(1500):
        a.update(s,0.,-.4,.01)
        if s.gear==1:assert s.speed>=0.
        else:switched=True
        assert abs(s.speed)<=c['max_speed'] and math.isfinite(s.speed)
    assert switched and s.gear==-1 and a.switches==1 and abs(s.speed+.4)<.001


def test_stiff_parameters_remain_bounded_and_invalid_inputs_rejected(config):
    c=candidate_config(config);c['longitudinal_response'].update(natural_frequency=40.,damping=1.5)
    p=SecondOrderLongitudinal(c);v=0.
    for _ in range(50):v=p.update(v,.5,.1)
    assert abs(v-.5)<.001
    with pytest.raises(ValueError):p.update(v,.5,0.)
    c['longitudinal_response']['delay_s']=float('nan')
    with pytest.raises(ValueError):SecondOrderLongitudinal(c)
