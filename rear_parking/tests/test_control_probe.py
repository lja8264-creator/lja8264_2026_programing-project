import numpy as np
import pytest
from types import SimpleNamespace
from parking_rl.control_probe import filtered_action,ReferencePolicy
from parking_rl.env import ParkingEnv
from parking_rl.geometry import rotation


def test_filter_retains_steer_and_large_direction_requests():
    raw=np.array([.2,.03/1.4],np.float32)
    result=filtered_action(raw,1.4,-1,'stop_band',.1)
    assert result[0]==raw[0] and result[1]==0 and raw[1]!=0
    assert np.array_equal(filtered_action([.2,.5],1.4,-1,'shift_band',.2),np.array([.2,.5],np.float32))
    assert filtered_action([0,-.03/1.4],1.4,-1,'shift_band',.2)[1]<0


def test_tiny_opposite_speed_can_break_parking_hold(config):
    config['simulation'].update(dt=.5,horizon=2.)
    outcomes=[]
    for mode in ('original','stop_band'):
        e=ParkingEnv(config)
        try:
            e.reset(seed=0);goal=e.goal.copy()
            e.reset(options={'state':dict(x=goal[0],y=goal[1],yaw=goal[2],gear=-1)})
            for _ in range(2):
                action=filtered_action([0,.03/config['vehicle']['max_speed']],config['vehicle']['max_speed'],-1,mode,.1)
                info=e.step(action)[-1]
            outcomes.append((info['reason'],e.state.gear))
        finally:e.close()
    assert outcomes[0][0]!='success' and outcomes[0][1]==1
    assert outcomes[1]==('success',-1)


def test_analytic_reference_parks_a_simple_reverse_case(config):
    config['simulation']['dt']=.5
    e=ParkingEnv(config);reference=ReferencePolicy(SimpleNamespace(policy=None),None,config['vehicle'])
    try:
        e.reset(seed=0);goal=e.goal.copy();xy=goal[:2]+rotation(goal[2])@np.array([1.5,0.])
        observation,_=e.reset(options={'state':dict(x=xy[0],y=xy[1],yaw=goal[2],gear=-1)})
        for _ in range(80):
            action,_=reference.predict(observation)
            observation,_,term,trunc,info=e.step(action)
            if term or trunc:break
        assert info['reason']=='success' and info['line_crossings']==0
    finally:e.close()
