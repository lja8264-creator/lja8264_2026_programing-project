import copy,json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.direct_live import LiveParkingEnv,live_speed_deadband
from parking_rl.env import load_config,ParkingEnv
from parking_rl.action_codec import encode
from parking_rl.model import State


def test_small_signed_command_is_not_magnified_and_explicit_stop_still_stops(controller):
    c=controller;c.live_speed_deadband=.01
    c.action=np.array([1.,-.02825983613729477])
    result=c.command()
    assert result['speed']==pytest.approx(-.03956377059221267)
    assert not result['deadband_applied']
    c.action=np.zeros(2)
    assert c.command()['speed']==0.
    c.action=np.array([0.,.005/c.c['max_speed']])
    assert c.command()['speed']==0.


@pytest.fixture
def controller():
    from parking_rl.direct_live import DirectTrialController
    root=Path('rear_parking/reports/ppo_live_v1')
    c=DirectTrialController(root/'report.json',root/'trajectory.json')
    try:yield c
    finally:c.close()


def test_execution_simulation_changes_actuator_only_not_trained_vehicle():
    config=load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml')
    config['direct_ppo']['live_speed_deadband_mps']=.01
    case=config['direct_ppo']['training_starts'][0]
    old=ParkingEnv(config);new=LiveParkingEnv(config)
    try:
        old.reset(seed=1,options=case);new.reset(seed=1,options=case)
        assert old.actuator.c['speed_deadband_mps']==.05
        assert new.actuator.c['speed_deadband_mps']==.01
        assert new.c['speed_deadband_mps']==old.c['speed_deadband_mps']==.05
        # Isolate the longitudinal response: same gear, steering, real SI target.
        a=State(0.,0.,0.,0.,0.,-1);b=copy.deepcopy(a)
        for _ in range(100):
            old.actuator.update(a,0.,-.03956,.02)
            new.actuator.update(b,0.,-.03956,.02)
        assert a.speed==0. and -.045<b.speed<-.03
    finally:old.close();new.close()


@pytest.mark.parametrize('value',[-.01,.06,float('nan'),'0.01'])
def test_invalid_runtime_override_is_rejected(value):
    c=load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml')
    c['direct_ppo']['live_speed_deadband_mps']=value
    with pytest.raises(ValueError,match='deadband'):live_speed_deadband(c)
