import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.providers import observation_contract,TruthProvider
from parking_rl.providers import goal_frame_features
from parking_rl.learning import fingerprint,load_policy

ROOT=Path(__file__).resolve().parents[1]


def configuration():return load_config(ROOT/'configs/parallel_clean_v1/history_config.yaml')


def test_history_is_append_only_and_reset_does_not_retain_previous_commands():
    c=configuration();old=copy.deepcopy(c);old['observation']['control_history']=False
    e=ParkingEnv(c);before=ParkingEnv(old)
    try:
        obs,_=e.reset(seed=414,options=dict(bay_index=11));plain,_=before.reset(seed=414,options=dict(bay_index=11))
        assert obs.shape==(48,) and plain.shape==(45,) and np.allclose(obs[:45],plain)
        assert np.array_equal(obs[-3:],np.zeros(3))
        obs,*_=e.step([2.,-2.]);assert np.allclose(obs[-3:-1],[1.,-1.])
        repeat=e.observation();assert np.array_equal(obs,repeat)
        fresh,_=e.reset(seed=414,options=dict(bay_index=11));assert np.array_equal(fresh[-3:],np.zeros(3))
        assert observation_contract(c)[1][:45]==observation_contract(old)[1]
        assert fingerprint(c)!=fingerprint(old)
    finally:e.close();before.close()


def test_history_records_safety_filtered_command_and_uses_observed_speed():
    class InvalidProvider(TruthProvider):
        def read(self,env):
            estimate=super().read(env);estimate.valid=False;return estimate
    c=configuration();e=ParkingEnv(c,provider=InvalidProvider())
    try:
        e.reset(seed=1,options=dict(bay_index=11));obs,_,_,_,info=e.step([1.,1.])
        assert info['safety_stop'] and np.allclose(obs[-3:-1],[0.,0.])
        assert obs[-1]==pytest.approx(info['elapsed']/5.)
    finally:e.close()
    class MovingEstimate(TruthProvider):
        def read(self,env):
            estimate=super().read(env);estimate.vehicle=copy.copy(env.state);estimate.vehicle.speed=.2;return estimate
    e=ParkingEnv(c,provider=MovingEstimate())
    try:
        e.reset(seed=1,options=dict(bay_index=11));obs,*_=e.step([0.,0.])
        assert e.state.speed==0. and obs[-1]==0.  # Sensor estimate, not reward truth.
    finally:e.close()


def test_old_checkpoint_cannot_silently_load_with_history_inputs(tmp_path):
    c=configuration();old=copy.deepcopy(c);old['observation']['control_history']=False
    (tmp_path/'metadata.json').write_text(json.dumps(dict(preprocessing=fingerprint(old))))
    with pytest.raises(ValueError,match='retraining required'):load_policy(tmp_path,c)


def test_goal_frame_features_use_observable_scalars_and_remember_initial_side():
    c=configuration();old=copy.deepcopy(c);c['observation']['goal_frame_features']=True
    assert len(observation_contract(c)[1])==52 and fingerprint(c)!=fingerprint(old)
    e=ParkingEnv(c)
    try:
        obs,_=e.reset(seed=41,options=dict(bay_index=11))
        assert obs.shape==(52,) and obs[48]==1.
        assert np.allclose(obs[45:48],goal_frame_features(obs[:9]))
        assert np.allclose(obs[-3:],[0.,0.,0.])
        # Change only the supplied target estimate. Derived inputs follow it;
        # the remembered initial approach side does not flip near the goal.
        e.estimate.goal[1]=e.state.y+2.
        measured=e.observation()
        assert measured[46]<0 and measured[48]==1.
        assert np.allclose(measured[45:48],goal_frame_features(measured[:9]))
        left,_=e.reset(seed=41,options=dict(bay_index=13));assert left[48]==-1.
    finally:e.close()
