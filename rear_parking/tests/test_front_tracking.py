import copy
import json
from pathlib import Path
import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env
from parking_rl.env import load_config
from parking_rl.front_tracking import FrontTrackingEnv
from parking_rl.parallel_tracking import contract,make_env

ROOT=Path(__file__).resolve().parents[1]


def config():return load_config(ROOT/'configs/front_tracking_v2/config.yaml')


def test_front_path_has_explicit_contract_and_same_continuous_vehicle_handoff():
    c=config();e=FrontTrackingEnv(c)
    try:
        check_env(e,skip_render_check=True)
        case=json.loads((ROOT/'configs/front_tracking_v2/validation.json').read_text())['cases'][0]
        obs,info=e.reset(seed=case['seed'],options=case['options']);assert obs.shape==(77,)
        assert contract(c)['schema']=='front_path_handoff_residual_v1'
        count=e.rear.norm.obs_rms.count;weights={k:v.clone() for k,v in e.rear.model.policy.state_dict().items()};events=0;rear_steps=0
        initial=e.base.initial_state.copy()
        while not e.finished:
            obs,r,t,u,info=e.step([0.,0.]);events+=info['handoff_event'];rear_steps+=info['phase']=='rear'
            assert r==pytest.approx(sum(info['reward_terms'].values()))
        assert info['reason']=='success' and info['handed_off'] and events==1 and rear_steps>0
        assert info['line_crossings']==0 and e.base.initial_state==initial and info['elapsed']>40
        assert e.rear.norm.obs_rms.count==count
        assert all(np.array_equal(v.numpy(),weights[k].numpy()) for k,v in e.rear.model.policy.state_dict().items())
        with pytest.raises(RuntimeError):e.step([0.,0.])
        e.reset(seed=123);assert not e.switched and not e.finished
    finally:e.close()


def test_unvalidated_front_starts_cannot_silently_reuse_the_cached_path():
    e=FrontTrackingEnv(config())
    try:
        state=dict(e.h['start_reference']);state['x']+=5
        with pytest.raises(ValueError,match='coverage'):e.reset(options=dict(state=state))
        with pytest.raises(ValueError,match='certified target'):e.reset(options=dict(bay_index=0))
    finally:e.close()


def test_front_handoff_cannot_load_a_different_frozen_rear_certificate(tmp_path):
    c=config();bank=json.loads(Path(c['front_handoff']['bank']).read_text());bank['rear_identity']['model_sha256']='wrong'
    path=tmp_path/'bank.json';path.write_text(json.dumps(bank));c['front_handoff']['bank']=str(path)
    with pytest.raises(ValueError,match='differs'):make_env(c)


def test_creep_guard_prevents_residual_from_disabling_motion_and_preserves_stops():
    c=load_config(ROOT/'configs/front_tracking_v3/config.yaml')
    case=json.loads((ROOT/'configs/front_tracking_v3/validation.json').read_text())['cases'][6]
    e=FrontTrackingEnv(c)
    try:
        e.reset(seed=case['seed'],options=case['options'])
        assert e.phase=='drive'
        assert abs(e.reference[1]*e.c['max_speed'])==pytest.approx(.05001)
        _,_,_,_,info=e.step([0.,-1.])
        assert abs(info['issued_action'][1]*e.c['max_speed'])>e.c['speed_deadband_mps']
        assert abs(e.base.state.speed)>0
        # Stop commands remain zero: the guard only applies during moving phases.
        e.phase='brake';e.reference=np.array([0.,0.],np.float32)
        _,_,_,_,info=e.step([0.,1.])
        assert info['issued_action'][1]==0
        old=copy.deepcopy(c);old['path_tracking'].pop('min_creep_guard')
        assert contract(c)!=contract(old)
    finally:e.close()
