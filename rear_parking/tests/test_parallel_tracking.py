from pathlib import Path
import copy
import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env
from parking_rl.env import load_config
from parking_rl.parallel_tracking import TrackingEnv,FEATURES,path_errors
from parking_rl.aisle_starts import valid_aisle_start,valid_start_distance

ROOT=Path(__file__).resolve().parents[1]


def cfg():return load_config(ROOT/'configs/parallel_tracking_v1/config.yaml')


def test_observation_is_explicit_and_zero_residual_matches_reference_exactly():
    c=cfg();e=TrackingEnv(c)
    try:
        check_env(e,skip_render_check=True)
        obs,info=e.reset(seed=98000001)
        assert obs.shape==(48+len(FEATURES),) and obs.dtype==np.float32
        assert valid_aisle_start(e.base.state,c) and valid_start_distance(e.base.state,e.base.bay,c)
        for _ in range(30):
            expected=e.reference.copy();obs,r,t,u,info=e.step([0.,0.])
            np.testing.assert_array_equal(info['issued_action'],expected)
            assert r==pytest.approx(sum(info['reward_terms'].values()))
            assert np.isfinite(obs).all()
        with pytest.raises(ValueError):e.step([float('nan'),0.])
    finally:e.close()


def test_residual_never_changes_planned_direction_or_stopped_phase_speed():
    e=TrackingEnv(cfg())
    try:
        e.reset(seed=98000002)
        for index in range(100):
            phase=e.phase;direction=e.item['direction'];ref=e.reference.copy()
            _,_,t,u,info=e.step([(-1.)**index,(-1.)**(index+1)])
            assert info['issued_action'][1]*direction>=0
            if phase!='drive' or abs(ref[1]*e.c['max_speed'])<=.01:
                np.testing.assert_array_equal(info['issued_action'],ref)
            if t or u:break
    finally:e.close()


def test_invalid_target_stops_and_known_path_rejects_unvalidated_response_model():
    c=cfg();e=TrackingEnv(c)
    try:
        e.reset(seed=98000003);raw=e.raw.copy();raw[25]=0.;e.prepare(raw)
        assert e.reference[1]==0.
    finally:e.close()
    c['vehicle']['longitudinal_model']='second_order_v1'
    c['vehicle']['longitudinal_response']=dict(schema='second_order_v1',natural_frequency=5.,damping=.5,delay_s=.2,stop_gain=10.)
    with pytest.raises(ValueError,match='stopping law'):TrackingEnv(c)


def test_path_errors_have_signed_lateral_distance_and_no_phase_bonus_reset():
    item=dict(pose=[2.,0.,0.],curvature=0.,direction=1)
    remaining,cross,angle=path_errors(np.array([0.,.3,0.]),item)
    assert remaining==2. and cross==.3 and angle==0.


def test_training_checkpoint_contract_and_actual_command_replay(tmp_path):
    from parking_rl.parallel_tracking import train,load_policy
    from parking_rl.live_view import TrainingReplay
    c=cfg();c['training'].update(n_steps=8,batch_size=8,n_epochs=1)
    train(c,tmp_path/'run',8)
    model,norm=load_policy(tmp_path/'run/final',c);e=TrackingEnv(c)
    try:
        obs,_=e.reset(seed=98330001);count=norm.obs_rms.count
        a,_=model.predict(norm.normalize_obs(obs),deterministic=True)
        assert a.shape==(2,) and norm.obs_rms.count==count and not norm.training
        wrong=copy.deepcopy(c);wrong['path_tracking']['max_steer_residual_rad']*=2
        with pytest.raises(ValueError,match='schema'):load_policy(tmp_path/'run/final',wrong)
    finally:norm.close();e.close()
    replay=TrainingReplay(tmp_path/'run')
    try:
        replay.poll();assert replay.follow(logged_state=True)
        assert replay.max_verified_error==0. and not replay.logged_state_mode
    finally:replay.close()
