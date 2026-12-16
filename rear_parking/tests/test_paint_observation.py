import copy
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
import torch
from gymnasium.utils.env_checker import check_env
from parking_rl.env import ParkingEnv,load_config
from parking_rl.geometry import rectangle,paint_ray_distances,ray_distances
from parking_rl.learning import train,load_policy
from parking_rl.migration import upgrade_paint
from parking_rl.providers import encode,observation_contract,TrackedProvider
from parking_rl.model import State


def test_finite_width_paint_rays_and_inside_strip():
    polygon=rectangle(2.,0.,0.,.05,.05,4.)
    distances=paint_ray_distances([0.,0.,0.],[polygon])
    assert distances[0]==pytest.approx(1.95)
    assert distances[4]==12 and distances[8]==12
    assert np.array_equal(paint_ray_distances([2.,0.,0.],[polygon]),np.zeros(16))
    assert np.array_equal(paint_ray_distances([0.,0.,0.],[]),np.full(16,12.))
    for yaw in (0.,.3,1.5):
        expected=ray_distances([0.,0.,yaw],[polygon],[-100,100,-100,100])
        assert np.allclose(paint_ray_distances([0.,0.,yaw],[polygon]),expected)


def test_45_input_truth_and_old_29_contract(config):
    old=ParkingEnv(config);old_obs,_=old.reset(seed=5)
    new_config=copy.deepcopy(config);new_config['observation']=dict(paint_rays=True)
    new=ParkingEnv(new_config)
    try:
        obs,info=new.reset(seed=5)
        assert old_obs.shape==(29,) and obs.shape==(45,)
        assert np.array_equal(obs[:29],old_obs)
        assert new.observation_space.contains(obs) and info['schema']=='rear_axle_paint_v2_45'
        assert observation_contract(new_config)[1][:29]==observation_contract(config)[1]
        same_pose=old.initial_state
        first,_=new.reset(options={'state':same_pose,'bay_index':0})
        second,_=new.reset(options={'state':same_pose,'bay_index':1})
        assert np.array_equal(first[-16:],second[-16:])  # map rays do not reveal a hidden target opening
        check_env(new,skip_render_check=True)
    finally:old.close();new.close()


def test_noisy_paint_observation_delayed_and_not_reward_truth(config):
    config['observation']=dict(paint_rays=True)
    config['perception'].update(source='noisy',delay_s=.2,observe_period=.1,dropout=0.,position_std=0.,bias_std=0.)
    e=ParkingEnv(config)
    try:
        obs,_=e.reset(seed=8);original=e.observed_paint.copy()
        assert not e.estimate.valid and len(e.estimate.paint_polygons)==0
        e.observed_paint=e.observed_paint+100
        for _ in range(2):obs,_,_,_,_=e.step([0,0])
        assert np.array_equal(e.estimate.paint_polygons,original)
        snapshot=obs.copy();e.goal+=100;e.paint.polygons+=100
        assert np.array_equal(snapshot,encode(e.estimate,e.c,e.sim['bounds']))
    finally:e.close()


def test_upgrade_preserves_old_policy_and_extends_normalization(config,tmp_path):
    config['simulation']['horizon']=.5
    config['training'].update(n_steps=16,batch_size=8,n_epochs=1,eval_every=100,checkpoint_every=16,vec_normalize=True)
    manifest=tmp_path/'validation.json';manifest.write_text('{"split":"validation","cases":[]}')
    train(config,tmp_path/'old',16,manifest)
    changed=copy.deepcopy(config);changed['observation']=dict(paint_rays=True);changed['simulation']['dt']=.5
    with pytest.raises(ValueError,match='schema'):load_policy(tmp_path/'old/final',changed)
    report=upgrade_paint(tmp_path/'old/final',changed,tmp_path/'upgraded')
    assert report['optimizer_reset'] and report['new_inputs']==45
    old,on=load_policy(tmp_path/'old/final',config);new,nn=load_policy(tmp_path/'upgraded',changed)
    try:
        raw=np.linspace(-.5,.5,29,dtype=np.float32);expanded=np.r_[raw,np.ones(16,dtype=np.float32)]
        a,_=old.predict(on.normalize_obs(raw),deterministic=True)
        b,_=new.predict(nn.normalize_obs(expanded),deterministic=True)
        assert np.allclose(a,b,atol=1e-6)
        assert np.array_equal(on.obs_rms.mean,nn.obs_rms.mean[:29])
        assert np.array_equal(nn.obs_rms.mean[29:],np.zeros(16))
        assert nn.obs_rms.count==on.obs_rms.count
        for key in report['expanded_layers']:
            assert torch.count_nonzero(new.policy.state_dict()[key][:,29:])==0
        assert len(new.policy.optimizer.state)==0
    finally:on.close();nn.close()
    result=train(changed,tmp_path/'fine_tuned',16,manifest,tmp_path/'upgraded')
    assert result['initial_timesteps']==16 and result['final_timesteps']==32


def test_new_curriculum_starts_and_half_second_actuator(config):
    c=load_config(Path(__file__).parents[1]/'configs/auto_parking_paint_v2.yaml')
    assert c['auto_training']['max_rounds'] is None and not c['auto_training']['stop_on_target']
    for profile in c['auto_training']['profiles']:
        specific=copy.deepcopy(c);specific['simulation']['aisle_start'].update(profile['aisle_start'])
        e=ParkingEnv(specific)
        try:
            for index in range(11):
                if str(c['layout']['bays'][index]['id']) not in profile['aisle_start']['target_ids']:continue
                obs,info=e.reset(seed=index+40,options={'bay_index':index,'start_mode':'aisle'})
                assert obs.shape==(45,) and info['start_kind']=='aisle' and e.state.speed==0
            e.reset(options={'state':dict(x=0.,y=0.,yaw=0.,gear=1),'start_kind':'explicit','bay_index':0})
            info=e.step([0,-1])[-1]
            assert info['elapsed']==pytest.approx(.5) and info['state']['gear']==-1
            assert info['state']['speed']<0
        finally:e.close()


def test_missing_tracked_paint_is_invalid_without_dimension_change(config):
    config['observation']=dict(paint_rays=True)
    memory=SimpleNamespace(estimate=lambda *args:dict(mean=np.array([0.,0.,0.,5.,3.]),valid=True,age=.2,covariance=np.eye(5)*.01))
    context=SimpleNamespace(config=config,c=config['vehicle'],state=State(),elapsed=1.)
    provider=TrackedProvider(memory,'target',lambda stamp:([],True),lambda *args:True)
    with pytest.raises(ValueError,match='paint reader'):provider.read(context)
    provider.paint_reader=lambda stamp:(None,False)
    estimate=provider.read(context)
    assert not estimate.valid and encode(estimate,config['vehicle'],config['simulation']['bounds']).shape==(45,)
