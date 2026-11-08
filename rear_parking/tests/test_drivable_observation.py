import copy
import numpy as np
import pytest
pytest.importorskip('shapely')
from gymnasium.utils.env_checker import check_env
from parking_rl.env import ParkingEnv
from parking_rl.geometry import segment_ray_distances
from parking_rl.providers import NoisyProvider, observation_contract
from parking_rl.learning import TimedPPO, load_policy, save_bundle
from parking_rl.migration import upgrade_drivable
from stable_baselines3.common.vec_env import DummyVecEnv,VecNormalize


def observed(config):
    c=copy.deepcopy(config)
    c.setdefault('observation',{})['paint_rays']=True
    c['observation']['drivable_rays']=True
    c['simulation']['maneuver_drivable']=True
    c['layout']['aisle_polygons']=[[[-30,-30],[30,-30],[30,30],[-30,30]]]
    return c


def test_boundary_ray_intersections_and_rotation():
    segments=np.array([[[2,-3],[2,3]],[[-2,-3],[-2,3]],[[-2,3],[2,3]],[[-2,-3],[2,-3]]])
    rays=segment_ray_distances([0,0,0],segments)
    np.testing.assert_allclose(rays[[0,4,8,12]],[2,3,2,3])
    np.testing.assert_allclose(segment_ray_distances([0,0,np.pi/2],segments)[[0,4,8,12]],[3,2,3,2])
    np.testing.assert_array_equal(segment_ray_distances([0,0,0],[]),np.full(16,12.))


def test_observed_contract_and_delayed_boundary_without_truth_leak(config):
    c=observed(config);e=ParkingEnv(c)
    try:
        check_env(e,skip_render_check=True)
        o,_=e.reset(seed=7)
        assert o.shape==(61,) and len(observation_contract(c)[1])==61
        assert np.isfinite(o).all()
        e.config['perception'].update(delay_s=.5,dropout=0.)
        p=NoisyProvider();p.reset(e)
        first=p.read(e)
        assert not first.valid and len(first.drivable_segments)==0
        assert np.all(segment_ray_distances(first.vehicle.pose(),first.drivable_segments)==12.)
        e.elapsed=.6;received=p.read(e)
        assert received.valid and len(received.drivable_segments)>0
    finally:e.close()


def test_append_only_migration_preserves_initial_policy_and_normalization(config,tmp_path):
    import torch
    torch.set_num_threads(1)
    c=observed(config);previous=copy.deepcopy(c);previous['observation']['drivable_rays']=False
    cfg=previous['training'];cfg['net_arch']=[16,16]
    c['training']['net_arch']=[16,16]
    base=DummyVecEnv([lambda:ParkingEnv(previous)])
    norm=VecNormalize(base,norm_reward=False)
    try:
        model=TimedPPO('MlpPolicy',norm,n_steps=8,batch_size=8,device='cpu',policy_kwargs=dict(net_arch=[16,16]),verbose=0)
        norm.reset();norm.obs_rms.mean=np.linspace(-.2,.2,45);norm.obs_rms.var=np.linspace(.5,2.,45)
        model.num_timesteps=1234;save_bundle(model,previous,tmp_path/'source',norm)
    finally:norm.close()
    upgrade_drivable(tmp_path/'source',c,tmp_path/'expanded')
    old,on=load_policy(tmp_path/'source',previous);new,nn=load_policy(tmp_path/'expanded',c)
    try:
        rng=np.random.default_rng(4);raw=rng.uniform(-1,1,(10,45)).astype('float32')
        expanded=np.column_stack((raw,rng.uniform(-1,1,(10,16)))).astype('float32')
        a=old.predict(on.normalize_obs(raw),deterministic=True)[0]
        b=new.predict(nn.normalize_obs(expanded),deterministic=True)[0]
        np.testing.assert_allclose(a,b,atol=1e-6)
        np.testing.assert_array_equal(on.obs_rms.mean,nn.obs_rms.mean[:45])
        assert new.num_timesteps==1234 and not nn.training
        with pytest.raises(ValueError):load_policy(tmp_path/'source',c)
    finally:on.close();nn.close()
