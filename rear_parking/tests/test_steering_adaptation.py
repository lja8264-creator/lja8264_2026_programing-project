import copy
import hashlib
import math
import numpy as np
import pytest
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
from parking_rl.env import ParkingEnv
from parking_rl.learning import save_bundle, load_policy
from parking_rl.parallel_residual_policy import install, isolate
from parking_rl.steering_adaptation import expanded_config, action_mapping, observations, migrate_bundle


def test_expansion_preserves_old_physical_angles_speed_and_other_settings(config):
    c = copy.deepcopy(config)
    c['simulation']['action_encoding'] = dict(kind='categorical_commands_v1', steering=[-1.,-.5,0.,.5,1.],speed=[-1.,0.,1.])
    changed = expanded_config(c,45.); mapping = action_mapping(c,changed)
    np.testing.assert_allclose(np.asarray(changed['simulation']['action_encoding']['steering'])[mapping]*changed['vehicle']['max_steer'],
                               np.asarray(c['simulation']['action_encoding']['steering'])*c['vehicle']['max_steer'],atol=1e-12)
    restored = copy.deepcopy(changed);restored['vehicle']['max_steer']=c['vehicle']['max_steer']
    restored['simulation']['action_encoding']['steering']=c['simulation']['action_encoding']['steering']
    assert restored==c
    assert changed['simulation']['action_encoding']['steering'][0]==-1. and changed['simulation']['action_encoding']['steering'][-1]==1.


@pytest.mark.parametrize('degrees',[0.,30.,36.25,90.,math.nan])
def test_migration_does_not_accept_unconfirmed_or_smaller_invalid_limits(config,degrees):
    with pytest.raises(ValueError):expanded_config(config,degrees)


def test_expanded_checkpoint_keeps_physical_actions_values_adam_and_source(config,tmp_path):
    c=copy.deepcopy(config);c['simulation']['action_encoding']=dict(kind='categorical_commands_v1',steering=[-1.,0.,1.],speed=[-1.,0.,1.])
    c['layout']['bays'][-1].update(id='parallel_test',parking_style='parallel',width=2.3,depth=6.2)
    c['direct_ppo']=dict(target_ids=[b['id']for b in c['layout']['bays']])
    c['training'].update(num_envs=1,freeze_obs_normalization=True,learning_rate=3e-5,n_steps=8,batch_size=4,n_epochs=1)
    env=DummyVecEnv([lambda:ParkingEnv(c)]);norm=VecNormalize(env,norm_reward=False);norm.training=False
    torch.set_num_threads(1)
    raw=np.zeros((32,29),np.float32);raw[:,3]=1.;raw[:,4:6]=[2.6/6,5.1/10];raw[::2,4:6]=[2.3/6,6.2/10];raw[:,7]=np.linspace(-1.,1.,32)
    norm.obs_rms.update(raw)
    model=PPO('MlpPolicy',norm,n_steps=8,batch_size=4,n_epochs=1,learning_rate=3e-5,policy_kwargs=dict(net_arch=[16,16]),seed=8)
    install(model,c,norm);isolate(model,model)
    for p in model.policy.parameters():p.grad=torch.ones_like(p)*.01
    model.policy.optimizer.step();model.policy.optimizer.zero_grad(set_to_none=True)
    source=tmp_path/'source';save_bundle(model,c,source,norm);digest=hashlib.sha256((source/'model.zip').read_bytes()).hexdigest()
    new=expanded_config(c,45.)
    try:
        with pytest.raises(ValueError,match='schema/scales'):load_policy(source,new)
        report=migrate_bundle(source,new,tmp_path/'migrated',raw)
        assert report['probes']==32 and report['inherited_deterministic_physical_commands_preserved']
        migrated,mnorm=load_policy(tmp_path/'migrated',new)
        try:
            assert migrated.action_space.nvec.tolist()==[5,3]
            assert mnorm.action_space.nvec.tolist()==[5,3]
            np.testing.assert_allclose(norm.normalize_obs(raw),mnorm.normalize_obs(observations(raw,c,new)),atol=2e-6)
            rowmap=np.r_[action_mapping(c,new),np.arange(3)+5]
            previous=dict(model.policy.named_parameters())
            for name,param in migrated.policy.named_parameters():
                before=previous[name];oldstate=model.policy.optimizer.state[before];newstate=migrated.policy.optimizer.state[param]
                for key in ('exp_avg','exp_avg_sq'):
                    actual=newstate[key] if before.shape==param.shape else newstate[key][rowmap]
                    torch.testing.assert_close(actual,oldstate[key],rtol=0,atol=0)
                if before.shape==param.shape:torch.testing.assert_close(param,before,rtol=0,atol=0)
                else:torch.testing.assert_close(param[rowmap],before,rtol=0,atol=0)
        finally:mnorm.close()
        assert hashlib.sha256((source/'model.zip').read_bytes()).hexdigest()==digest
        changed=copy.deepcopy(new);changed['reward']['success']+=1
        with pytest.raises(ValueError,match='Unrelated physical/task'):migrate_bundle(source,changed,tmp_path/'bad',raw)
    finally:norm.close()
