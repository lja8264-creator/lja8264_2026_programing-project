import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
import torch
from stable_baselines3.common.vec_env import DummyVecEnv,VecNormalize

from parking_rl.env import ParkingEnv,load_config
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.learning import TimedPPO,fingerprint,train,save_bundle,load_policy
from parking_rl.parking_curriculum import mixed_case_settings,continuous_settings
from parking_rl.parking_recovery import recovery_config,split_jobs,transfer_features,action_prediction
from parking_rl.providers import observation_contract

PROJECT=Path('rear_parking/configs/ppo_parking_curriculum_v6')


def mixed():return mixed_case_settings(continuous_settings(load_config(PROJECT/'config.yaml')))


def test_recovery_keeps_all_realistic_starts_and_physics_and_increases_credit_horizon():
    old=mixed();c=recovery_config(old)
    for name in ('vehicle','simulation','layout','reward'):
        assert c[name]==old[name]
    assert c['direct_ppo']['training_starts']==old['direct_ppo']['training_starts']
    assert c['direct_ppo']['target_ids']==old['direct_ppo']['target_ids']
    assert len(observation_contract(c)[1])==68
    assert c['training']['n_steps']*c['simulation']['dt']>=c['simulation']['horizon']
    assert c['training']['gamma']**240>.45
    assert c['training']['ent_coef']==0.
    env=DirectParkingEnv(c)
    try:
        obs,info=env.reset(seed=79)
        assert obs.shape==(68,) and info['state']['gear']==1
        assert info['state']['speed']==0 and env.observation_space.contains(obs)
        names=observation_contract(c)[1]
        assert obs[names.index('last_target_speed/max')]==0
        env.step([.1,.5])
        assert env.observation()[names.index('last_target_speed/max')]>0
    finally:env.close()


def test_demonstrations_never_start_from_validation_and_dev_starts_are_disjoint():
    c=mixed();manifests=[PROJECT/'all_twenty_one/validation.json',PROJECT/'all_twenty_one/held_out.json']
    jobs,hashes=split_jobs(c,manifests)
    assert len(jobs)==126 and len(hashes)==2
    signatures=lambda split:{json.dumps(j['options']['state'],sort_keys=True) for j in jobs if j['split']==split}
    assert not signatures('train')&signatures('dev')
    assert len({(j['options']['bay_index'],j['options']['start_kind']) for j in jobs if j['split']=='train'})==63
    c['direct_ppo']['training_starts'][0]=json.loads(manifests[0].read_text())['cases'][0]['options']
    with pytest.raises(ValueError,match='overlaps evaluation'):split_jobs(c,manifests)


def test_name_mapped_hidden_features_and_tanh_loss_have_real_gradients():
    old=mixed();c=recovery_config(old)
    env1=DummyVecEnv([lambda:ParkingEnv(old)]);env2=DummyVecEnv([lambda:ParkingEnv(c)])
    try:
        a=TimedPPO('MlpPolicy',env1,n_steps=8,batch_size=8,policy_kwargs=dict(net_arch=[64,64]))
        b=TimedPPO('MlpPolicy',env2,n_steps=8,batch_size=8,use_sde=True,
            policy_kwargs=dict(net_arch=[64,64],squash_output=True))
        transfer_features(a,b,old,c)
        old_names=observation_contract(old)[1];names=observation_contract(c)[1]
        weights=b.policy.mlp_extractor.policy_net[0].weight
        for i,name in enumerate(old_names):
            assert torch.equal(weights[:,names.index(name)],a.policy.mlp_extractor.policy_net[0].weight[:,i])
        assert torch.count_nonzero(weights[:,names.index('ego_goal_x/12')])==0
        x=torch.as_tensor(env2.reset());prediction=action_prediction(b.policy,x)
        assert torch.all(prediction.abs()<=1)
        loss=(prediction-torch.tensor([[.3,-.6]])).square().mean()
        loss.backward();assert b.policy.action_net.weight.grad.abs().sum()>0
    finally:env1.close();env2.close()


def test_anchor_is_train_only_and_survives_model_resume_without_embedding_dataset(tmp_path):
    c=recovery_config(mixed());c.pop('auto_training');c['simulation']['horizon']=.5
    c['training'].update(num_envs=1,n_steps=8,batch_size=8,n_epochs=1,
        eval_every=1000,checkpoint_every=1000,stop_file=str(tmp_path/'STOP'))
    env=ParkingEnv(c);observations=np.array([env.reset(options=r)[0] for r in c['direct_ppo']['training_starts'][:8]])
    env.close();data=tmp_path/'demo';data.mkdir()
    np.savez_compressed(data/'train.npz',observations=observations,actions=np.tile([.2,-.5],(8,1)).astype(np.float32))
    digest=hashlib.sha256((data/'train.npz').read_bytes()).hexdigest()
    (data/'dataset.json').write_text(json.dumps(dict(preprocessing=fingerprint(c))))
    c['training']['demonstration_anchor']=dict(dataset=str(data),sha256=digest,steps=1,batch_size=8,coefficient=1.)
    norm=VecNormalize(DummyVecEnv([lambda:ParkingEnv(c)]),norm_reward=False)
    norm.obs_rms.update(observations);norm.training=False
    model=TimedPPO('MlpPolicy',norm,n_steps=8,batch_size=8,use_sde=True,
        policy_kwargs=dict(net_arch=[64,64],squash_output=True))
    source=tmp_path/'source';save_bundle(model,c,source,norm);norm.close()
    run=tmp_path/'run';report=train(c,run,8,PROJECT/'all_twenty_one/validation.json',source,env_factory=DirectParkingEnv)
    assert report['environment_steps']==8
    resumed,resumed_norm=load_policy(run/'final',c)
    try:
        assert not hasattr(resumed,'_anchor_x')
        assert report['demonstration_anchor_updates']==1
        assert np.isfinite(report['demonstration_anchor_loss'])
        bad=copy.deepcopy(c);bad['training']['demonstration_anchor']['sha256']='incorrect'
        with pytest.raises(ValueError,match='hash mismatch'):
            model.configure_demonstration_anchor(bad,None)
    finally:resumed_norm.close()
