import copy
import hashlib
import json
from pathlib import Path
import numpy as np
import pytest
import torch
from stable_baselines3.common.vec_env import DummyVecEnv,VecNormalize
from parking_rl.action_codec import encode,decode
from parking_rl.env import ParkingEnv,load_config
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.parking_curriculum import mixed_case_settings,continuous_settings
from parking_rl.parking_recovery import categorical_config,imitation_errors
from parking_rl.learning import TimedPPO,train,save_bundle,load_policy,fingerprint
from parking_rl.live_view import TrainingReplay

PROJECT=Path('rear_parking/configs/ppo_parking_curriculum_v6')


def course():return categorical_config(mixed_case_settings(continuous_settings(load_config(PROJECT/'config.yaml'))))


def test_categorical_zero_is_a_real_stop_and_command_replay_keeps_same_physics():
    c=course();plain=copy.deepcopy(c);plain['simulation'].pop('action_encoding')
    assert fingerprint(c)!=fingerprint(plain)
    e=ParkingEnv(c);f=ParkingEnv(plain);row=c['direct_ppo']['training_starts'][0]
    try:
        e.reset(options=row);f.reset(options=row)
        for command in [[0.,.8]]*3+[[0.,0.]]*3+[[.2,-.8]]*3+[[0.,0.]]*3:
            action=encode(c,command);assert e.action_space.contains(action)
            actual=decode(c,action)
            _,r,t,u,info=e.step(action);_,s,v,w,other=f.step(actual)
            assert info['state']==other['state'] and r==s and (t,u)==(v,w)
            if command==[0.,0.]:assert e.last_action[1]==0.
            if t or u:break
        with pytest.raises(ValueError,match='integer'):e.step([.5,1.])
        with pytest.raises(ValueError,match='finite'):encode(c,[float('nan'),0.])
    finally:e.close();f.close()


def test_categorical_imitation_has_gradients_for_steering_and_speed_heads():
    c=course();env=DummyVecEnv([lambda:ParkingEnv(c)])
    try:
        model=TimedPPO('MlpPolicy',env,n_steps=8,batch_size=8,policy_kwargs=dict(net_arch=[64,64]))
        x=torch.as_tensor(env.reset());y=torch.as_tensor(encode(c,np.array([[.2,-.8]])))
        errors=imitation_errors(model.policy,x,y,True);assert errors.shape==(1,2)
        errors.sum().backward();grad=model.policy.action_net.weight.grad
        split=len(c['simulation']['action_encoding']['steering'])
        assert grad[:split].abs().sum()>0 and grad[split:].abs().sum()>0
    finally:env.close()


def test_parallel_categorical_ppo_anchor_resume_and_exact_training_replay(tmp_path):
    c=course();c.pop('auto_training');c['simulation']['horizon']=1.
    c['training'].update(num_envs=2,n_steps=8,batch_size=8,n_epochs=1,eval_every=1000,
        checkpoint_every=1000,stop_file=str(tmp_path/'STOP'))
    env=ParkingEnv(c);raw=np.array([env.reset(options=row)[0] for row in c['direct_ppo']['training_starts'][:8]]);env.close()
    demo=tmp_path/'demo';demo.mkdir();targets=encode(c,np.tile([.2,-.8],(8,1)))
    np.savez_compressed(demo/'train.npz',observations=raw,actions=targets)
    (demo/'dataset.json').write_text(json.dumps(dict(preprocessing=fingerprint(c))))
    c['training']['demonstration_anchor']=dict(dataset=str(demo),sha256=hashlib.sha256((demo/'train.npz').read_bytes()).hexdigest(),steps=2,batch_size=8,coefficient=1.)
    norm=VecNormalize(DummyVecEnv([lambda:ParkingEnv(c)]),norm_reward=False);norm.obs_rms.update(raw);norm.training=False
    model=TimedPPO('MlpPolicy',norm,n_steps=8,batch_size=8,policy_kwargs=dict(net_arch=[64,64]))
    save_bundle(model,c,tmp_path/'initial',norm);norm.close()
    run=tmp_path/'run';r=train(c,run,16,PROJECT/'all_twenty_one/validation.json',tmp_path/'initial',env_factory=DirectParkingEnv)
    assert r['environment_steps']==16 and r['demonstration_anchor_updates']==2
    second=tmp_path/'second';train(c,second,16,PROJECT/'all_twenty_one/validation.json',run/'final',env_factory=DirectParkingEnv)
    loaded,n=load_policy(second/'final',c)
    try:
        assert not loaded.use_sde and not hasattr(loaded,'_anchor_x')
        assert loaded.action_space.nvec.tolist()==model.action_space.nvec.tolist()
    finally:n.close()
    replay=TrainingReplay(second)
    try:
        replay.poll();assert replay.follow() and replay.max_verified_error<1e-8
    finally:replay.close()
