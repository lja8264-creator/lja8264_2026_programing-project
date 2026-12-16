import copy
import hashlib
import numpy as np
import pytest
import torch
from stable_baselines3.common.logger import configure
from parking_rl.env import ParkingEnv
from parking_rl.learning import save_bundle
from parking_rl.guarded_ppo import GuardedPPO,ActorUpdateGuard,actor_parameters


def configured(config,tmp_path):
    c=copy.deepcopy(config);c['simulation']['action_encoding']=dict(kind='categorical_commands_v1',steering=[-1.,0.,1.],speed=[-1.,0.,1.])
    env=ParkingEnv(c);model=GuardedPPO('MlpPolicy',env,n_steps=8,batch_size=4,n_epochs=1,seed=10,policy_kwargs=dict(net_arch=[16,16]))
    with torch.no_grad():model.policy.action_net.bias[4]=10.
    save_bundle(model,c,tmp_path/'reference')
    raw=np.random.default_rng(4).uniform(-.1,.1,(40,env.observation_space.shape[0])).astype(np.float32)
    path=tmp_path/'guard.npz';np.savez(path,observations=raw,actions=np.tile([1,1],(40,1)),terminal_stop=np.ones(40,bool),sampling_weights=np.ones(40))
    rule=dict(dataset=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),reference=str(tmp_path/'reference'),max_kl=.01,allowed_stop_flips=0,bc_steps=0)
    c['training']['stability_guard']=rule;model.set_logger(configure(str(tmp_path/'log'),[]))
    return c,env,model


def test_excessive_stop_change_is_backtracked_and_critic_is_retained(config,tmp_path):
    c,env,model=configured(config,tmp_path)
    try:
        guard=ActorUpdateGuard(model,c,None);before=guard.begin(model);critic=model.policy.value_net.bias.detach().clone()
        with torch.no_grad():
            model.policy.action_net.bias[4]=-10.;model.policy.action_net.bias[3]=10.
            model.policy.value_net.bias.add_(.25)
        result=guard.finish(model,before)
        assert result['actor_step_fraction']<1. and result['reference_stop_flips']==0
        assert result['probe_kl']<=.01
        torch.testing.assert_close(model.policy.value_net.bias,critic+.25)
        assert bool((model.policy.get_distribution(guard.x).distribution[1].probs.argmax(1)==1).all())
    finally:env.close()


def test_no_change_is_accepted_and_guard_does_not_consume_training_rng(config,tmp_path):
    c,env,model=configured(config,tmp_path)
    try:
        guard=ActorUpdateGuard(model,c,None);rng=torch.get_rng_state().clone();before=guard.begin(model)
        assert guard.finish(model,before)['actor_step_fraction']==1.
        assert torch.equal(rng,torch.get_rng_state())
    finally:env.close()


def test_guard_is_reconstructed_after_checkpoint_load(config,tmp_path):
    c,env,model=configured(config,tmp_path)
    try:
        model.configure_guard(c,None);model.save(tmp_path/'checkpoint')
        restored=GuardedPPO.load(tmp_path/'checkpoint.zip',env=env)
        assert not hasattr(restored,'_actor_update_guard')
        restored.configure_guard(c,None);assert int(restored._actor_update_guard.fixed_stops.sum())==40
    finally:env.close()


def test_stop_protection_requires_reference_confidence(config,tmp_path):
    c,env,model=configured(config,tmp_path)
    try:
        c['training']['stability_guard']['reference_stop_min_probability']=.8
        assert int(ActorUpdateGuard(model,c,None).fixed_stops.sum())==40
        c['training']['stability_guard']['reference_stop_min_probability']=1.
        with pytest.raises(ValueError,match='Insufficient verified'):
            ActorUpdateGuard(model,c,None)
    finally:env.close()


def test_extra_imitation_uses_fixed_batch_and_original_stop_probes(config,tmp_path):
    c,env,model=configured(config,tmp_path)
    try:
        rule=c['training']['stability_guard']
        rule.update(bc_steps=1,batch_size=8)
        original=ActorUpdateGuard(model,c,None)
        path=tmp_path/'examples.npz'
        x=np.ones((12,env.observation_space.shape[0]),np.float32)
        np.savez(path,observations=x,actions=np.tile([0,2],(12,1)),sampling_weights=np.ones(12))
        rule['extra_imitation']=dict(dataset=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),batch_fraction=.25)
        guard=ActorUpdateGuard(model,c,None)
        torch.testing.assert_close(original.fixed_stops,guard.fixed_stops)
        torch.testing.assert_close(original.x,guard.x)
        samples=[]
        hook=model.policy.mlp_extractor.policy_net.register_forward_pre_hook(lambda module,args:samples.append(args[0].detach().clone()))
        try:
            assert np.isfinite(guard.small_imitation(model))
        finally:
            hook.remove()
        assert len(samples)==1 and samples[0].shape[0]==8
        assert int((samples[0]==1).all(dim=1).sum())==2
        rule['extra_imitation']['sha256']='bad'
        with pytest.raises(ValueError,match='dataset changed'):
            ActorUpdateGuard(model,c,None)
    finally:env.close()


def test_terminal_rehearsal_ignores_moving_labels_and_does_not_train_steering_head(config,tmp_path):
    c,env,model=configured(config,tmp_path)
    try:
        c['training']['stability_guard'].update(bc_steps=2,imitation_mode='terminal_stops',bc_learning_rate=.001)
        guard=ActorUpdateGuard(model,c,None)
        # Deliberately conflicting motion/steering labels must be irrelevant
        # in braking-only rehearsal. All fixed stop probes remain eligible.
        guard.labels[:]=torch.tensor([0,2])
        before=model.policy.action_net.weight[:3].detach().clone()
        bias=model.policy.action_net.bias[:3].detach().clone()
        value=model.policy.value_net.weight.detach().clone()
        assert np.isfinite(guard.small_imitation(model))
        torch.testing.assert_close(model.policy.action_net.weight[:3],before,rtol=0,atol=0)
        torch.testing.assert_close(model.policy.action_net.bias[:3],bias,rtol=0,atol=0)
        torch.testing.assert_close(model.policy.value_net.weight,value,rtol=0,atol=0)
        with torch.no_grad():
            assert (model.policy.get_distribution(guard.x).distribution[1].probs.argmax(1)==guard.stop_index).all()
    finally:env.close()


def test_separate_actor_critic_grad_clip_prevents_critic_from_crushing_actor(config,tmp_path):
    from parking_rl.guarded_ppo import separate_actor_critic_grad_clip
    c,env,model=configured(config,tmp_path)
    try:
        actor_ids={id(p) for _,p in actor_parameters(model.policy)}
        for p in model.policy.parameters():
            p.grad=torch.full_like(p, 1.0 if id(p) in actor_ids else 100.0)
        with separate_actor_critic_grad_clip(model.policy, 0.5):
            torch.nn.utils.clip_grad_norm_(model.policy.parameters(), 0.5)
        a_norm=torch.sqrt(sum(p.grad.pow(2).sum() for p in model.policy.parameters() if id(p) in actor_ids)).item()
        c_norm=torch.sqrt(sum(p.grad.pow(2).sum() for p in model.policy.parameters() if id(p) not in actor_ids)).item()
        assert a_norm==pytest.approx(0.5, rel=1e-4)
        assert c_norm==pytest.approx(0.5, rel=1e-4)
    finally:env.close()


def test_terminal_stops_self_heals_cliff_probe_when_ppo_step_is_rejected(config,tmp_path):
    c,env,model=configured(config,tmp_path)
    try:
        c['training']['stability_guard'].update(
            bc_steps=1, imitation_mode='terminal_stops', bc_learning_rate=1e-3, terminal_stops_full_batch=True
        )
        guard=ActorUpdateGuard(model,c,None)
        # Put all stop probes right on the cliff (p_stop barely above p_other).
        with torch.no_grad():
            model.policy.action_net.weight[3:].zero_()
            model.policy.action_net.bias[3:].zero_()
            model.policy.action_net.bias[4]=1e-4
        before=guard.begin(model)
        p_before=guard.probabilities(model.policy)[1][:,guard.stop_index].min().item()
        # Simulate a PPO step that pushes stop probes below argmax across all alphas > 0.
        with torch.no_grad():
            model.policy.action_net.bias[4]=-2.0
        result=guard.finish(model,before)
        assert result['actor_step_fraction']==0.0
        assert result['reference_stop_flips']==0
        assert result['probe_kl']<=.01
        p_after=guard.probabilities(model.policy)[1][:,guard.stop_index].min().item()
        # Margin must have been restored above the cliff so subsequent rounds unfreeze.
        assert p_after > p_before + 1e-4
    finally:env.close()
