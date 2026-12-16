import copy
import numpy as np
import pytest
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from parking_rl.env import ParkingEnv
from parking_rl.learning import save_bundle, load_policy, TimedPPO
from parking_rl.parallel_residual_policy import install, specification, isolate, ParallelResidualPolicy
from parking_rl.parallel_residual_policy import configure_base_actor_rate


def configured_model(config):
    c = copy.deepcopy(config)
    c['simulation']['action_encoding'] = dict(kind='categorical_commands_v1', steering=[-1., 0., 1.], speed=[-1., 0., 1.])
    c['layout']['bays'][-1].update(parking_style='parallel', width=2.3, depth=6.2)
    c['direct_ppo'] = dict(target_ids=[b['id'] for b in c['layout']['bays']])
    env = DummyVecEnv([lambda: ParkingEnv(c)])
    torch.set_num_threads(1)
    model = PPO('MlpPolicy', env, n_steps=8, batch_size=4, n_epochs=1, learning_rate=3e-5,
                policy_kwargs=dict(net_arch=[16, 16]), seed=8)
    return c, model, env


def observations():
    x = torch.zeros((2, 29)); x[:, 3] = 1.; x[:, 4] = torch.tensor([2.6/6, 2.3/6]); x[:, 5] = torch.tensor([5.1/10, 6.2/10])
    return x


def test_zero_correction_preserves_original_distribution_value_and_actions(config):
    c, model, env = configured_model(config); x = observations()
    try:
        before = model.policy.forward(x, deterministic=True)
        logits = [h.logits.detach().clone() for h in model.policy.get_distribution(x).distribution]
        base = {k: v.clone() for k, v in model.policy.state_dict().items()}
        install(model, c, None)
        for k, v in base.items(): torch.testing.assert_close(model.policy.state_dict()[k], v, rtol=0, atol=0)
        for a, b in zip(before, model.policy.forward(x, deterministic=True)):
            torch.testing.assert_close(a, b, rtol=0, atol=0)
        for a, b in zip(logits, model.policy.get_distribution(x).distribution):
            torch.testing.assert_close(a, b.logits, rtol=0, atol=0)
    finally: env.close()


def test_trained_parallel_head_cannot_change_ordinary_outputs(config):
    c, model, env = configured_model(config); x = observations()
    try:
        ordinary = [h.logits[:1].detach().clone() for h in model.policy.get_distribution(x).distribution]
        install(model, c, None)
        with torch.no_grad():
            model.policy.parallel_head[-1].bias.copy_(torch.arange(6, dtype=torch.float32))
        distribution = model.policy.get_distribution(x)
        for original, head in zip(ordinary, distribution.distribution):
            torch.testing.assert_close(original, head.logits[:1], rtol=0, atol=0)
        assert model.policy.parallel_mask(x).flatten().tolist() == [False, True]
        actions, values, logs = model.policy(x, deterministic=True)
        evaluated = model.policy.evaluate_actions(x, actions)
        torch.testing.assert_close(values, evaluated[0]); torch.testing.assert_close(logs, evaluated[1])
        assert torch.equal(actions, model.policy.get_distribution(x).get_actions(deterministic=True))
    finally: env.close()


def test_optional_docking_branch_preserves_ordinary_approach_and_roundtrips(config,tmp_path):
    c,model,env=configured_model(config)
    x=observations()[:1].repeat(4,1)
    x[0,0]=1./12  # outside the docking region
    x[1,0]=.3/12
    x[2,2]=np.sin(.2);x[2,3]=np.cos(.2)  # needs a larger heading correction
    x[3,4]=2.3/6;x[3,5]=6.2/10  # parallel manoeuvres have their own branch throughout
    try:
        before=[h.logits.detach().clone() for h in model.policy.get_distribution(x).distribution]
        install(model,c,None,docking=True)
        assert model.policy.parallel_mask(x).flatten().tolist()==[False,True,False,True]
        with torch.no_grad():model.policy.parallel_head[-1].bias.copy_(torch.arange(6,dtype=torch.float32))
        after=[h.logits.detach().clone() for h in model.policy.get_distribution(x).distribution]
        for a,b in zip(before,after):torch.testing.assert_close(a[[0,2]],b[[0,2]],rtol=0,atol=0)
        save_bundle(model,c,tmp_path/'bundle')
        loaded,_=load_policy(tmp_path/'bundle',c)
        for a,b in zip(after,loaded.policy.get_distribution(x).distribution):torch.testing.assert_close(a,b.logits,rtol=0,atol=0)
    finally:env.close()


def test_serialized_policy_resumes_existing_ppo_without_config_changes(config, tmp_path):
    c, model, env = configured_model(config); original = copy.deepcopy(c)
    try:
        model.learn(8); old_moments = {name: copy.deepcopy(model.policy.optimizer.state.get(p)) for name, p in model.policy.named_parameters()}
        install(model, c, None)
        for name, p in model.policy.named_parameters():
            if name in old_moments and old_moments[name]:
                for k, v in old_moments[name].items():
                    torch.testing.assert_close(model.policy.optimizer.state[p][k], v, rtol=0, atol=0)
        save_bundle(model, c, tmp_path/'candidate')
        loaded, norm = load_policy(tmp_path/'candidate', c)
        assert norm is None and isinstance(loaded.policy, ParallelResidualPolicy)
        a = model.predict(observations().numpy(), deterministic=True)[0]
        b = loaded.predict(observations().numpy(), deterministic=True)[0]
        np.testing.assert_array_equal(a, b)
        resumed = TimedPPO.load(tmp_path/'candidate/model.zip', env=env)
        resumed.learn(8, reset_num_timesteps=False)
        assert resumed.num_timesteps == 16 and c == original
    finally: env.close()


def test_ambiguous_dimensions_are_rejected_instead_of_changing_ordinary(config):
    c, model, env = configured_model(config)
    try:
        c['layout']['bays'][-1].update(width=2.6, depth=5.1)
        with pytest.raises(ValueError, match='cannot separate'): specification(c, None)
    finally: env.close()


def test_isolated_candidate_keeps_learned_parallel_and_restores_original_ordinary(config, tmp_path):
    c, model, env = configured_model(config); _, reference, refenv = configured_model(config); x = observations()
    try:
        original = [h.logits.detach().clone() for h in reference.policy.get_distribution(x).distribution]
        original_values = reference.policy.predict_values(x).detach().clone()
        install(model, c, None)
        with torch.no_grad():
            for p in model.policy.mlp_extractor.parameters(): p.add_(.05)
            model.policy.parallel_head[-1].bias.copy_(torch.arange(6, dtype=torch.float32))
        parallel = [h.logits.detach().clone() for h in model.policy.get_distribution(x).distribution]
        parallel_values = model.policy.predict_values(x).detach().clone()
        isolate(model, reference)
        heads = model.policy.get_distribution(x).distribution
        for index in range(2):
            torch.testing.assert_close(heads[index].logits[:1], original[index][:1], rtol=0, atol=0)
            torch.testing.assert_close(heads[index].logits[1:], parallel[index][1:], rtol=0, atol=0)
        values = model.policy.predict_values(x)
        torch.testing.assert_close(values[:1], original_values[:1], rtol=0, atol=0)
        torch.testing.assert_close(values[1:], parallel_values[1:], rtol=0, atol=0)
        actions, values2, _ = model.policy(x, deterministic=True)
        torch.testing.assert_close(values, values2, rtol=0, atol=0)
        torch.testing.assert_close(values, model.policy.evaluate_actions(x, actions)[0], rtol=0, atol=0)
        save_bundle(model, c, tmp_path/'isolated')
        loaded, _ = load_policy(tmp_path/'isolated', c)
        np.testing.assert_array_equal(model.predict(x.numpy(), deterministic=True)[0],
                                      loaded.predict(x.numpy(), deterministic=True)[0])
        resumed = TimedPPO.load(tmp_path/'isolated/model.zip', env=env)
        resumed.learn(8)
    finally: env.close(); refenv.close()


def test_parallel_ppo_gradients_do_not_modify_ordinary_actor_or_critic(config):
    c, model, env = configured_model(config); _, reference, refenv = configured_model(config)
    try:
        install(model, c, None); isolate(model, reference)
        for parallel in (True, False):
            model.policy.zero_grad(set_to_none=True)
            x = observations()[1:] if parallel else observations()[:1]
            distribution = model.policy.get_distribution(x)
            loss = -distribution.log_prob(torch.zeros((1, 2), dtype=torch.long)).sum() + model.policy.predict_values(x).sum()
            loss.backward()
            for name, p in model.policy.named_parameters():
                wrong_branch = (not name.startswith('parallel_')) if parallel else name.startswith('parallel_')
                if wrong_branch: assert p.grad is None or not torch.count_nonzero(p.grad)
            active = [p for name, p in model.policy.named_parameters()
                      if name.startswith('parallel_actor.') == parallel and p.grad is not None]
            assert any(torch.count_nonzero(p.grad) for p in active)
    finally: env.close(); refenv.close()


def test_already_split_checkpoint_can_be_refined_without_losing_parallel_learning(config):
    c, model, env = configured_model(config); _, reference, refenv = configured_model(config); x = observations()
    try:
        install(model, c, None); isolate(model, reference)
        with torch.no_grad():
            for p in model.policy.parallel_actor.parameters(): p.add_(.02)
            model.policy.parallel_value_net.bias.add_(3.)
        before = [h.logits.detach().clone() for h in model.policy.get_distribution(x).distribution]
        values = model.policy.predict_values(x).detach().clone()
        isolate(model, reference)
        for old, head in zip(before, model.policy.get_distribution(x).distribution):
            torch.testing.assert_close(old, head.logits, rtol=0., atol=0.)
        torch.testing.assert_close(values, model.policy.predict_values(x), rtol=0., atol=0.)
    finally: env.close(); refenv.close()


def test_approach_rate_scaling_preserves_policy_moments_and_survives_ppo_schedule(config,tmp_path):
    c,model,env=configured_model(config);_,reference,refenv=configured_model(config);x=observations()
    try:
        model.learn(8);install(model,c,None);isolate(model,reference)
        before=[h.probs.detach().clone()for h in model.policy.get_distribution(x).distribution]
        states={p:copy.deepcopy(state)for p,state in model.policy.optimizer.state.items()}
        configure_base_actor_rate(model,.1)
        for a,h in zip(before,model.policy.get_distribution(x).distribution):torch.testing.assert_close(a,h.probs,rtol=0,atol=0)
        for p,state in states.items():
            for name,value in state.items():torch.testing.assert_close(value,model.policy.optimizer.state[p][name],rtol=0,atol=0)
        save_bundle(model,c,tmp_path/'scaled')
        resumed=TimedPPO.load(tmp_path/'scaled/model.zip',env=env)
        resumed.learn(8,reset_num_timesteps=False)
        rates=[g['lr'] for g in resumed.policy.optimizer.param_groups]
        assert rates==pytest.approx([3e-6,3e-5])
        save_bundle(resumed,c,tmp_path/'continued')
        again=TimedPPO.load(tmp_path/'continued/model.zip',env=env)
        again.learn(8,reset_num_timesteps=False)
        assert [g['lr']for g in again.policy.optimizer.param_groups]==pytest.approx(rates)
        again.learning_rate=1.5e-5;again._setup_lr_schedule();again.learn(8,reset_num_timesteps=False)
        assert [g['lr']for g in again.policy.optimizer.param_groups]==pytest.approx([1.5e-6,1.5e-5])
        with pytest.raises(ValueError):configure_base_actor_rate(again,0.)
    finally:env.close();refenv.close()


def test_unclipped_residual_preserves_exact_outputs_on_extreme_inputs_and_isolates_branches(config,tmp_path):
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    from parking_rl.parallel_residual_policy import install_unclipped_residual
    from parking_rl.guarded_ppo import actor_parameters

    c,model,env=configured_model(config);_,reference,refenv=configured_model(config)
    c['training']['freeze_obs_normalization']=True
    venv=VecNormalize(DummyVecEnv([lambda:ParkingEnv(c)]),norm_obs=True,norm_reward=False)
    try:
        venv.obs_rms.mean[:]=0.1
        venv.obs_rms.var[:]=0.0025  # std = 0.05 -> raw=-1 produces norm=-22 (clipped at -10 originally!)
        venv.training=False
        install(model,c,venv);isolate(model,reference)
        configure_base_actor_rate(model,0.5)

        raw_extreme=np.vstack([observations().numpy(), np.full((1, model.observation_space.shape[0]), -0.95, np.float32)])
        raw_extreme[-1, 4:6]=observations().numpy()[0, 4:6]
        old_norm_obs=torch.as_tensor(venv.normalize_obs(raw_extreme.copy()), dtype=torch.float32)
        assert float(old_norm_obs.min()) == pytest.approx(-10.0)
        before_probs=[h.probs.detach().clone() for h in model.policy.get_distribution(old_norm_obs).distribution]
        before_vals=model.policy.predict_values(old_norm_obs).detach().clone()

        install_unclipped_residual(model, venv)
        assert venv.clip_obs == pytest.approx(25000.)
        new_norm_obs=torch.as_tensor(venv.normalize_obs(raw_extreme.copy()), dtype=torch.float32)
        assert float(new_norm_obs.min()) < -15.0  # No longer clipped at -10!

        after_probs=[h.probs.detach().clone() for h in model.policy.get_distribution(new_norm_obs).distribution]
        after_vals=model.policy.predict_values(new_norm_obs).detach().clone()
        for a, b in zip(before_probs, after_probs):
            torch.testing.assert_close(a, b, rtol=0., atol=0.)
        torch.testing.assert_close(before_vals, after_vals, rtol=0., atol=0.)

        # Verify actor_parameters includes both new actor heads and excludes value heads.
        actor_names={n for n,_ in actor_parameters(model.policy)}
        assert any(n.startswith('rear_raw_head.') for n in actor_names)
        assert any(n.startswith('parallel_raw_head.') for n in actor_names)
        assert not any('raw_value' in n for n in actor_names)

        # Verify strict gradient isolation between rear and parallel branches.
        for parallel in (True, False):
            model.policy.zero_grad(set_to_none=True)
            row = new_norm_obs[1:2] if parallel else new_norm_obs[0:1]
            dist = model.policy.get_distribution(row)
            loss = -dist.log_prob(torch.zeros((1, 2), dtype=torch.long)).sum() + model.policy.predict_values(row).sum()
            loss.backward()
            for name, p in model.policy.named_parameters():
                wrong = (not name.startswith('parallel_')) if parallel else name.startswith('parallel_')
                if wrong:
                    assert p.grad is None or not torch.count_nonzero(p.grad)

        save_bundle(model, c, tmp_path/'unclipped', venv)
        reloaded = TimedPPO.load(tmp_path/'unclipped/model.zip', env=env)
        for a, h in zip(before_probs, reloaded.policy.get_distribution(new_norm_obs).distribution):
            torch.testing.assert_close(a, h.probs, rtol=0., atol=0.)
    finally:
        venv.close();env.close();refenv.close()


def test_multi_group_rates_and_approach_logit_scale_preserve_argmax_and_docking(config, tmp_path):
    from stable_baselines3.common.vec_env import VecNormalize
    from parking_rl.parallel_residual_policy import configure_policy_rates, install_unclipped_residual

    c, model, env = configured_model(config); _, reference, refenv = configured_model(config)
    c['training']['freeze_obs_normalization'] = True
    venv = VecNormalize(DummyVecEnv([lambda: ParkingEnv(c)]), norm_obs=True, norm_reward=False)
    try:
        venv.training = False
        model.learn(8)
        install(model, c, venv, docking=True)
        isolate(model, reference)
        install_unclipped_residual(model, venv)
        with torch.no_grad():
            model.policy.rear_raw_head[-1].bias.copy_(torch.linspace(-0.2, 0.2, 6))
            model.policy.parallel_raw_head[-1].bias.copy_(torch.linspace(0.1, -0.1, 6))

        x = observations()[:1].repeat(3, 1)
        x[0, 0] = 2.0 / 12.   # ordinary outside docking
        x[1, 0] = 0.2 / 12.   # ordinary inside docking (<=0.65m, angle 0)
        x[2, 0] = 2.0 / 12.; x[2, 4] = 2.3 / 6; x[2, 5] = 6.2 / 10  # parallel outside docking

        det_before = model.policy.get_distribution(x).get_actions(deterministic=True)
        dock_logits_before = [h.logits[1:2].detach().clone() for h in model.policy.get_distribution(x).distribution]
        app_logits_before = [h.logits[[0, 2]].detach().clone() for h in model.policy.get_distribution(x).distribution]

        configure_policy_rates(model, dict(
            base_actor_lr_scale=0.5,
            parallel_actor_lr_scale=0.75,
            residual_lr_scale=25.0,
            critic_lr_scale=50.0,
            approach_logit_scale=0.6,
            docking_residual_scale=1.0,
        ))
        assert [g['lr'] for g in model.policy.optimizer.param_groups] == pytest.approx([1.5e-5, 2.25e-5, 7.5e-4, 1.5e-3])

        det_after = model.policy.get_distribution(x).get_actions(deterministic=True)
        assert torch.equal(det_before, det_after)

        dist_after = model.policy.get_distribution(x)
        for b_dock, b_app, h in zip(dock_logits_before, app_logits_before, dist_after.distribution):
            torch.testing.assert_close(h.logits[1:2], b_dock, rtol=0., atol=0.)
            centered_before = b_app - b_app.mean(dim=-1, keepdim=True)
            centered_after = h.logits[[0, 2]] - h.logits[[0, 2]].mean(dim=-1, keepdim=True)
            torch.testing.assert_close(centered_after, centered_before * 0.6, rtol=1e-5, atol=1e-5)

        acts, vals, logp = model.policy(x, deterministic=False)
        eval_vals, eval_logp, _ = model.policy.evaluate_actions(x, acts)
        torch.testing.assert_close(vals, eval_vals)
        torch.testing.assert_close(logp, eval_logp)

        save_bundle(model, c, tmp_path / 'multi_rates', venv)
        resumed = TimedPPO.load(tmp_path / 'multi_rates/model.zip', env=env)
        resumed.learning_rate = 1e-5; resumed._setup_lr_schedule()
        resumed.learn(8, reset_num_timesteps=False)
        assert [g['lr'] for g in resumed.policy.optimizer.param_groups] == pytest.approx([5e-6, 7.5e-6, 2.5e-4, 5e-4])
    finally:
        venv.close(); env.close(); refenv.close()
