import copy
import hashlib
import json
from types import SimpleNamespace
import numpy as np
import pytest
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from parking_rl.env import ParkingEnv
from parking_rl.learning import fingerprint, TimedPPO
from parking_rl.parallel_residual_policy import install, isolate
from parking_rl.task_rehearsal import TaskRehearsal
from parking_rl.angled_maneuver_demos import correction_evidence


@pytest.fixture
def rehearsal(config, tmp_path):
    c = copy.deepcopy(config)
    c['simulation']['action_encoding'] = dict(kind='categorical_commands_v1', steering=[-1., 0., 1.], speed=[-1., 0., 1.])
    c['layout']['bays'][0]['id'] = 'angled_01'
    c['layout']['bays'][-1].update(id='p1', parking_style='parallel', width=2.3, depth=6.2)
    c['direct_ppo'] = dict(target_ids=[b['id'] for b in c['layout']['bays']])
    env = DummyVecEnv([lambda: ParkingEnv(c)])
    torch.set_num_threads(1)
    model = PPO('MlpPolicy', env, n_steps=8, batch_size=4, n_epochs=1, learning_rate=3e-5,
                policy_kwargs=dict(net_arch=[16, 16]), seed=8)
    install(model, c, None); isolate(model, model)
    width = len(fingerprint(c)['names']); x = np.zeros((8, width), np.float32)
    x[:, 3] = 1.; x[:, 4:6] = [2.6/6, 5.1/10]
    guard = tmp_path/'guard.npz'; np.savez(guard, observations=x)
    digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    rules = {}
    for task in ('parallel', 'angled'):
        directory = tmp_path/task; directory.mkdir(); raw = x.copy()
        if task == 'parallel': raw[:, 4:6] = [2.3/6, 6.2/10]
        path = directory/'train.npz'
        np.savez(path, observations=raw, actions=np.ones((8, 2), np.int64),
                 sampling_weights=np.ones(8), episode_ids=np.zeros(8, np.int64))
        row = dict(split='train', target_id='p1' if task == 'parallel' else 'angled_01',
                   accepted=True, reason='success', line_crossings=0, planner_only_success=False,
                   corrective_motion_verified=True, npz_episode_id=0)
        (directory/'dataset.json').write_text(json.dumps(dict(preprocessing=fingerprint(c), episodes=[row],
                  splits=dict(train=dict(sha256=digest(path))))))
        rules[task] = dict(dataset=str(directory), sha256=digest(path), steps=2, batch_size=4, coefficient=.25)
        if task == 'angled': rules[task].update(preserve_dataset=str(guard), preserve_sha256=digest(guard), preserve_coefficient=2.)
    c['training']['task_rehearsal'] = rules
    model.set_logger(SimpleNamespace(record=lambda *args: None))
    try: yield c, model, env
    finally: env.close()


@pytest.mark.parametrize('task', ['parallel', 'angled'])
def test_replay_updates_only_requested_actor_even_with_existing_adam_momentum(rehearsal, task):
    c, model, _ = rehearsal
    # Nonzero momentum on every parameter exposes accidental cross-branch steps.
    for p in model.policy.parameters(): p.grad = torch.ones_like(p)
    model.policy.optimizer.step(); model.policy.optimizer.zero_grad(set_to_none=True)
    before = {k: p.detach().clone() for k, p in model.policy.named_parameters()}
    c['training']['task_rehearsal'] = {task: c['training']['task_rehearsal'][task]}
    rng = torch.get_rng_state().clone()
    replay = TaskRehearsal(c, None, model.policy, 123)
    replay.apply(model)
    assert torch.equal(torch.get_rng_state(), rng)
    active = ('parallel_actor.', 'parallel_action_net.', 'parallel_head.') if task == 'parallel' else ('mlp_extractor.policy_net.', 'action_net.')
    changed = []
    for name, parameter in model.policy.named_parameters():
        if name.startswith(active): changed.append(not torch.equal(before[name], parameter))
        else: torch.testing.assert_close(before[name], parameter, rtol=0, atol=0)
    assert any(changed)
    assert replay.statistics[task]['updates'] == 2 and replay.statistics[task]['samples'] == 8
    assert np.isfinite(replay.statistics[task]['loss'])


@pytest.mark.parametrize('fault,match', [('hash','hash differs'), ('schema','schema differs'),
    ('unfinished','completed'), ('uncorrected','reverse-forward-reverse'), ('routing','wrong actor')])
def test_invalid_or_misrouted_expert_labels_are_rejected(rehearsal, fault, match):
    c, model, _ = rehearsal; rule = c['training']['task_rehearsal']['angled']
    path = __import__('pathlib').Path(rule['dataset'])/'dataset.json'; desc = json.loads(path.read_text())
    if fault == 'hash': rule['sha256'] = 'bad'
    if fault == 'schema': desc['preprocessing'] = {}
    if fault == 'unfinished': desc['episodes'][0]['reason'] = 'timeout'
    if fault == 'uncorrected': desc['episodes'][0]['corrective_motion_verified'] = False
    if fault == 'routing':
        file = path.parent/'train.npz'
        with np.load(file) as data: arrays = {k: data[k].copy() for k in data.files}
        arrays['observations'][:, 4:6] = [2.3/6, 6.2/10]; np.savez(file, **arrays)
        rule['sha256'] = desc['splits']['train']['sha256'] = hashlib.sha256(file.read_bytes()).hexdigest()
    path.write_text(json.dumps(desc))
    with pytest.raises(ValueError, match=match): TaskRehearsal(c, None, model.policy)


def test_save_reload_excludes_replay_arrays_but_reconfigures_hooks(rehearsal, tmp_path):
    c, model, env = rehearsal
    # Use the actual TimedPPO serialization path and its default-off hook.
    model.save(tmp_path/'model')
    loaded = TimedPPO.load(tmp_path/'model.zip', env=env)
    loaded.configure_task_rehearsal(c, None)
    loaded.set_logger(SimpleNamespace(record=lambda *args: None))
    loaded._task_rehearsal.apply(loaded); loaded.save(tmp_path/'replayed')
    restored = TimedPPO.load(tmp_path/'replayed.zip', env=env)
    assert not hasattr(restored, '_task_rehearsal')
    restored.configure_task_rehearsal(c, None)
    assert set(restored._task_rehearsal.tasks) == {'parallel', 'angled'}
    c['training'].pop('task_rehearsal'); restored.configure_task_rehearsal(c, None)
    assert restored._task_rehearsal is None


def test_correction_evidence_requires_physical_rfr_and_improved_forward_alignment():
    initial = dict(x=1., y=.1, yaw=.1, speed=0.)
    states = [dict(x=.7, y=.1, yaw=.1, speed=-.15),
              dict(x=.9, y=.06, yaw=.06, speed=.15),
              dict(x=.5, y=.06, yaw=.06, speed=-.15)]
    assert correction_evidence(initial, states, np.zeros(3))[0]
    assert not correction_evidence(initial, [dict(initial, speed=s) for s in [-.15,.15,-.15]], np.zeros(3))[0]
    states[1].update(y=.14, yaw=.14)
    assert not correction_evidence(initial, states, np.zeros(3))[0]
