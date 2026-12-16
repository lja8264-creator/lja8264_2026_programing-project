import copy
import json
from pathlib import Path

import pytest

from parking_rl.env import load_config, ParkingEnv
from parking_rl.learning import evaluate
from parking_rl.stall_recovery import RecoveryEnv, make_bank, key


@pytest.fixture
def recorded():
    return json.loads(Path('rear_parking/reports/stalled_model_comparison/near_v5.json').read_text())


def test_training_and_evaluation_use_declared_execution_dynamics(recorded):
    config = copy.deepcopy(recorded['config'])
    config['simulation']['horizon'] = 1.
    options = recorded['options']
    env = RecoveryEnv(config)
    try:
        env.reset(options=options)
        assert env.actuator.c['speed_deadband_mps'] == .01
        assert env.c['speed_deadband_mps'] == .05
        assert env._motion_outside(None, 0.) is False
    finally:
        env.close()
    result = evaluate(None, config, [dict(name='measured',stage=3,seed=1,options=options)],
                      env_factory=RecoveryEnv)
    assert result['episodes'][0]['reason'] == 'timeout'
    assert result['episodes'][0]['elapsed'] == pytest.approx(1.)


def test_reset_banks_are_reproducible_separate_and_not_already_successful(recorded):
    config = recorded['config']
    a = make_bank(config, recorded['options'], 121, 8)
    b = make_bank(config, recorded['options'], 122, 8)
    assert a == make_bank(config, recorded['options'], 121, 8)
    assert not {key(row) for row in a} & {key(row) for row in b}
    env = RecoveryEnv(config)
    try:
        for row in a+b:
            env.reset(options=row)
            assert not env.success_geometry()
            assert not env._collision()
            assert not env._outside()
    finally:
        env.close()


def test_default_training_actuator_is_unchanged(recorded):
    env = ParkingEnv(load_config('rear_parking/configs/ppo_map_catalog_v4/config.yaml'))
    try:
        env.reset(options=env.config['direct_ppo']['training_starts'][0])
        assert env.actuator.c['speed_deadband_mps'] == .05
    finally:
        env.close()


def test_training_callback_evaluates_with_same_environment_factory(config, tmp_path):
    from parking_rl.learning import train
    created = []

    def factory(c, **kwargs):
        env = ParkingEnv(c, **kwargs)
        created.append(env)
        return env

    config['simulation']['horizon'] = .5
    config['training'].update(n_steps=8, batch_size=8, n_epochs=1, num_envs=1,
                              eval_every=8, checkpoint_every=8, eval_episodes=1,
                              curriculum=False)
    manifest = Path('rear_parking/configs/validation.json')
    result = train(config, tmp_path/'training', 8, manifest, env_factory=factory)
    assert result['environment_steps'] == 8
    assert len(created) >= 2  # training plus independent callback evaluation
    assert result['evaluations']


def test_correlated_exploration_preserves_frozen_mean_and_normalization(tmp_path):
    import numpy as np
    import torch
    from parking_rl.learning import load_policy
    from parking_rl.stall_recovery import build
    release = Path('rear_parking/deployments/morai_ppo_v9_creep_20261110/policies/previous_61')
    directory = build(release/'policy', release/'runtime.yaml',
        'rear_parking/reports/stalled_model_comparison/near_v5.json', tmp_path/'branch', workers=1)
    config = load_config(directory/'config.yaml')
    old, old_norm = load_policy(release/'policy', config)
    new, new_norm = load_policy(directory/'warm_start', config)
    env = RecoveryEnv(config)
    try:
        assert new.use_sde and new.sde_sample_freq == 8
        assert new.num_timesteps == old.num_timesteps
        np.testing.assert_array_equal(old_norm.obs_rms.mean, new_norm.obs_rms.mean)
        assert old_norm.obs_rms.count == new_norm.obs_rms.count
        observed, _ = env.reset(options=config['direct_ppo']['training_starts'][-1])
        tensor = torch.as_tensor(new_norm.normalize_obs(observed))[None]
        with torch.no_grad():
            np.testing.assert_allclose(old.policy._predict(tensor,deterministic=True).numpy(),
                                       new.policy._predict(tensor,deterministic=True).numpy(), atol=1e-6)
            new.policy.reset_noise()
            np.testing.assert_array_equal(new.policy._predict(tensor).numpy(), new.policy._predict(tensor).numpy())
    finally:
        old_norm.close();new_norm.close();env.close()
