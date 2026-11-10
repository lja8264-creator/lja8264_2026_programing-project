from pathlib import Path
import numpy as np
import torch
from parking_rl.env import load_config
from parking_rl.learning import load_policy
from parking_rl.stall_demonstrations import recalibrate_norm


def test_local_norm_affine_conversion_preserves_policy_and_critic_before_training():
    source=Path('rear_parking/runs/parking_recovery_fit_20261110_02/model')
    config=load_config(source/'config.yaml')
    model,norm=load_policy(source,config)
    try:
        data=np.load('rear_parking/runs/morai_stall_history_20261110_01/dataset/train.npz')
        observations=data['observations'].copy();data.close()
        old_z=(observations-norm.obs_rms.mean)/np.sqrt(norm.obs_rms.var+norm.epsilon)
        selected=observations[(np.abs(old_z)<9.).all(1)][:64]
        assert len(selected)>10
        x=torch.as_tensor(norm.normalize_obs(selected))
        with torch.no_grad():
            action=model.policy._predict(x,deterministic=True).clone()
            value=model.policy.predict_values(x).clone()
        recalibrate_norm(model,norm,observations)
        assert norm.obs_rms.count==len(observations)+.0001
        assert not norm.training
        x=torch.as_tensor(norm.normalize_obs(selected))
        with torch.no_grad():
            np.testing.assert_allclose(model.policy._predict(x,deterministic=True),action,atol=2e-6)
            np.testing.assert_allclose(model.policy.predict_values(x),value,atol=2e-5)
    finally:
        norm.close()


def test_changed_constant_feature_is_relearned_without_unbounded_affine_shift():
    source=Path('rear_parking/deployments/morai_coupled_current_v2_20261110/policy')
    config=load_config(source/'config.yaml');model,norm=load_policy(source,config)
    try:
        with np.load('rear_parking/runs/coupled_current_20261110_01/dataset/train.npz') as data:
            observations=data['observations'][:256].copy()
        observations[:,4]=.6  # a different constant slot width, not zero padding
        reset=recalibrate_norm(model,norm,observations)
        assert 4 in reset
        assert torch.count_nonzero(model.policy.mlp_extractor.policy_net[0].weight[:,4])==0
        with torch.no_grad():
            action=model.policy._predict(torch.as_tensor(norm.normalize_obs(observations)),deterministic=True)
        assert torch.isfinite(action).all()
        assert torch.isfinite(model.policy.mlp_extractor.policy_net[0].bias).all()
    finally:norm.close()
