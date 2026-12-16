"""Step 5.5 verification suite: Environment Integrity Gate (Checks A-I), Critic Warm-up, and Reproducibility Metadata."""
from __future__ import annotations

import json
from pathlib import Path

import pytest
import torch

from parking_v18.config import load_v18_config
from parking_v18.training import (
    create_ppo_model,
    create_sac_model,
    make_parking_vec_env,
    run_full_step5_5_integrity_gate,
    run_ppo_critic_warmup,
)


def test_step5_5_full_integrity_gate_and_3seed_single_pose_ppo() -> None:
    """Execute all 9 mandatory Step 5.5 checks (A-I) including 1,000 random episodes and 3-seed single-pose PPO."""
    cfg = load_v18_config()
    out_dir = Path("/home/a/morai_ws/rear_parking/runs/v18_step5_5_gate")

    report = run_full_step5_5_integrity_gate(
        output_dir=out_dir,
        seeds=(101, 202, 303),
        random_baseline_episodes=1000,
        max_timesteps_per_seed=1_000_000,
        cfg=cfg,
    )

    assert report["check_A_expert_replay"]["passed"] is True
    assert report["check_B_reward_sum"]["passed"] is True
    assert report["check_C_pbrs_telescoping"]["passed"] is True
    assert report["check_D_obs_schema"]["passed"] is True
    assert report["check_E_sb3_vecenv_termination"]["passed"] is True
    assert report["check_F_mirror_symmetry"]["passed"] is True
    assert report["check_G_random_policy_1000_baseline"]["num_episodes"] == 1000
    assert report["check_H_single_pose_ppo_3seeds"]["passed"] is True
    assert report["gate_passed"] is True

    # Verify saved checkpoint & Section 26.1 metadata files exist for all 3 seeds
    for sr in report["check_H_single_pose_ppo_3seeds"]["seeds"]:
        assert sr["deterministic_single_pose_success"] is True
        assert sr["within_1m_budget"] is True
        assert Path(sr["checkpoint_path"]).exists()
        meta = json.loads(Path(sr["metadata_path"]).read_text(encoding="utf-8"))
        assert meta["spec_version"] == "1.8"
        assert meta["env_version"] == cfg["meta"]["env_version"]
        assert meta["obs_schema_version"] == cfg["meta"]["obs_schema_version"]
        assert meta["reward_version"] == cfg["meta"]["reward_version"]
        assert "stable_baselines3" in meta["library_versions"]


def test_step5_5_ppo_critic_warmup_and_sac_factory_invariants() -> None:
    """Section 18 & 22: Verify PPO Critic Warm-up freezes Actor weights cleanly, and SAC baseline instantiates with shared gamma."""
    cfg = load_v18_config()
    cfg["training"]["ppo"]["n_steps"] = 32
    vec_env = make_parking_vec_env(cfg=cfg, num_envs=2, seed=42, use_subproc=False)

    ppo = create_ppo_model(vec_env, cfg=cfg, seed=42)
    actor_before = [p.detach().clone() for p in ppo.policy.action_net.parameters()]
    critic_before = [p.detach().clone() for p in ppo.policy.value_net.parameters()]

    logs = run_ppo_critic_warmup(ppo, warmup_rollout_updates=2)
    assert len(logs) == 2

    actor_after = [p.detach().clone() for p in ppo.policy.action_net.parameters()]
    critic_after = [p.detach().clone() for p in ppo.policy.value_net.parameters()]

    # Actor weights MUST remain strictly unchanged during Critic Warm-up, while Critic weights update!
    for pb, pa in zip(actor_before, actor_after):
        assert torch.allclose(pb, pa, atol=0.0)
    assert any(not torch.allclose(cb, ca) for cb, ca in zip(critic_before, critic_after))
    # Verify Actor is unfrozen afterwards
    assert all(p.requires_grad for p in ppo.policy.action_net.parameters())

    # Verify SAC baseline instantiation & shared gamma
    sac = create_sac_model(vec_env, cfg=cfg, seed=42)
    assert sac.gamma == pytest.approx(0.999, abs=1e-12)
    assert sac.gradient_steps == -1
    vec_env.close()
