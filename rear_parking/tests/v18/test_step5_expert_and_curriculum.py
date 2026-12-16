"""Step 5 verification suite: Multi-mode pull-out poses, forward-replayed expert dataset, trajectory-unit split, recovery snapshots, and curriculum sampler."""
from __future__ import annotations

import copy
from pathlib import Path

import numpy as np
import pytest

from parking_v18.config import DEFAULT_CONFIG_PATH, load_v18_config
from parking_v18.curriculum import BUCKET_KEYS, CurriculumSampler
from parking_v18.datasets import (
    PULLOUT_TYPES,
    InitialPoseRecord,
    build_step5_expert_dataset,
    collect_expert_transitions,
    verify_dataset_split_integrity,
)
from parking_v18.geometry import ParkingLotLayout


def test_step5_generate_and_verify_expert_dataset_across_all_17_rear_bays() -> None:
    """Step 5 Pass Criteria 1-5: 6 pull-out modes, forward replay verification across all 17 rear bays, recovery snapshots, and zero split leakage."""
    cfg = load_v18_config()
    lot = ParkingLotLayout.load(cfg)
    out_path = DEFAULT_CONFIG_PATH.parent / "expert_dataset_v18.json"

    dataset = build_step5_expert_dataset(cfg=cfg, layout=lot, save_path=out_path)
    assert out_path.exists()

    # 1) Every single one of the 17 selectable rear bays MUST have >= 1 verified collision-free/intrusion-free path!
    rear_ids = [b.id for b in lot.selectable_rear_bays()]
    assert len(rear_ids) == 17
    per_bay = dataset["per_bay_verification_status"]
    for bid in rear_ids:
        assert bid in per_bay
        assert per_bay[bid]["verified_feasible"] >= 1, f"Bay {bid} has 0 verified expert trajectories!"

    # 2) All 6 Section 15 pull-out types must have verified expert trajectories
    by_type = dataset["counts_by_pullout_type"]
    for pt in PULLOUT_TYPES:
        assert by_type[pt] >= 1, f"Pull-out type {pt} has 0 verified records!"

    # 3) Multi-point trajectories (num_gear_shifts >= 1), recovery snapshots, and impossible bays recorded
    recs = [InitialPoseRecord.from_dict(r) for r in dataset["records"]]
    verified_recs = [r for r in recs if r.feasibility_class == "verified_feasible"]
    impossible_recs = [r for r in recs if r.feasibility_class == "verified_impossible"]
    multipoint_recs = [r for r in verified_recs if r.metrics.get("num_gear_shifts", 0.0) >= 1.0]
    recovery_recs = [r for r in verified_recs if r.recovery_snapshot is not None]

    assert len(verified_recs) >= 60
    assert len(impossible_recs) == 7
    assert len(multipoint_recs) >= 10
    assert len(recovery_recs) >= 4

    # Diverse initial distances and heading offsets verified
    init_dists = [r.metrics["initial_distance_m"] for r in verified_recs]
    init_heads = [r.metrics["initial_heading_diff_deg"] for r in verified_recs]
    assert max(init_dists) - min(init_dists) > 1.5
    assert max(init_heads) > 20.0

    # 4) Train / Val / Test split strictly disjoint by pullout_trajectory_id & mirrored pose
    for sp in ("train", "val", "test"):
        assert dataset["counts_by_split"][sp] >= 3
    verify_dataset_split_integrity(dataset)

    # Injecting a Y-mirrored duplicate across train and test MUST raise ValueError!
    tampered = copy.deepcopy(dataset)
    train_sample = next(r for r in tampered["records"] if r["split"] == "train")
    leaked = copy.deepcopy(train_sample)
    leaked["record_id"] = "leaked_mirror_9999"
    leaked["pullout_trajectory_id"] = "leaked_unique_traj_id"
    leaked["split"] = "test"
    leaked["initial_state"]["y"] = -float(leaked["initial_state"]["y"])
    leaked["initial_state"]["theta"] = -float(leaked["initial_state"]["theta"])
    tampered["records"].append(leaked)
    with pytest.raises(ValueError, match="Pose/mirror overlap"):
        verify_dataset_split_integrity(tampered)

    # 5) Roll out val + recovery episodes through full ParkingV18Env to verify 100% transition integrity
    trans = collect_expert_transitions(dataset, split="val", max_episodes=6, cfg=cfg)
    assert trans["obs"].ndim == 2 and trans["obs"].shape[1] == 218
    assert trans["actions"].shape == (len(trans["obs"]), 2)
    assert np.all(np.isfinite(trans["obs"]))
    assert np.sum(trans["terminated"]) == min(6, dataset["counts_by_split"]["val"])


def test_step5_curriculum_mixed_sampling_redistribution_promotion_and_regression_boost() -> None:
    """Section 16.1 & 16.2: Verify 20/35/20/15/10% weights, empty-bucket redistribution, 95%/90% promotion, and 5%p drop boost."""
    cfg = load_v18_config()
    dataset_path = DEFAULT_CONFIG_PATH.parent / "expert_dataset_v18.json"
    if dataset_path.exists():
        import json
        dataset = json.loads(dataset_path.read_text(encoding="utf-8"))
    else:
        dataset = build_step5_expert_dataset(cfg=cfg)

    train_recs = [
        InitialPoseRecord.from_dict(r)
        for r in dataset["records"]
        if r["split"] in ("train", "val") and r["feasibility_class"] == "verified_feasible"
    ]

    # 1) Stage 1: easy_learned bucket is empty -> its 20% redistributes proportionally so sum(probs) == 1.0!
    sampler = CurriculumSampler(train_recs, cfg=cfg, initial_stage=1, window_size=50)
    p_s1 = sampler.effective_bucket_probabilities()
    assert p_s1["easy_learned"] == 0.0
    assert sum(p_s1.values()) == pytest.approx(1.0, abs=1e-9)

    # 2) Stage 1 promotion requires >= 95% (94% does NOT promote, 96% DOES promote to Stage 2!)
    for i in range(50):
        sampler.record_outcome(stage=1, is_success=(i < 47))  # 47/50 = 94%
    assert sampler.maybe_promote_stage(min_samples=50) is False
    assert sampler.current_stage == 1

    for _ in range(48):
        sampler.record_outcome(stage=1, is_success=True)  # pushes old 3 failures out -> >= 96%
    assert sampler.maybe_promote_stage(min_samples=50) is True
    assert sampler.current_stage == 2

    # 3) At Stage 2, all 5 buckets are populated -> verify exact 20 / 35 / 20 / 15 / 10% weights!
    p_s2 = sampler.effective_bucket_probabilities()
    assert p_s2["easy_learned"] == pytest.approx(0.20, abs=1e-6)
    assert p_s2["current_focus"] == pytest.approx(0.35, abs=1e-6)
    assert p_s2["next_harder"] == pytest.approx(0.20, abs=1e-6)
    assert p_s2["verified_recovery"] == pytest.approx(0.15, abs=1e-6)
    assert p_s2["handover_region"] == pytest.approx(0.10, abs=1e-6)

    # 4) Simulate >= 5%p drop in Stage 1 (96% -> 86%) -> easy_learned probability MUST increase!
    for i in range(50):
        sampler.record_outcome(stage=1, is_success=(i < 43))  # 43/50 = 86% (10%p drop from 96% peak!)
    p_reg = sampler.effective_bucket_probabilities()
    assert p_reg["easy_learned"] > p_s2["easy_learned"] + 0.08
    assert sum(p_reg.values()) == pytest.approx(1.0, abs=1e-9)

    # Verify sampling runs cleanly
    rng = np.random.default_rng(123)
    for _ in range(50):
        rec = sampler.sample_record(rng)
        assert rec.feasibility_class == "verified_feasible"
