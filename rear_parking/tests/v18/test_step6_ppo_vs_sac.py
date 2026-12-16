"""Step 6 verification suite: Pre-fixed Stage 1-2 benchmark integrity & 3-seed PPO vs SAC baseline comparison."""
from __future__ import annotations

import json
from pathlib import Path

from parking_v18.config import DEFAULT_CONFIG_PATH
from parking_v18.datasets.pullout_expert import verify_dataset_split_integrity


def test_step6_benchmark_disjointness_and_difficulty_bounds() -> None:
    bench_path = DEFAULT_CONFIG_PATH.parent / "step6_stage1_2_benchmark.json"
    assert bench_path.exists(), f"Missing Step 6 benchmark file: {bench_path}"
    benchmark = json.loads(bench_path.read_text(encoding="utf-8"))

    # Trajectory-disjoint split & 17 rear bays
    verify_dataset_split_integrity(benchmark)
    assert benchmark["counts_by_split"] == {"train": 68, "val": 34, "test": 17}
    assert benchmark["difficulty_criteria"]["target_bays_count"] == 17
    assert benchmark["difficulty_criteria"]["max_gear_shifts"] == 0

    bays_by_split = {sp: set() for sp in ("train", "val", "test")}
    for rec in benchmark["records"]:
        assert rec["feasibility_class"] == "verified_feasible"
        assert len(rec["expert_actions"]) > 0
        assert rec["metrics"]["num_gear_shifts"] == 0
        assert rec["curriculum_stage"] in (1, 2)
        bays_by_split[rec["split"]].add(rec["target_bay_id"])

    for sp in ("train", "val", "test"):
        assert len(bays_by_split[sp]) == 17


def test_step6_ppo_vs_sac_3seed_report_and_checkpoints() -> None:
    report_path = DEFAULT_CONFIG_PATH.parents[2] / "runs" / "v18_step6_comparison" / "step6_ppo_vs_sac_report.json"
    assert report_path.exists(), f"Missing Step 6 comparison report: {report_path}"
    report = json.loads(report_path.read_text(encoding="utf-8"))

    assert len(report["seeds"]) >= 3
    assert report["saturation_check"]["comparison_valid"] is True
    assert report["saturation_check"]["both_near_zero"] is False
    assert report["saturation_check"]["both_near_hundred"] is False

    for group_key, expected_algo in (
        ("sac_equal_steps", "SAC"),
        ("ppo_equal_steps", "PPO"),
        ("ppo_matched_wallclock", "PPO"),
    ):
        grp = report[group_key]
        assert len(grp["seeds"]) == len(report["seeds"])
        agg = grp["aggregate_deterministic"]
        for metric_key in (
            "success_rate",
            "perpendicular_success_rate",
            "angled_success_rate",
            "min_bay_success_rate",
            "collision_or_intrusion_rate",
            "other_bay_intrusion_rate",
            "timeout_rate",
            "policy_stall_rate",
        ):
            assert metric_key in agg
            assert len(agg[metric_key]["per_seed"]) == len(report["seeds"])

        for seed_item in grp["seeds"]:
            ckpt = Path(seed_item["checkpoint_path"])
            meta = Path(seed_item["metadata_path"])
            assert ckpt.exists(), f"Missing checkpoint: {ckpt}"
            assert meta.exists(), f"Missing metadata: {meta}"
            meta_obj = json.loads(meta.read_text(encoding="utf-8"))
            assert meta_obj["algorithm"] == expected_algo
            assert meta_obj["seed"] == seed_item["seed"]
            assert meta_obj["obs_schema_version"] == "v18_obs_218_plus_3Lq"
            assert meta_obj["algorithm_config"]["use_vec_normalize_obs"] is False

    # SAC UTD recorded & verified (~1.0 in SB3 2.7.1 with num_envs=8, gradient_steps=-1)
    for sac_seed in report["sac_equal_steps"]["seeds"]:
        assert abs(float(sac_seed["measured_utd"]) - 1.0) <= 0.05

    # Equal-steps budget matches between SAC and PPO equal-steps
    sac_steps = [s["timesteps"] for s in report["sac_equal_steps"]["seeds"]]
    ppo_eq_steps = [s["timesteps"] for s in report["ppo_equal_steps"]["seeds"]]
    assert sac_steps == ppo_eq_steps

    # Equal-wall-clock PPO trained for at least SAC's mean wall-clock (within 1 rollout tolerance)
    sac_wall = float(report["sac_mean_wallclock_s"])
    for ppo_wc in report["ppo_matched_wallclock"]["seeds"]:
        assert float(ppo_wc["train_wall_s"]) >= sac_wall - 10.0
