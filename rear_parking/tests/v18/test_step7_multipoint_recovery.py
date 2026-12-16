"""Step 7 verification suite: Stage 3-4 Multi-Point & Stall Recovery 3-Seed PPO vs SAC Comparison & Primary Algorithm Selection."""
from __future__ import annotations

import json
from pathlib import Path

from parking_v18.config import DEFAULT_CONFIG_PATH
from parking_v18.datasets.pullout_expert import verify_dataset_split_integrity


def test_step7_benchmark_multipoint_and_recovery_disjointness() -> None:
    bench_path = DEFAULT_CONFIG_PATH.parent / "step7_multipoint_recovery_benchmark.json"
    assert bench_path.exists(), f"Missing Step 7 benchmark: {bench_path}"
    benchmark = json.loads(bench_path.read_text(encoding="utf-8"))

    verify_dataset_split_integrity(benchmark)
    by_stage = benchmark["counts_by_stage_and_split"]
    for sp in ("train", "val", "test"):
        assert by_stage[sp]["basic_stage1_2"] >= 5
        assert by_stage[sp]["multipoint_stage3"] >= 10
        assert by_stage[sp]["recovery_stage4"] >= 2

    # Every Stage 3 record has >= 1 gear shift; every Stage 4 record has a valid Ch. 17.1 recovery_snapshot
    for rec in benchmark["records"]:
        assert rec["feasibility_class"] == "verified_feasible"
        assert len(rec["expert_actions"]) > 0
        if rec["curriculum_stage"] == 3:
            assert rec["metrics"]["num_gear_shifts"] >= 1.0
        elif rec["curriculum_stage"] == 4:
            snap = rec["recovery_snapshot"]
            assert snap is not None
            assert "controller_snapshot" in snap and "action_history" in snap["controller_snapshot"]


def test_step7_report_and_primary_algorithm_selection() -> None:
    rep_path = DEFAULT_CONFIG_PATH.parents[2] / "runs" / "v18_step7_comparison" / "step7_multipoint_recovery_report.json"
    assert rep_path.exists(), f"Missing Step 7 report: {rep_path}"
    rep = json.loads(rep_path.read_text(encoding="utf-8"))

    assert len(rep["seeds"]) >= 3
    assert rep["selected_primary_algorithm"] in ("PPO", "SAC")

    for key, algo in (("ppo_ch20_bc_critic_warmup", "PPO"), ("sac_ch20_replay_preload", "SAC")):
        grp = rep[key]
        assert len(grp["seeds"]) == len(rep["seeds"])
        agg = grp["aggregate_deterministic"]
        assert agg["multipoint_success_rate"]["mean"] > 0.0
        assert agg["recovery_success_rate"]["mean"] > 0.0
        for s in grp["seeds"]:
            assert Path(s["checkpoint_path"]).exists()
            assert Path(s["metadata_path"]).exists()
            meta = json.loads(Path(s["metadata_path"]).read_text(encoding="utf-8"))
            assert meta["algorithm"] == algo

    # Verify Ch. 22 Critic Warm-up logs & ablation recorded
    for ppo_s in rep["ppo_ch20_bc_critic_warmup"]["seeds"]:
        assert len(ppo_s["critic_warmup_logs"]) >= 1
    assert "aggregate_deterministic" in rep["ppo_ch22_no_critic_warmup_ablation"]
