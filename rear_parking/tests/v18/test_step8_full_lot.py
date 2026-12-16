"""Step 8 verification suite: Full 17-bay lot dataset integrity, 5-bucket adaptive curriculum, & 3-seed unified policy."""
from __future__ import annotations

import json
from pathlib import Path

from parking_v18.config import DEFAULT_CONFIG_PATH
from parking_v18.datasets.pullout_expert import verify_dataset_split_integrity


def test_step8_full_lot_dataset_all_17_bays_and_disjointness() -> None:
    ds_path = DEFAULT_CONFIG_PATH.parent / "step8_full_lot_dataset.json"
    assert ds_path.exists(), f"Missing Step 8 dataset: {ds_path}"
    ds = json.loads(ds_path.read_text(encoding="utf-8"))

    verify_dataset_split_integrity(ds)
    for sp in ("train", "val", "test"):
        assert len(ds["bays_covered_by_split"][sp]) == 17
        assert ds["counts_by_stage_and_split"][sp]["basic_stage1_2"] >= 17
        assert ds["counts_by_stage_and_split"][sp]["multipoint_stage3"] >= 10
        assert ds["counts_by_stage_and_split"][sp]["recovery_stage4"] >= 2


def test_step8_full_lot_3seed_report_and_checkpoints() -> None:
    rep_path = DEFAULT_CONFIG_PATH.parents[2] / "runs" / "v18_step8_full_lot" / "step8_full_lot_report.json"
    assert rep_path.exists(), f"Missing Step 8 report: {rep_path}"
    rep = json.loads(rep_path.read_text(encoding="utf-8"))

    assert rep["primary_algorithm"] in ("PPO", "SAC")
    assert len(rep["seeds_detail"]) >= 3
    agg = rep["aggregate_deterministic"]
    assert agg["overall_success_rate"]["mean"] > 0.50
    assert agg["perpendicular_success_rate"]["mean"] > 0.50
    assert agg["angled_success_rate"]["mean"] > 0.50
    assert agg["multipoint_success_rate"]["mean"] > 0.0
    assert agg["recovery_success_rate"]["mean"] > 0.0

    for item in rep["seeds_detail"]:
        ckpt = Path(item["checkpoint_path"])
        meta = Path(item["metadata_path"])
        assert ckpt.exists()
        assert meta.exists()
        assert len(item["val_deterministic"]["per_bay_success_rates"]) == 17
