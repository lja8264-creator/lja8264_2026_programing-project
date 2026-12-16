"""Step 9 verification suite: Ch. 24.5 95% collision bound, Zero-GT MORAI operational runtime, Stage 6 occlusion/noise, & Held-Out Test report."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from parking_v18.config import DEFAULT_CONFIG_PATH, load_v18_config
from parking_v18.envs.core_sim import CoreParkingSimulator
from parking_v18.morai.operational_adapter import (
    MoraiOperationalParkingRuntime,
    Stage6DomainPerturbationConfig,
    Stage6OperationalEstimator,
)
from parking_v18.training.step9_morai_transfer import (
    build_single_stage6_env,
    compute_collision_upper_bound_95,
)


def test_ch24_5_collision_upper_bound_95_formula() -> None:
    # Exact Ch. 24.5 formula for 0 collisions: 1 - 0.05**(1/N)
    for n in (50, 100, 150, 300):
        expected = 1.0 - (0.05 ** (1.0 / n))
        assert abs(compute_collision_upper_bound_95(0, n) - expected) < 1e-12
    assert compute_collision_upper_bound_95(1, 100) > compute_collision_upper_bound_95(0, 100)


def test_stage6_occlusion_and_dropout_observation_validity() -> None:
    cfg = load_v18_config()
    dcfg = Stage6DomainPerturbationConfig(occluded_ray_indices=(19, 20), occluded_ray_visible_m=2.0)
    env = build_single_stage6_env(cfg, domain_cfg=dcfg, seed=123)
    try:
        obs, _ = env.reset(seed=123)
        assert obs.shape == (218,)
        assert np.all(np.isfinite(obs))
        # Center obstacle rays: [39:87], center ray validity: [87:135]
        center_rays = obs[39:87]
        center_val = obs[87:135]
        assert float(center_val[19]) == 0.0 or float(center_rays[19]) <= (2.0 / 6.0 + 1e-5)
    finally:
        env.close()


def test_zero_gt_morai_operational_runtime_timeout_and_hold() -> None:
    cfg = load_v18_config()
    plant = CoreParkingSimulator(cfg)
    bay = plant.layout.get_bay("bay_15")
    goal_st = bay.goal_vehicle_state(plant.vehicle_params)
    plant.reset("bay_15", goal_st)

    runtime = MoraiOperationalParkingRuntime(
        policy_predict_fn=lambda _obs, _det: np.array([0.0, 0.0], dtype=np.float32),
        cfg=cfg,
    )
    runtime.reset_mission("bay_15", initial_state=plant.state)
    est_fn = Stage6OperationalEstimator(
        domain_cfg=Stage6DomainPerturbationConfig(pos_noise_std_m=0.002, heading_noise_std_deg=0.05),
        seed=42,
    )
    est_fn.bind_simulator(plant)

    last_wire = None
    for _ in range(15):
        est = est_fn(plant.state, bay, plant.vehicle_params)
        runtime.step_policy_10hz(est, engaged_gear=plant.state.engaged_gear)
        for _ in range(10):
            last_wire = runtime.step_control_100hz(est, plant.state, mutate_state_in_place=True)
            if last_wire.operational_status == "COMPLETED_REPORTED":
                break
        if last_wire is not None and last_wire.operational_status == "COMPLETED_REPORTED":
            break

    assert last_wire is not None
    assert last_wire.operational_status == "COMPLETED_REPORTED"
    assert last_wire.wire_gear == runtime.wire_cfg.wire_gear_park
    assert last_wire.brake_norm == 1.0


def test_step9_morai_transfer_3seed_report_and_held_out_test() -> None:
    rep_path = DEFAULT_CONFIG_PATH.parents[2] / "runs" / "v18_step9_morai_transfer" / "step9_morai_transfer_report.json"
    assert rep_path.exists(), f"Missing Step 9 report: {rep_path}"
    rep = json.loads(rep_path.read_text(encoding="utf-8"))

    assert len(rep["seeds_detail"]) >= 3
    assert "nominal_upper_bound_95" in rep["pooled_3seed_collision_confidence_95_ch24_5"]
    assert "stage6_upper_bound_95" in rep["pooled_3seed_collision_confidence_95_ch24_5"]

    assert rep["held_out_test_stage6_aggregate"]["overall_success_rate"]["mean"] > 0.50
    assert rep["stage6_val_post_adaptation_aggregate"]["overall_success_rate"]["mean"] > (
        rep["stage6_val_pre_adaptation_aggregate"]["overall_success_rate"]["mean"]
    )

    for item in rep["seeds_detail"]:
        assert Path(item["checkpoint_path"]).exists()
        assert Path(item["metadata_path"]).exists()
        assert (
            item["stage6_val_post_adaptation"]["overall_success_rate"]
            >= item["stage6_val_pre_adaptation"]["overall_success_rate"]
        )
        assert item["held_out_test_stage6_deterministic"]["collision_or_intrusion_rate"] <= 0.05
        assert item["morai_operational_runtime_verification"]["episodes_tested"] >= 1
