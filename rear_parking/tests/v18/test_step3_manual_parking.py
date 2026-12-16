"""Step 3 numerical verification suite: Manual Parking, PARKING_COMPLETED_HOLD, and Bay Feasibility (v1.8 Sections 11-14 & 25 Step 3)."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from parking_v18.config import DEFAULT_CONFIG_PATH, load_v18_config
from parking_v18.envs import (
    CoreParkingSimulator,
    OperationalEstimate,
    audit_all_bays_feasibility,
    build_step3_manual_scenarios,
    replay_recorded_scenario,
)
from parking_v18.geometry import ParkingLotLayout
from parking_v18.vehicle import VehicleParams, VehicleState


REQUIRED_PARKING_TYPES = {
    "easy_perpendicular",
    "narrow_perpendicular",
    "angled_diagonal",
    "wall_adjacent",
    "multi_point",
    "obstacle_stall_recovery",
}


def test_step3_all_six_parking_types_pass_gt_and_completed_hold_deterministically() -> None:
    """Step 3 Criteria 1, 2, 3, 5: All 6 parking types pass env GT + PARKING_COMPLETED_HOLD with <1mm replay determinism."""
    cfg = load_v18_config()
    lot = ParkingLotLayout.load(cfg)
    gamma = float(cfg["reward"]["gamma"])
    scenarios = build_step3_manual_scenarios(cfg, lot)

    assert {s.parking_type for s in scenarios} == REQUIRED_PARKING_TYPES

    max_elapsed_s = 0.0
    for sc in scenarios:
        rep1 = replay_recorded_scenario(sc, cfg=cfg, layout=lot)
        rep2 = replay_recorded_scenario(sc, cfg=cfg, layout=lot)

        # Criterion 2: Must pass environment's native GT judgment & PARKING_COMPLETED_HOLD
        res = rep1.final_result
        assert res.terminated is True, f"{sc.scenario_id} did not terminate"
        assert res.truncated is False, f"{sc.scenario_id} truncated instead of completing"
        assert res.entered_completed_hold is True, f"{sc.scenario_id} bypassed PARKING_COMPLETED_HOLD"
        assert res.outcome == "success", f"{sc.scenario_id} ended with {res.outcome}"
        assert res.reward_breakdown.terminal == pytest.approx(100.0, abs=1e-9)
        assert res.dt_hold_s == pytest.approx(0.50, abs=1e-9)

        # Verify strict Section 11 GT tolerances at completion
        gt = res.gt_success_detail
        assert gt.all_satisfied is True
        assert gt.in_bay is True
        assert gt.boundary_clearance_m >= 0.05
        assert gt.position_error_m <= 0.10
        assert gt.heading_error_deg <= 3.0
        assert gt.speed_mps <= 0.05

        # Multi-point & obstacle recovery behavioral checks
        if sc.parking_type == "multi_point":
            assert len(rep1.gear_sequence) >= 4  # [1, -1, 1, -1] (>= 3 gear transitions)
        if sc.parking_type == "obstacle_stall_recovery":
            assert rep1.gear_sequence == [-1, 1, -1]
            # Verify naive reverse without forward recovery immediately hits the blocking obstacle!
            sim_naive = CoreParkingSimulator(cfg, lot)
            sim_naive.reset(sc.target_bay_id, sc.initial_state, extra_obstacles=sc.extra_obstacles)
            hit_obs = False
            for _ in range(10):
                rn = sim_naive.step((-0.5, 0.0))
                if rn.terminated and rn.outcome == "obstacle_collision":
                    hit_obs = True
                    break
            assert hit_obs is True

        # Criterion 3: Replay determinism < 1mm (0.001 m)
        pos_diff_m = math.hypot(
            rep1.final_state.x - rep2.final_state.x,
            rep1.final_state.y - rep2.final_state.y,
        )
        assert pos_diff_m < 1.0e-3
        assert np.allclose(rep1.step_rewards, rep2.step_rewards, atol=1e-12)

        # Preview Step 5.5 Criterion C: PBRS telescoping sum == -Phi(s_0) within < 1e-6!
        discounted_shaping_sum = sum(
            (gamma ** t_idx) * f_val
            for t_idx, f_val in enumerate(rep1.step_shaping_rewards)
        )
        assert abs(discounted_shaping_sum - (-rep1.initial_phi)) < 1.0e-6

        max_elapsed_s = max(max_elapsed_s, rep1.elapsed_time_s)

    # Criterion 5: Max episode time 90s vs 2~3x longest manual parking duration (~30.02s -> 60~90s)
    max_policy_time_s = float(cfg["control"]["max_policy_time_s"])
    assert 2.0 * max_elapsed_s <= max_policy_time_s + 1.0 <= 3.5 * max_elapsed_s


def test_step3_completed_hold_false_completion_hold_failure_and_90s_boundary() -> None:
    """Section 12 Stage 1 unified PARKING_COMPLETED_HOLD edge cases: false_completion (-30), hold_failure (-30), 90s boundary."""
    cfg = load_v18_config()
    vp = VehicleParams.from_config(cfg)
    lot = ParkingLotLayout.load(cfg)
    bay = lot.get_bay("bay_19")
    gx, gy, gth = bay.goal_rear_axle_pose(vp)

    # 1) Injected estimation offset -> Operational estimator thinks car is at goal (err=0),
    #    while actual GT car is offset by 18cm (> 10cm limit) -> MUST end in false_completion (-30.0)!
    gt_offset_state = VehicleState(
        x=gx + 0.18 * math.cos(gth),
        y=gy + 0.18 * math.sin(gth),
        theta=gth,
        v=0.0,
        delta=0.0,
        engaged_gear=-1,
    )

    def _biased_estimator(st: VehicleState, b, _vp) -> OperationalEstimate:
        return OperationalEstimate(
            x=gx,
            y=gy,
            theta=gth,
            v=st.v,
            delta=st.delta,
            goal_x=gx,
            goal_y=gy,
            goal_theta=gth,
            target_bay_vertices=b.vertices,
        )

    sim_false = CoreParkingSimulator(cfg=cfg, layout=lot, estimator_fn=_biased_estimator)
    sim_false.reset("bay_19", gt_offset_state)
    for step_idx in range(4):
        rf = sim_false.step((0.0, 0.0))
        assert rf.terminated is False
    # 5th policy step (0.40s -> 0.50s) triggers PARKING_COMPLETED_HOLD and runs 0.50s hold inside step()!
    rf_end = sim_false.step((0.0, 0.0))
    assert rf_end.entered_completed_hold is True
    assert rf_end.terminated is True
    assert rf_end.truncated is False
    assert rf_end.outcome == "false_completion"
    assert rf_end.reward_breakdown.terminal == pytest.approx(-30.0, abs=1e-9)
    assert rf_end.dt_executed_s == pytest.approx(0.10, abs=1e-9)
    assert rf_end.dt_hold_s == pytest.approx(0.50, abs=1e-9)
    assert rf_end.dt_total_s == pytest.approx(0.60, abs=1e-9)

    # 2) Completion hold failure (-30.0): tracking drops right after hold triggers so 0.50s verify never completes in 2.00s
    sim_hfail_ref: list[CoreParkingSimulator] = []

    def _dropout_during_hold_estimator(st: VehicleState, b, _vp) -> OperationalEstimate:
        in_hold = bool(sim_hfail_ref and sim_hfail_ref[0].controller.completed_hold)
        return OperationalEstimate(
            x=st.x,
            y=st.y,
            theta=st.theta,
            v=st.v,
            delta=st.delta,
            goal_x=gx,
            goal_y=gy,
            goal_theta=gth,
            target_bay_vertices=b.vertices,
            target_tracking_valid=not in_hold,
        )

    sim_hfail = CoreParkingSimulator(cfg=cfg, layout=lot, estimator_fn=_dropout_during_hold_estimator)
    sim_hfail_ref.append(sim_hfail)
    sim_hfail.reset("bay_19", bay.goal_vehicle_state(vp))
    for _ in range(4):
        sim_hfail.step((0.0, 0.0))
    rh_end = sim_hfail.step((0.0, 0.0))
    assert rh_end.entered_completed_hold is True
    assert rh_end.terminated is True
    assert rh_end.truncated is False
    assert rh_end.outcome == "completion_hold_failure"
    assert rh_end.reward_breakdown.terminal == pytest.approx(-30.0, abs=1e-9)
    assert rh_end.dt_hold_s == pytest.approx(2.00, abs=1e-9)

    # 3) Mid-step trigger exact Delta t = T_executed + T_hold (NO fixed +0.10s!) AND 90s pre-entry extension up to 92s!
    sim_89 = CoreParkingSimulator(cfg=cfg, layout=lot)
    sim_89.reset("bay_19", bay.goal_vehicle_state(vp))
    # Advance physical clock to 89.95s (8,995 physics steps) with 48 estimated hold steps accumulated (0.48s)
    sim_89.controller.physics_steps = 8995
    sim_89.est_success_hold_steps = 48
    sim_89.gt_success_hold_steps = 48
    # Next step needs only 2 substeps (0.02s -> 89.97s <= 90.00s!) to hit 0.50s trigger, then 0.50s hold -> 90.47s!
    r89 = sim_89.step((0.0, 0.0))
    assert r89.entered_completed_hold is True
    assert r89.terminated is True
    assert r89.truncated is False
    assert r89.outcome == "success"
    assert r89.dt_executed_s == pytest.approx(0.02, abs=1e-9)
    assert r89.dt_hold_s == pytest.approx(0.50, abs=1e-9)
    assert r89.dt_total_s == pytest.approx(0.52, abs=1e-9)
    assert r89.reward_breakdown.time == pytest.approx(-0.20 * 0.52, abs=1e-9)
    assert sim_89.controller.elapsed_time_s == pytest.approx(90.47, abs=1e-9)

    # 4) Reaching 90.00s (9,000 physics steps) WITHOUT entering hold -> truncated=True, R_terminal=0.0, non-zero phi_after!
    away_state = VehicleState(
        x=gx + 4.5 * math.cos(gth),
        y=gy + 4.5 * math.sin(gth),
        theta=gth,
        v=0.0,
        delta=0.0,
        engaged_gear=-1,
    )
    sim_to = CoreParkingSimulator(cfg=cfg, layout=lot)
    sim_to.reset("bay_19", away_state)
    sim_to.controller.physics_steps = 8990
    r_to = sim_to.step((0.0, 0.0))
    assert r_to.terminated is False
    assert r_to.truncated is True
    assert r_to.outcome == "timeout"
    assert r_to.reward_breakdown.terminal == 0.0
    assert r_to.reward_breakdown.phi_after < -1.0  # Retained for value bootstrapping!


def test_step3_all_53_bays_feasibility_audit_and_saved_manifest() -> None:
    """Step 3 Criterion 4: Audit all 53 bays for vehicle containment + 5cm clearance and verify saved manifest."""
    audit = audit_all_bays_feasibility()
    assert audit["total_bays"] == 53
    assert len(audit["feasible_rear_target_ids"]) == 17
    assert len(audit["geometrically_impossible_ids"]) == 7

    for rec in audit["bays"]:
        if rec["category"] == "feasible_rear_target":
            assert rec["width_ok"] is True
            assert rec["depth_ok"] is True
            assert rec["full_body_inside_bay"] is True
            assert rec["goal_boundary_clearance_m"] >= 0.05
            assert rec["goal_collision_free"] is True

    saved_path = DEFAULT_CONFIG_PATH.parent / "bay_feasibility_audit.json"
    assert saved_path.exists()
    saved = json.loads(saved_path.read_text(encoding="utf-8"))
    assert saved["feasible_rear_target_ids"] == audit["feasible_rear_target_ids"]
    assert saved["geometrically_impossible_ids"] == audit["geometrically_impossible_ids"]
