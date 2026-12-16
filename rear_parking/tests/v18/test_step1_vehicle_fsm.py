"""Step 1 numerical verification suite: Vehicle Physics & Gear FSM (v1.8 Sections 5, 6, 10, 25)."""
from __future__ import annotations

import copy
import math

import numpy as np
import pytest

from parking_v18.config import load_v18_config
from parking_v18.controllers import (
    GearFSMParams,
    GearFSMState,
    LowLevelController,
    ManualDrivingController,
)
from parking_v18.vehicle import (
    VehicleParams,
    VehicleState,
    body_polygon,
    integrate_kinematics,
    theoretical_turning_radius,
)


def _fit_circle_radius(points_xy: np.ndarray) -> float:
    """Algebraic Kasa/least-squares circle fit returning radius (m)."""
    x = points_xy[:, 0]
    y = points_xy[:, 1]
    a = np.column_stack([2.0 * x, 2.0 * y, np.ones_like(x)])
    b = x * x + y * y
    sol, _, _, _ = np.linalg.lstsq(a, b, rcond=None)
    cx, cy, c0 = sol
    return float(math.sqrt(max(0.0, c0 + cx * cx + cy * cy)))


def _make_controller(overrides: dict | None = None) -> tuple[dict, VehicleParams, GearFSMParams, LowLevelController]:
    cfg = load_v18_config()
    if overrides:
        for section, vals in overrides.items():
            cfg[section].update(vals)
        cfg = load_v18_config(cfg)
    vp = VehicleParams.from_config(cfg)
    fp = GearFSMParams.from_config(cfg)
    ctrl = LowLevelController(vp, fp)
    return cfg, vp, fp, ctrl


def test_config_invariants_and_unverified_morai_flags() -> None:
    cfg = load_v18_config()
    assert cfg["reward"]["gamma"] == pytest.approx(0.999, abs=1e-12)
    assert cfg["training"]["gamma"] == pytest.approx(0.999, abs=1e-12)

    # Confirm MORAI unverified specs are honestly flagged per Ch. 3 & Step 3
    status = cfg["vehicle"]["verification_status"]
    assert status["exterior_dimensions"] == "confirmed_morai_udp"
    assert status["wheelbase"] == "confirmed_morai_udp"
    assert status["manufacturer_min_turning_radius_ref_point"] == "unverified"
    assert "unverified" in status["max_steer_full_range"]

    # Gamma mismatch MUST raise an exception at startup (Ch. 13.3 & 18)
    bad_cfg = copy.deepcopy(cfg)
    bad_cfg["training"]["gamma"] = 0.99
    with pytest.raises(ValueError, match="Gamma mismatch"):
        load_v18_config(bad_cfg)


@pytest.mark.parametrize(
    ("gear", "action_v", "steer_sign"),
    [
        (1, 1.0, 1.0),    # Forward Left
        (1, 1.0, -1.0),   # Forward Right
        (-1, -1.0, 1.0),  # Reverse Left
        (-1, -1.0, -1.0), # Reverse Right
    ],
)
def test_step1_full_lock_steady_circle_radius_within_1_percent(
    gear: int,
    action_v: float,
    steer_sign: float,
) -> None:
    """Step 1 Criterion 1: Rear-axle steady circle radius within ±1% of L_w / tan(delta_max)."""
    _, vp, _, ctrl = _make_controller()
    target_speed = vp.max_forward_speed_mps if gear == 1 else -vp.max_reverse_speed_mps
    state = VehicleState(
        x=0.0,
        y=0.0,
        theta=0.0,
        v=target_speed,
        delta=steer_sign * vp.max_steer_rad,
        engaged_gear=gear,
    )
    ctrl.reset(state)

    rear_pts = []
    for _ in range(250):  # 25.0s steady circle (> 1 full revolution)
        ctrl.step_policy(state, (action_v, steer_sign))
        rear_pts.append([state.x, state.y])

    measured_r = _fit_circle_radius(np.asarray(rear_pts, dtype=np.float64))
    expected_r = vp.wheelbase_m / math.tan(vp.max_steer_rad)
    rel_err = abs(measured_r - expected_r) / expected_r
    assert rel_err <= 0.01, f"Rear turning radius error {rel_err:.6%} exceeded 1%"


@pytest.mark.parametrize("max_steer_deg", [45.0, 36.25])
def test_step1_turning_radius_reference_conversions_within_2_percent(max_steer_deg: float) -> None:
    """Step 1 Criterion 2: Converted turning radii across reference points match within ±2%."""
    max_steer_rad = math.radians(max_steer_deg)
    _, vp, _, ctrl = _make_controller({"vehicle": {"max_steer_rad": max_steer_rad}})
    state = VehicleState(x=0.0, y=0.0, theta=0.0, v=1.0, delta=vp.max_steer_rad, engaged_gear=1)
    ctrl.reset(state)

    rear_pts = []
    front_axle_pts = []
    front_outer_wheel_pts = []
    body_outer_corner_pts = []

    for _ in range(300):
        ctrl.step_policy(state, (1.0 / vp.max_forward_speed_mps, 1.0))
        c, s = math.cos(state.theta), math.sin(state.theta)
        rear_pts.append([state.x, state.y])
        front_axle_pts.append([state.x + vp.wheelbase_m * c, state.y + vp.wheelbase_m * s])
        # Turning left (+delta): outer side is right (-y in vehicle frame)
        front_outer_wheel_pts.append(
            [
                state.x + vp.wheelbase_m * c + vp.half_width_m * s,
                state.y + vp.wheelbase_m * s - vp.half_width_m * c,
            ]
        )
        poly = body_polygon(state, vp)  # [FL, RL, RR, FR] -> FR (index 3) is outer front corner for left turn
        body_outer_corner_pts.append(poly[3].tolist())

    measured = {
        "rear_axle_center": _fit_circle_radius(np.asarray(rear_pts)),
        "front_axle_center": _fit_circle_radius(np.asarray(front_axle_pts)),
        "front_outer_wheel": _fit_circle_radius(np.asarray(front_outer_wheel_pts)),
        "body_outer_corner": _fit_circle_radius(np.asarray(body_outer_corner_pts)),
    }
    for ref_name, sim_radius in measured.items():
        theo_radius = theoretical_turning_radius(vp, vp.max_steer_rad, reference=ref_name)
        rel_err = abs(sim_radius - theo_radius) / theo_radius
        assert rel_err <= 0.02, f"{ref_name} radius error {rel_err:.6%} exceeded 2%"

    assert measured["body_outer_corner"] - measured["rear_axle_center"] > 2.0


def test_step1_accel_0_to_1p5_mps_time_within_one_substep() -> None:
    """Step 1 Criterion 3: 0 -> 1.5 m/s reach time within 1.5 / a_max ± 0.01s."""
    _, vp, fp, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=0.0)
    ctrl.reset(state)
    ctrl.submit_policy_action((1.0, 0.0))

    reached_time = None
    for _ in range(500):
        ctrl.step_substep(state)
        if abs(state.v - vp.max_forward_speed_mps) <= 1e-9:
            reached_time = ctrl.elapsed_time_s
            break

    assert reached_time is not None
    expected_time = vp.max_forward_speed_mps / vp.max_accel_mps2
    assert abs(reached_time - expected_time) <= fp.physics_dt_s + 1e-9


@pytest.mark.parametrize(
    ("delay_substeps", "stop_action"),
    [
        (0, 0.0),    # Zero delay, stop request
        (0, -1.0),   # Zero delay, opposite gear request (Rule 1 decel)
        (10, 0.0),   # 0.10s command delay, stop request
    ],
)
def test_step1_max_decel_braking_distance_within_2cm(delay_substeps: int, stop_action: float) -> None:
    """Step 1 Criterion 4: 1.5 m/s braking distance within v^2/(2*d_max) + delay_dist ± 2cm."""
    _, vp, fp, ctrl = _make_controller(
        {
            "control": {"command_delay_substeps": delay_substeps},
            "observation": {"max_queue_len_Lq": max(2, delay_substeps)},
        }
    )
    v0 = vp.max_forward_speed_mps
    state = VehicleState(x=0.0, y=0.0, theta=0.0, v=v0, delta=0.0, engaged_gear=1)
    ctrl.reset(state)
    # Pre-load steady forward command before t=0 braking request when delay > 0
    ctrl._active_command = ctrl._active_command.__class__(
        raw_action=(1.0, 0.0),
        env_action=(1.0, 0.0),
        requested_gear=1,
        requested_speed_mps=v0,
        requested_steer_rad=0.0,
        seq_id=1,
    )

    ctrl.submit_policy_action((stop_action, 0.0))
    for _ in range(500):
        ctrl.step_substep(state)
        if abs(state.v) <= 1e-12:
            break

    assert abs(state.v) <= 1e-12
    delay_time_s = delay_substeps * fp.physics_dt_s
    expected_dist = (v0 * v0) / (2.0 * vp.max_decel_mps2) + v0 * delay_time_s
    assert abs(state.x - expected_dist) <= 0.02, (
        f"Braking distance {state.x:.6f}m vs expected {expected_dist:.6f}m exceeded 2cm"
    )


def test_step1_steering_0_to_delta_max_time_within_one_substep() -> None:
    """Step 1 Criterion 5: Steering 0 -> delta_max time within delta_max / steer_rate ± 0.01s."""
    _, vp, fp, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=0.5, delta=0.0)
    ctrl.reset(state)
    ctrl.submit_policy_action((0.5, 1.0))

    reached_time = None
    for _ in range(500):
        ctrl.step_substep(state)
        if abs(state.delta - vp.max_steer_rad) <= 1e-9:
            reached_time = ctrl.elapsed_time_s
            break

    assert reached_time is not None
    expected_time = vp.max_steer_rad / vp.steer_rate_rad_s
    assert abs(reached_time - expected_time) <= fp.physics_dt_s + 1e-9


def test_step1_speed_bounds_and_zero_unphysical_dv() -> None:
    """Step 1 Criteria 6 & 7: 0 speed bound violations and 0 unphysical velocity jumps."""
    _, vp, fp, ctrl = _make_controller()
    rng = np.random.default_rng(20261212)
    state = VehicleState(engaged_gear=-1, v=0.0, delta=0.0)
    ctrl.reset(state)

    speed_cap_violations = 0
    unphysical_dv_violations = 0
    max_allowed_dv = max(vp.max_accel_mps2, vp.max_decel_mps2) * fp.physics_dt_s + 1e-12

    for step_idx in range(600):
        raw_act = (float(rng.uniform(-2.5, 2.5)), float(rng.uniform(-2.0, 2.0)))
        ctrl.submit_policy_action(raw_act)
        ebrake = (step_idx % 97 == 0)
        for _ in range(fp.substeps_per_policy_step):
            v_prev = state.v
            ctrl.step_substep(state, safety_ebrake=ebrake)
            if state.v > vp.max_forward_speed_mps + 1e-12 or state.v < -vp.max_reverse_speed_mps - 1e-12:
                speed_cap_violations += 1
            if abs(state.v - v_prev) > max_allowed_dv:
                unphysical_dv_violations += 1

    assert speed_cap_violations == 0
    assert unphysical_dv_violations == 0


def test_fsm_rule1_opposite_command_decelerates_first() -> None:
    """Section 6.1 Rule 1: Opposite command while moving decelerates first; never applies reverse force."""
    _, vp, fp, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=1.2)
    ctrl.reset(state)
    ctrl.submit_policy_action((-1.0, 0.0))

    trace = ctrl.step_substep(state)
    assert ctrl.fsm_state == GearFSMState.BRAKING_TO_SHIFT
    assert trace.applied_command[0] == 0.0
    assert state.engaged_gear == 1
    assert state.v == pytest.approx(1.2 - vp.max_decel_mps2 * fp.physics_dt_s, abs=1e-9)


def test_fsm_rule2_and_step1_shift_boundary_029s_vs_031s() -> None:
    """Section 6.1 Rule 2 & Step 1 Criterion 9: 0.29s opposite hold does NOT shift; 0.31s DOES shift."""
    # Case A: From stationary (v = 0.0), held for 0.29s (29 substeps) -> must NOT start shift
    _, _, _, ctrl_29 = _make_controller()
    s29 = VehicleState(engaged_gear=1, v=0.0)
    ctrl_29.reset(s29)
    ctrl_29.submit_policy_action((-1.0, 0.0))
    for _ in range(29):
        ctrl_29.step_substep(s29)
    assert ctrl_29.elapsed_time_s == pytest.approx(0.29, abs=1e-9)
    assert ctrl_29.fsm_state == GearFSMState.BRAKING_TO_SHIFT
    assert ctrl_29.fsm_state != GearFSMState.SHIFTING
    assert s29.engaged_gear == 1

    # Case B: From stationary (v = 0.0), held for 0.31s (31 substeps) -> MUST have started shift
    _, _, _, ctrl_31 = _make_controller()
    s31 = VehicleState(engaged_gear=1, v=0.0)
    ctrl_31.reset(s31)
    ctrl_31.submit_policy_action((-1.0, 0.0))
    for _ in range(31):
        ctrl_31.step_substep(s31)
    assert ctrl_31.elapsed_time_s == pytest.approx(0.31, abs=1e-9)
    assert ctrl_31.fsm_state == GearFSMState.SHIFTING

    # Case C: Decelerating from 1.0 m/s -> timer starts ONLY after entering |v| <= 0.05 m/s
    _, _, _, ctrl_mov = _make_controller()
    sm = VehicleState(engaged_gear=1, v=1.0)
    ctrl_mov.reset(sm)
    ctrl_mov.submit_policy_action((-1.0, 0.0))
    while abs(sm.v) > 0.05 + 1e-12:
        ctrl_mov.step_substep(sm)
        assert ctrl_mov.opposite_hold_steps == 0
        assert ctrl_mov.fsm_state == GearFSMState.BRAKING_TO_SHIFT

    for _ in range(29):
        ctrl_mov.step_substep(sm)
    assert ctrl_mov.fsm_state == GearFSMState.BRAKING_TO_SHIFT

    for _ in range(2):  # 29 + 2 = 31 substeps (0.31s) inside physical stop band
        ctrl_mov.step_substep(sm)
    assert ctrl_mov.fsm_state == GearFSMState.SHIFTING


def test_fsm_rule3_cancel_shift_preparation_before_shifting() -> None:
    """Section 6.1 Rule 3: Returning to stop or original direction before 0.30s cancels shift prep."""
    for interrupt_action in (0.0, 0.5):
        _, _, _, ctrl = _make_controller()
        state = VehicleState(engaged_gear=1, v=0.0)
        ctrl.reset(state)
        ctrl.submit_policy_action((-1.0, 0.0))
        for _ in range(25):  # 0.25s
            ctrl.step_substep(state)
        assert ctrl.opposite_hold_steps == 25

        ctrl.submit_policy_action((interrupt_action, 0.0))
        ctrl.step_substep(state)
        assert ctrl.opposite_hold_steps == 0
        assert ctrl.fsm_state != GearFSMState.SHIFTING

        # Re-apply opposite for 0.20s (total 0.45s non-continuous) -> still must NOT shift
        ctrl.submit_policy_action((-1.0, 0.0))
        for _ in range(20):
            ctrl.step_substep(state)
        assert ctrl.fsm_state == GearFSMState.BRAKING_TO_SHIFT
        assert state.engaged_gear == 1


def test_fsm_rule4_never_nonphysically_clamp_velocity_to_zero() -> None:
    """Section 6.1 Rule 4: Inside physical stop band (0.04 m/s), speed still obeys decel limit."""
    _, vp, fp, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=0.04)
    ctrl.reset(state)
    ctrl.submit_policy_action((0.0, 0.0))
    ctrl.step_substep(state)
    # d_max * dt = 2.5 * 0.01 = 0.025 -> v must be 0.015, NOT snapped to 0.0!
    assert state.v == pytest.approx(0.04 - vp.max_decel_mps2 * fp.physics_dt_s, abs=1e-12)
    assert state.v > 0.0


def test_fsm_rule5_lock_target_gear_and_brake_during_shifting() -> None:
    """Section 6.1 Rule 5: Target gear and braking remain locked throughout SHIFTING."""
    _, _, fp, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=0.0)
    ctrl.reset(state)
    ctrl.submit_policy_action((-1.0, 0.0))
    for _ in range(fp.reverse_intent_hold_steps):
        ctrl.step_substep(state)
    assert ctrl.fsm_state == GearFSMState.SHIFTING
    assert ctrl.shift_target_gear == -1

    # Bombard with forward/reverse commands during the first 34 shifting substeps
    for k in range(fp.shift_duration_steps - 1):
        ctrl.submit_policy_action((1.0 if k % 2 == 0 else -1.0, 0.0))
        trace = ctrl.step_substep(state)
        assert ctrl.fsm_state == GearFSMState.SHIFTING
        assert ctrl.shift_target_gear == -1
        assert trace.applied_command[0] == 0.0
        assert abs(state.v) == 0.0


def test_fsm_rule6_recheck_current_command_after_shift_completion() -> None:
    """Section 6.1 Rule 6: Re-check current policy command once shift completes and stop is confirmed."""
    # Case A: command remains reverse -> moves in reverse
    _, _, fp, ctrl_rev = _make_controller()
    s_rev = VehicleState(engaged_gear=1, v=0.0)
    ctrl_rev.reset(s_rev)
    ctrl_rev.submit_policy_action((-0.8, 0.0))
    for _ in range(fp.reverse_intent_hold_steps + fp.shift_duration_steps):
        ctrl_rev.step_substep(s_rev)
    assert s_rev.engaged_gear == -1
    assert ctrl_rev.fsm_state == GearFSMState.MOVING_REVERSE
    ctrl_rev.step_substep(s_rev)
    assert s_rev.v < 0.0

    # Case B: command switched back to forward before shift finishes -> engages -1, then enters BRAKING_TO_SHIFT
    _, _, fp, ctrl_flip = _make_controller()
    s_flip = VehicleState(engaged_gear=1, v=0.0)
    ctrl_flip.reset(s_flip)
    ctrl_flip.submit_policy_action((-0.8, 0.0))
    for _ in range(fp.reverse_intent_hold_steps + fp.shift_duration_steps - 1):
        ctrl_flip.step_substep(s_flip)
    ctrl_flip.submit_policy_action((0.8, 0.0))
    ctrl_flip.step_substep(s_flip)
    assert s_flip.engaged_gear == -1
    assert ctrl_flip.fsm_state == GearFSMState.BRAKING_TO_SHIFT
    assert s_flip.v == 0.0


def test_fsm_rule7_no_autolaunch_when_stop_command_at_shift_completion() -> None:
    """Section 6.1 Rule 7: Stop command upon shift completion leaves vehicle STOPPED without moving."""
    _, _, fp, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=0.0)
    ctrl.reset(state)
    ctrl.submit_policy_action((-1.0, 0.0))
    for _ in range(fp.reverse_intent_hold_steps + 10):
        ctrl.step_substep(state)
    assert ctrl.fsm_state == GearFSMState.SHIFTING

    # Policy returns to deadzone stop command while shift finishes
    ctrl.submit_policy_action((0.02, 0.0))
    for _ in range(fp.shift_duration_steps + 20):
        ctrl.step_substep(state)
        assert abs(state.v) == 0.0

    assert state.engaged_gear == -1
    assert ctrl.fsm_state == GearFSMState.STOPPED


def test_fsm_rule8_emergency_brake_overrides_all_motion() -> None:
    """Section 6.1 Rule 8: Emergency brake overrides all normal movement commands."""
    _, _, _, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=1.2)
    ctrl.reset(state)
    ctrl.submit_policy_action((1.0, 0.5))

    for _ in range(80):
        trace = ctrl.step_substep(state, safety_ebrake=True)
        assert trace.fsm_command[0] == 1.5
        assert trace.safety_command[0] == 0.0
        assert trace.applied_command[0] == 0.0
    assert state.v == 0.0
    assert ctrl.fsm_state == GearFSMState.STOPPED


def test_fsm_rule9_no_autolaunch_after_emergency_brake_release() -> None:
    """Section 6.1 Rule 9: Releasing emergency brake never auto-launches on past/queued commands."""
    _, _, _, ctrl = _make_controller(
        {
            "control": {"command_delay_substeps": 4},
            "observation": {"max_queue_len_Lq": 4},
        }
    )
    state = VehicleState(engaged_gear=1, v=0.0)
    ctrl.reset(state)

    # Submit forward command and wait past the 4-substep delay so the car starts moving
    ctrl.submit_policy_action((1.0, 0.5))
    for _ in range(10):
        ctrl.step_substep(state)
    assert state.v > 0.08

    # Queue another forward command right before emergency brake hits
    ctrl.submit_policy_action((1.0, 0.5))
    for _ in range(50):
        trace = ctrl.step_substep(state, safety_ebrake=True)
        assert trace.safety_command[0] == 0.0
        assert trace.applied_command[0] == 0.0
    assert state.v == 0.0
    assert ctrl.fsm_state == GearFSMState.STOPPED

    # Release emergency brake WITHOUT submitting a new post-release policy command:
    # neither the latched active command nor the pre-ebrake queued command may launch the car!
    ctrl.set_emergency_brake(False, state)
    for _ in range(30):
        ctrl.step_substep(state)
        assert state.v == 0.0
        assert ctrl.fsm_state == GearFSMState.STOPPED

    # Submitting a fresh post-release motion command intentionally resumes movement after delay
    ctrl.submit_policy_action((0.6, 0.0))
    for _ in range(10):
        ctrl.step_substep(state)
    assert state.v > 0.0


def test_step1_timer_accumulation_9000_steps_under_1ms() -> None:
    """Step 1 Criterion 10: After 9,000 physics substeps, elapsed time is 90.00s within < 1ms."""
    _, _, _, ctrl = _make_controller()
    state = VehicleState(engaged_gear=-1, v=0.0)
    ctrl.reset(state)
    for _ in range(900):
        ctrl.step_policy(state, (0.0, 0.0))

    assert ctrl.physics_steps == 9000
    assert abs(ctrl.elapsed_time_s - 90.00) < 1e-3

    # Also check early termination mid-step accumulates exact executed substeps (e.g. 4 * 0.01 = 0.04s)
    res = ctrl.step_policy(
        state,
        (-0.5, 0.0),
        early_stop_fn=lambda _s, _t, sub_idx: sub_idx == 3,
    )
    assert res.terminated_early is True
    assert res.substeps_executed == 4
    assert res.elapsed_dt_s == pytest.approx(0.04, abs=1e-12)


def test_section6_2_static_and_low_speed_steering_and_shift_independence() -> None:
    """Section 6.2 additional unit tests: static steer, low-speed steer, SHIFTING steer, e-brake hold."""
    # 1) Static steering at exact v = 0: pose must stay strictly invariant
    _, vp, fp, ctrl = _make_controller()
    s0 = VehicleState(x=1.25, y=-3.5, theta=0.4, v=0.0, delta=0.0, engaged_gear=-1)
    ctrl.reset(s0)
    ctrl.submit_policy_action((0.0, 1.0))
    for _ in range(60):
        ctrl.step_substep(s0)
    assert s0.delta == pytest.approx(vp.max_steer_rad, abs=1e-9)
    assert (s0.x, s0.y, s0.theta) == (1.25, -3.5, 0.4)

    # Static steering disabled -> delta remains 0 at v = 0
    _, _, _, ctrl_nostatic = _make_controller({"vehicle": {"allow_static_steering": False}})
    s_ns = VehicleState(v=0.0, delta=0.0, engaged_gear=-1)
    ctrl_nostatic.reset(s_ns)
    ctrl_nostatic.submit_policy_action((0.0, 1.0))
    for _ in range(30):
        ctrl_nostatic.step_substep(s_ns)
    assert s_ns.delta == 0.0

    # 2) Low-speed steering (0 < |v| <= 0.05 m/s): pose updates match kinematic bicycle prediction
    _, vp_ls, fp_ls, ctrl_ls = _make_controller()
    s_ls = VehicleState(x=0.0, y=0.0, theta=0.0, v=0.04, delta=0.2, engaged_gear=1)
    s_ref = s_ls.copy()
    ctrl_ls.reset(s_ls)
    ctrl_ls.submit_policy_action((0.04 / vp_ls.max_forward_speed_mps, 0.5))
    v_prev, d_prev = s_ls.v, s_ls.delta
    ctrl_ls.step_substep(s_ls)
    integrate_kinematics(
        s_ref,
        avg_speed_mps=0.5 * (v_prev + s_ls.v),
        avg_steer_rad=0.5 * (d_prev + s_ls.delta),
        dt_s=fp_ls.physics_dt_s,
        wheelbase_m=vp_ls.wheelbase_m,
    )
    assert (s_ls.x, s_ls.y, s_ls.theta) == pytest.approx((s_ref.x, s_ref.y, s_ref.theta), abs=1e-12)
    assert abs(s_ls.x) > 0.0 and abs(s_ls.theta) > 0.0

    # 3) Steering during SHIFTING: gear, braking, and shift_remaining_steps unaffected
    _, vp_sh, fp_sh, ctrl_steer = _make_controller()
    _, _, _, ctrl_nosteer = _make_controller()
    sa = VehicleState(engaged_gear=1, v=0.0, delta=0.0)
    sb = VehicleState(engaged_gear=1, v=0.0, delta=0.0)
    ctrl_steer.reset(sa)
    ctrl_nosteer.reset(sb)
    ctrl_steer.submit_policy_action((-1.0, 0.0))
    ctrl_nosteer.submit_policy_action((-1.0, 0.0))
    for _ in range(fp_sh.reverse_intent_hold_steps):
        ctrl_steer.step_substep(sa)
        ctrl_nosteer.step_substep(sb)
    assert ctrl_steer.fsm_state == GearFSMState.SHIFTING

    ctrl_steer.submit_policy_action((-1.0, -1.0))
    for _ in range(20):
        ctrl_steer.step_substep(sa)
        ctrl_nosteer.step_substep(sb)
        assert ctrl_steer.shift_target_gear == ctrl_nosteer.shift_target_gear == -1
        assert ctrl_steer.shift_remaining_steps == ctrl_nosteer.shift_remaining_steps
        assert sa.v == sb.v == 0.0
    assert sa.delta < -0.25 and sb.delta == 0.0

    # 4) Steering hold during emergency brake & PARKING_COMPLETED_HOLD, resume after e-brake release
    _, vp_eb, _, ctrl_eb = _make_controller()
    s_eb = VehicleState(engaged_gear=-1, v=-0.4, delta=0.30)
    ctrl_eb.reset(s_eb)
    ctrl_eb.submit_policy_action((-0.5, -1.0))
    tr_eb = ctrl_eb.step_substep(s_eb, safety_ebrake=True)
    assert tr_eb.applied_command[1] == pytest.approx(0.30, abs=1e-12)
    assert s_eb.delta == pytest.approx(0.30, abs=1e-12)

    # Release emergency brake -> steering immediately resumes tracking current command (-1.0)
    tr_rel = ctrl_eb.step_substep(s_eb, safety_ebrake=False)
    assert tr_rel.applied_command[1] == pytest.approx(-vp_eb.max_steer_rad, abs=1e-12)
    assert s_eb.delta < 0.30

    # Enter PARKING_COMPLETED_HOLD -> locks current steering angle & zeroes speed command
    held_angle = s_eb.delta
    ctrl_eb.enter_completed_hold(s_eb)
    ctrl_eb.submit_policy_action((-1.0, 1.0))
    tr_hold = ctrl_eb.step_substep(s_eb)
    assert tr_hold.completed_hold is True
    assert tr_hold.applied_command == pytest.approx((0.0, held_angle), abs=1e-12)
    assert s_eb.delta == pytest.approx(held_angle, abs=1e-12)


def test_six_level_action_trace_snapshot_and_manual_replay_determinism() -> None:
    """Section 10.4 6-level action logging, Ch. 17.1 snapshot restore, and Step 3 determinism helper."""
    _, vp, _, ctrl = _make_controller()
    state = VehicleState(engaged_gear=1, v=0.0, delta=0.1)
    ctrl.reset(state)

    ctrl.submit_policy_action((1.7, -1.4))
    trace = ctrl.step_substep(state, safety_ebrake=True)
    assert trace.raw_policy_action == pytest.approx((1.7, -1.4))
    assert trace.env_action == pytest.approx((1.0, -1.0))
    assert trace.fsm_command == pytest.approx((vp.max_forward_speed_mps, -vp.max_steer_rad))
    assert trace.safety_command == pytest.approx((0.0, 0.1))
    assert trace.applied_command == pytest.approx((0.0, 0.1))
    assert trace.actual_output == pytest.approx((0.0, 0.1))

    # Manual deterministic replay + snapshot restore check
    manual = ManualDrivingController(ctrl)
    script = [
        manual.key_state_to_action(throttle_reverse=True, steer_left=True),
        manual.key_state_to_action(throttle_reverse=True, steer_left=True),
        manual.key_state_to_action(throttle_forward=True, steer_right=True),
        manual.key_state_to_action(throttle_forward=True, steer_right=True),
        manual.key_state_to_action(throttle_forward=True),
    ] * 8

    init_pose = VehicleState(x=5.0, y=-2.0, theta=0.25, v=0.0, delta=0.0, engaged_gear=-1)
    rep1 = manual.replay_actions(init_pose, script)
    rep2 = manual.replay_actions(init_pose, script)
    pos_diff = float(np.linalg.norm(rep1.trajectory_xytheta - rep2.trajectory_xytheta))
    assert pos_diff == 0.0

    # Snapshot mid-trajectory and verify continuation matches uninterrupted run
    s_mid = init_pose.copy()
    ctrl.reset(s_mid)
    for act in script[:15]:
        ctrl.step_policy(s_mid, act)
    snap_ctrl = ctrl.get_snapshot()
    snap_state = s_mid.copy()

    for act in script[15:]:
        ctrl.step_policy(s_mid, act)

    _, _, _, ctrl2 = _make_controller()
    s_resumed = snap_state.copy()
    ctrl2.load_snapshot(snap_ctrl, reset_elapsed_time=True)
    assert ctrl2.elapsed_time_s == 0.0
    for act in script[15:]:
        ctrl2.step_policy(s_resumed, act)

    assert s_resumed.pose_array() == pytest.approx(s_mid.pose_array(), abs=1e-12)
