"""Core multirate 2D parking simulator with GT/Estimated separation, PARKING_COMPLETED_HOLD, and PBRS (v1.8 Sections 8, 11-14)."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any, Callable, Iterable

import numpy as np
import shapely

from parking_v18.config import load_v18_config
from parking_v18.controllers.gear_fsm import ActionTrace, GearFSMParams, LowLevelController
from parking_v18.geometry.collision import CollisionVerdict, TargetBayCollisionScene, ViolationType
from parking_v18.geometry.lot_map import ObstacleSpec, ParkingBay, ParkingLotLayout
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, body_polygon, wrap_angle


@dataclass(frozen=True)
class OperationalEstimate:
    """Operational state estimate exposed to policy & completion hold controller (v1.8 Section 8.2 & 12).

    Never contains Ground Truth values unavailable in MORAI runtime.
    In ideal 2D (Stages 1-5), pose/speed/bay match GT with zero uncertainty;
    in Stage 6 or fault-injection unit tests, noise/offset/dropout/occlusion can be injected cleanly.
    """

    x: float
    y: float
    theta: float
    v: float
    delta: float
    goal_x: float
    goal_y: float
    goal_theta: float
    target_bay_vertices: np.ndarray
    target_tracking_valid: bool = True
    pos_uncertainty_xy_m: tuple[float, float] = (0.0, 0.0)
    heading_uncertainty_rad: float = 0.0
    uncertainty_valid: bool = True
    uncertainty_within_bounds: bool = True
    current_time_s: float = 0.0
    last_target_obs_timestamp_s: float = 0.0
    obstacle_loc_timestamp_s: float = 0.0
    control_feedback_timestamp_s: float = 0.0
    perceived_obstacle_polygons: tuple[np.ndarray, ...] | None = None
    center_ray_visible_range_m: np.ndarray | None = None
    contour_sensor_visible_range_m: np.ndarray | None = None


@dataclass(frozen=True)
class SuccessCheckDetail:
    all_satisfied: bool
    in_bay: bool
    boundary_clearance_m: float
    position_error_m: float
    heading_error_deg: float
    speed_mps: float


@dataclass(frozen=True)
class RewardBreakdown:
    total: float
    terminal: float
    time: float
    shaping: float
    phi_before: float
    phi_after: float


@dataclass
class SimStepResult:
    terminated: bool
    truncated: bool
    outcome: str
    reward: float
    reward_breakdown: RewardBreakdown
    dt_executed_s: float
    dt_hold_s: float
    dt_total_s: float
    entered_completed_hold: bool
    collision_verdict: CollisionVerdict
    gt_success_detail: SuccessCheckDetail
    est_success_detail: SuccessCheckDetail
    traces: list[ActionTrace]


def compute_potential_phi(
    state_x: float,
    state_y: float,
    state_theta: float,
    goal_x: float,
    goal_y: float,
    goal_theta: float,
    pos_weight: float = 0.8,
    heading_weight: float = 2.0,
    cap: float = 10.0,
) -> float:
    """v1.8 Section 13.3: Phi(s) = -min(10, 0.8 * d + 2 * (1 - cos(dtheta)))."""
    d = math.hypot(state_x - goal_x, state_y - goal_y)
    dtheta = wrap_angle(state_theta - goal_theta)
    cost = pos_weight * d + heading_weight * (1.0 - math.cos(dtheta))
    return -min(float(cap), float(cost))


def compute_entrance_funnel_phi(
    state_x: float,
    state_y: float,
    state_theta: float,
    goal_x: float,
    goal_y: float,
    goal_theta: float,
    forbidden_clearance_m: float,
    pos_weight: float = 0.8,
    heading_weight: float = 2.2,
    cap: float = 18.0,
    stage_lx_m: float = 5.35,
    clearance_margin_m: float = 0.18,
    clearance_weight: float = 2.2,
    center_well_weight: float = 1.2,
) -> float:
    """Opt-in pure state potential Phi(s) routing corridor approaches via bay entrance & repelling forbidden lines."""
    c, s = math.cos(goal_theta), math.sin(goal_theta)
    dx = state_x - goal_x
    dy = state_y - goal_y
    lx = dx * c + dy * s
    ly = -dx * s + dy * c
    dtheta = wrap_angle(state_theta - goal_theta)

    alpha = min(1.0, max(0.0, (abs(ly) - 0.35) / 1.15))
    d_in = math.hypot(lx, 1.75 * ly)
    d_via = math.hypot(lx - stage_lx_m, ly) + stage_lx_m
    d_funnel = (1.0 - alpha) * d_in + alpha * d_via

    d_euclid = math.hypot(lx, ly)
    center_cost = center_well_weight * (min(d_euclid, 0.20) / 0.20)
    hdg_cost = (1.0 - 0.70 * alpha) * heading_weight * (1.0 - math.cos(dtheta))

    clr_cost = 0.0
    if forbidden_clearance_m < clearance_margin_m:
        u = 1.0 - max(0.0, forbidden_clearance_m) / max(1e-6, clearance_margin_m)
        clr_cost = clearance_weight * (u * u)

    total_cost = pos_weight * d_funnel + center_cost + hdg_cost + clr_cost
    return -min(float(cap), float(total_cost))


class CoreParkingSimulator:
    """Authoritative v1.8 multirate physics, collision, PARKING_COMPLETED_HOLD, and reward engine."""

    def __init__(
        self,
        cfg: dict[str, Any] | None = None,
        layout: ParkingLotLayout | None = None,
        estimator_fn: Callable[[VehicleState, ParkingBay, VehicleParams], OperationalEstimate] | None = None,
    ) -> None:
        self.cfg = load_v18_config(cfg)
        self.vehicle_params = VehicleParams.from_config(self.cfg)
        self.fsm_params = GearFSMParams.from_config(self.cfg)
        self.layout = layout if layout is not None else ParkingLotLayout.load(self.cfg)
        self.controller = LowLevelController(self.vehicle_params, self.fsm_params)
        self.estimator_fn = estimator_fn

        ctrl_cfg = self.cfg["control"]
        self.physics_dt_s = float(ctrl_cfg["physics_dt_s"])
        self.substeps_per_policy_step = int(ctrl_cfg["substeps_per_policy_step"])
        self.max_normal_physics_steps = int(ctrl_cfg["max_normal_physics_steps"])
        self.max_total_physics_steps = int(ctrl_cfg["max_total_physics_steps"])

        suc_cfg = self.cfg["success"]
        self.min_boundary_clearance_m = float(suc_cfg["min_boundary_clearance_m"])
        self.max_position_error_m = float(suc_cfg["max_position_error_m"])
        self.max_heading_error_deg = float(suc_cfg["max_heading_error_deg"])
        self.max_heading_error_rad = math.radians(self.max_heading_error_deg)
        self.max_success_speed_mps = float(suc_cfg["max_speed_mps"])
        self.hold_trigger_steps = int(round(float(suc_cfg["hold_duration_s"]) / self.physics_dt_s))
        self.hold_verify_steps = int(
            round(float(suc_cfg["completion_sequence_verify_hold_s"]) / self.physics_dt_s)
        )
        self.hold_max_steps = int(round(float(suc_cfg["completion_sequence_max_s"]) / self.physics_dt_s))

        rew_cfg = self.cfg["reward"]
        self.gamma = float(rew_cfg["gamma"])
        self.use_pbrs = bool(rew_cfg["use_pbrs"])
        self.time_penalty_per_s = float(rew_cfg["time_penalty_per_s"])
        self.terminal_rewards: dict[str, float] = {
            k: float(v) for k, v in rew_cfg["terminal"].items()
        }
        pbrs_cfg = rew_cfg["pbrs"]
        self.pbrs_mode = str(pbrs_cfg.get("mode", "euclidean"))
        self.pbrs_pos_w = float(pbrs_cfg["position_weight"])
        self.pbrs_head_w = float(pbrs_cfg["heading_weight"])
        self.pbrs_cap = float(pbrs_cfg["potential_cap"])
        self.pbrs_stage_lx_m = float(pbrs_cfg.get("stage_lx_m", 5.35))
        self.pbrs_clearance_margin_m = float(pbrs_cfg.get("clearance_margin_m", 0.18))
        self.pbrs_clearance_weight = float(pbrs_cfg.get("clearance_weight", 2.2))
        self.pbrs_center_well_weight = float(pbrs_cfg.get("center_well_weight", 1.2))

        self.epsilon_m = float(self.cfg["geometry"]["epsilon_m"])
        self._scene_cache: dict[tuple[Any, ...], TargetBayCollisionScene] = {}

        # Active episode state
        self.target_bay_id: str = ""
        self.scene: TargetBayCollisionScene | None = None
        self.state: VehicleState = VehicleState()
        self.goal_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.est_success_hold_steps: int = 0
        self.gt_success_hold_steps: int = 0
        self.policy_steps: int = 0
        self.episode_done: bool = False
        self.had_collision_or_intrusion: bool = False
        self.last_step_safety_intervened: bool = False
        self.continuous_safety_steps: int = 0
        self._last_target_valid_timestamp_s: float = 0.0

    @property
    def continuous_safety_time_s(self) -> float:
        return self.continuous_safety_steps * self.physics_dt_s

    @property
    def est_success_hold_time_s(self) -> float:
        return self.est_success_hold_steps * self.physics_dt_s

    @property
    def gt_success_hold_time_s(self) -> float:
        return self.gt_success_hold_steps * self.physics_dt_s

    def reset(
        self,
        target_bay_id: str,
        initial_state: VehicleState,
        extra_obstacles: Iterable[ObstacleSpec] = (),
        scene: TargetBayCollisionScene | None = None,
    ) -> OperationalEstimate:
        if scene is not None:
            if scene.target_bay_id != target_bay_id:
                raise ValueError(f"Scene target_bay_id {scene.target_bay_id!r} != {target_bay_id!r}")
            self.scene = scene
        else:
            obs_tuple = tuple(extra_obstacles)
            cache_key = (
                target_bay_id,
                tuple((ob.id, ob.kind, ob.vertices.tobytes()) for ob in obs_tuple),
            )
            cached = self._scene_cache.get(cache_key)
            if cached is None:
                cached = TargetBayCollisionScene(
                    layout=self.layout,
                    target_bay_id=target_bay_id,
                    vehicle_params=self.vehicle_params,
                    extra_obstacles=obs_tuple,
                    epsilon_m=self.epsilon_m,
                )
                if len(self._scene_cache) < 256:
                    self._scene_cache[cache_key] = cached
            self.scene = cached

        self.target_bay_id = target_bay_id
        self.state = initial_state.copy()
        self.goal_pose = self.scene.target_bay.goal_rear_axle_pose(self.vehicle_params)

        # v1.8 Section 5.3: Never spawn an invalid initial state that already collides or intrudes!
        init_verdict = self.scene.check_state(self.state)
        if init_verdict.violated:
            raise ValueError(
                f"Invalid initial state for bay {target_bay_id}: violates {init_verdict.violation_type.value} "
                f"(entity={init_verdict.entity_id})"
            )

        self.controller.reset(self.state)
        self.est_success_hold_steps = 0
        self.gt_success_hold_steps = 0
        self.policy_steps = 0
        self.episode_done = False
        self.had_collision_or_intrusion = False
        self.last_step_safety_intervened = False
        self.continuous_safety_steps = 0
        self._last_target_valid_timestamp_s = 0.0
        return self.get_operational_estimate()

    def get_operational_estimate(self) -> OperationalEstimate:
        assert self.scene is not None
        bay = self.scene.target_bay
        now_s = self.controller.elapsed_time_s
        if self.estimator_fn is not None:
            est = self.estimator_fn(self.state, bay, self.vehicle_params)
            if est.target_tracking_valid:
                self._last_target_valid_timestamp_s = est.last_target_obs_timestamp_s
            return est
        self._last_target_valid_timestamp_s = now_s
        gx, gy, gth = self.goal_pose
        return OperationalEstimate(
            x=self.state.x,
            y=self.state.y,
            theta=self.state.theta,
            v=self.state.v,
            delta=self.state.delta,
            goal_x=gx,
            goal_y=gy,
            goal_theta=gth,
            target_bay_vertices=bay.vertices,
            target_tracking_valid=True,
            pos_uncertainty_xy_m=(0.0, 0.0),
            heading_uncertainty_rad=0.0,
            uncertainty_valid=True,
            uncertainty_within_bounds=True,
            current_time_s=now_s,
            last_target_obs_timestamp_s=now_s,
            obstacle_loc_timestamp_s=now_s,
            control_feedback_timestamp_s=now_s,
            perceived_obstacle_polygons=tuple(ob.vertices for ob in self.scene.obstacle_specs),
        )

    def evaluate_gt_success_instant(self, state: VehicleState | None = None) -> SuccessCheckDetail:
        assert self.scene is not None
        st = self.state if state is None else state
        gx, gy, gth = self.goal_pose
        pos_err = math.hypot(st.x - gx, st.y - gy)
        head_err_rad = abs(wrap_angle(st.theta - gth))
        head_err_deg = math.degrees(head_err_rad)
        in_bay, clearance_m = self.scene.target_bay_containment_clearance(st)
        spd = abs(st.v)

        ok = (
            (not self.had_collision_or_intrusion)
            and in_bay
            and (clearance_m >= self.min_boundary_clearance_m - 1e-9)
            and (pos_err <= self.max_position_error_m + 1e-9)
            and (head_err_rad <= self.max_heading_error_rad + 1e-9)
            and (spd <= self.max_success_speed_mps + 1e-9)
        )
        return SuccessCheckDetail(
            all_satisfied=ok,
            in_bay=in_bay,
            boundary_clearance_m=clearance_m,
            position_error_m=pos_err,
            heading_error_deg=head_err_deg,
            speed_mps=spd,
        )

    def evaluate_estimated_success_instant(self, est: OperationalEstimate | None = None) -> SuccessCheckDetail:
        op = self.get_operational_estimate() if est is None else est
        pos_err = math.hypot(op.x - op.goal_x, op.y - op.goal_y)
        head_err_rad = abs(wrap_angle(op.theta - op.goal_theta))
        head_err_deg = math.degrees(head_err_rad)
        spd = abs(op.v)

        est_state = VehicleState(x=op.x, y=op.y, theta=op.theta, v=op.v, delta=op.delta)
        est_body = shapely.Polygon(body_polygon(est_state, self.vehicle_params))
        est_bay_poly = shapely.Polygon(op.target_bay_vertices)
        if shapely.covers(est_bay_poly, est_body):
            in_bay = True
            clearance_m = float(est_bay_poly.boundary.distance(est_body))
        else:
            in_bay = False
            clearance_m = 0.0

        ok = (
            bool(op.target_tracking_valid)
            and bool(op.uncertainty_valid)
            and bool(op.uncertainty_within_bounds)
            and in_bay
            and (clearance_m >= self.min_boundary_clearance_m - 1e-9)
            and (pos_err <= self.max_position_error_m + 1e-9)
            and (head_err_rad <= self.max_heading_error_rad + 1e-9)
            and (spd <= self.max_success_speed_mps + 1e-9)
        )
        return SuccessCheckDetail(
            all_satisfied=ok,
            in_bay=in_bay,
            boundary_clearance_m=clearance_m,
            position_error_m=pos_err,
            heading_error_deg=head_err_deg,
            speed_mps=spd,
        )

    def current_phi(self, state: VehicleState | None = None) -> float:
        st = self.state if state is None else state
        gx, gy, gth = self.goal_pose
        if self.pbrs_mode == "entrance_funnel":
            clr = float(self.scene.exact_clearance_m(st)) if self.scene is not None else 1.0
            return compute_entrance_funnel_phi(
                st.x,
                st.y,
                st.theta,
                gx,
                gy,
                gth,
                forbidden_clearance_m=clr,
                pos_weight=self.pbrs_pos_w,
                heading_weight=self.pbrs_head_w,
                cap=self.pbrs_cap,
                stage_lx_m=self.pbrs_stage_lx_m,
                clearance_margin_m=self.pbrs_clearance_margin_m,
                clearance_weight=self.pbrs_clearance_weight,
                center_well_weight=self.pbrs_center_well_weight,
            )
        return compute_potential_phi(
            st.x,
            st.y,
            st.theta,
            gx,
            gy,
            gth,
            pos_weight=self.pbrs_pos_w,
            heading_weight=self.pbrs_head_w,
            cap=self.pbrs_cap,
        )

    def _compute_reward(
        self,
        phi_before: float,
        terminated: bool,
        outcome: str,
        dt_total_s: float,
    ) -> RewardBreakdown:
        r_term = float(self.terminal_rewards[outcome]) if outcome in self.terminal_rewards else 0.0
        r_time = self.time_penalty_per_s * float(dt_total_s)

        if not self.use_pbrs:
            phi_after = 0.0 if terminated else self.current_phi()
            r_shape = 0.0
        else:
            if terminated:
                # v1.8 Section 13.3: On real termination, next-state potential is 0 -> F_terminal = -Phi(s)
                phi_after = 0.0
                r_shape = -phi_before
            else:
                # Non-terminal or learning timeout (truncated=True): retain final state's Phi(s')
                phi_after = self.current_phi()
                r_shape = self.gamma * phi_after - phi_before

        total = r_term + r_time + r_shape
        return RewardBreakdown(
            total=total,
            terminal=r_term,
            time=r_time,
            shaping=r_shape,
            phi_before=phi_before,
            phi_after=phi_after,
        )

    def step(
        self,
        raw_action: tuple[float, float] | np.ndarray | list[float],
        safety_ebrake_fn: Callable[[VehicleState, int], bool] | None = None,
    ) -> SimStepResult:
        """Execute one 10Hz policy step (with embedded PARKING_COMPLETED_HOLD when triggered)."""
        if self.scene is None:
            raise RuntimeError("CoreParkingSimulator.reset() must be called before step()")
        if self.episode_done:
            raise RuntimeError("Episode already finished; call reset() before stepping again")

        phi_before = self.current_phi(self.state)
        self.policy_steps += 1
        self.controller.submit_policy_action(raw_action, record_history=True)

        traces: list[ActionTrace] = []
        normal_substeps = 0
        hold_substeps = 0
        entered_hold = False
        terminated = False
        truncated = False
        outcome = "running"
        last_verdict = CollisionVerdict(violated=False, violation_type=ViolationType.NONE)

        step_safety_intervened = False

        for sub_idx in range(self.substeps_per_policy_step):
            s_prev = self.state.copy()
            if safety_ebrake_fn is not None:
                ebrake = True if step_safety_intervened else bool(safety_ebrake_fn(self.state, sub_idx))
            else:
                ebrake = None
            tr = self.controller.step_substep(self.state, safety_ebrake=ebrake)
            traces.append(tr)
            normal_substeps += 1
            if self.controller.emergency_brake:
                step_safety_intervened = True
                self.continuous_safety_steps += 1
            else:
                self.continuous_safety_steps = 0

            # 1) Priority 1: GT Swept Collision & Intrusion check (v1.8 Section 7 & 13.1)
            verdict = self.scene.check_swept_substep(s_prev, self.state)
            last_verdict = verdict
            if verdict.violated:
                self.had_collision_or_intrusion = True
                terminated = True
                outcome = verdict.violation_type.value
                break

            # 2) Update GT and Estimated success timers independently (Section 8 & 12.1)
            gt_detail = self.evaluate_gt_success_instant(self.state)
            if gt_detail.all_satisfied:
                self.gt_success_hold_steps += 1
            else:
                self.gt_success_hold_steps = 0

            est_detail = self.evaluate_estimated_success_instant()
            if est_detail.all_satisfied:
                self.est_success_hold_steps += 1
            else:
                self.est_success_hold_steps = 0

            # 3) Check PARKING_COMPLETED_HOLD trigger (must trigger at or before 90.00s = 9,000 physics steps)
            if (
                self.est_success_hold_steps >= self.hold_trigger_steps
                and self.controller.physics_steps <= self.max_normal_physics_steps
            ):
                entered_hold = True
                terminated, outcome, hold_substeps, last_verdict, hold_traces = (
                    self._run_parking_completed_hold()
                )
                traces.extend(hold_traces)
                break

            # 4) Check 90.00s normal policy control time limit (Section 12.4 & 14)
            if self.controller.physics_steps >= self.max_normal_physics_steps:
                truncated = True
                outcome = "timeout"
                break

        self.last_step_safety_intervened = step_safety_intervened
        dt_executed_s = normal_substeps * self.physics_dt_s
        dt_hold_s = hold_substeps * self.physics_dt_s
        dt_total_s = dt_executed_s + dt_hold_s

        rb = self._compute_reward(
            phi_before=phi_before,
            terminated=terminated,
            outcome=outcome,
            dt_total_s=dt_total_s,
        )
        if terminated or truncated:
            self.episode_done = True

        return SimStepResult(
            terminated=terminated,
            truncated=truncated,
            outcome=outcome,
            reward=rb.total,
            reward_breakdown=rb,
            dt_executed_s=dt_executed_s,
            dt_hold_s=dt_hold_s,
            dt_total_s=dt_total_s,
            entered_completed_hold=entered_hold,
            collision_verdict=last_verdict,
            gt_success_detail=self.evaluate_gt_success_instant(self.state),
            est_success_detail=self.evaluate_estimated_success_instant(),
            traces=traces,
        )

    def _run_parking_completed_hold(
        self,
    ) -> tuple[bool, str, int, CollisionVerdict, list[ActionTrace]]:
        """Execute Section 12.2 PARKING_COMPLETED_HOLD inside step() without extra policy buffer entries."""
        assert self.scene is not None
        self.controller.enter_completed_hold(self.state)

        hold_traces: list[ActionTrace] = []
        hold_substeps = 0
        verify_est_streak = 0
        verify_gt_streak = 0
        last_verdict = CollisionVerdict(violated=False, violation_type=ViolationType.NONE)

        max_allowed = min(
            self.hold_max_steps,
            self.max_total_physics_steps - self.controller.physics_steps,
        )
        for _ in range(max_allowed):
            s_prev = self.state.copy()
            tr = self.controller.step_substep(self.state)
            hold_traces.append(tr)
            hold_substeps += 1

            # Collision & intrusion check continues during completion sequence and overrides all outcomes!
            verdict = self.scene.check_swept_substep(s_prev, self.state)
            last_verdict = verdict
            if verdict.violated:
                self.had_collision_or_intrusion = True
                return (True, verdict.violation_type.value, hold_substeps, verdict, hold_traces)

            gt_ok = self.evaluate_gt_success_instant(self.state).all_satisfied
            est_ok = self.evaluate_estimated_success_instant().all_satisfied

            if gt_ok:
                self.gt_success_hold_steps += 1
            else:
                self.gt_success_hold_steps = 0

            if est_ok:
                self.est_success_hold_steps += 1
                verify_est_streak += 1
                verify_gt_streak = (verify_gt_streak + 1) if gt_ok else 0
            else:
                self.est_success_hold_steps = 0
                verify_est_streak = 0
                verify_gt_streak = 0

            if verify_est_streak >= self.hold_verify_steps:
                # Estimated completion declared! Check whether GT conditions held throughout verification window.
                if (
                    not self.had_collision_or_intrusion
                    and verify_gt_streak >= self.hold_verify_steps
                    and self.gt_success_hold_steps >= self.hold_verify_steps
                ):
                    return (True, "success", hold_substeps, last_verdict, hold_traces)
                return (True, "false_completion", hold_substeps, last_verdict, hold_traces)

        return (True, "completion_hold_failure", hold_substeps, last_verdict, hold_traces)


def audit_all_bays_feasibility(
    cfg: dict[str, Any] | None = None,
    layout: ParkingLotLayout | None = None,
) -> dict[str, Any]:
    """Audit geometric feasibility of all bays in the parking lot (v1.8 Section 11 & 25 Step 3)."""
    loaded_cfg = load_v18_config(cfg)
    vp = VehicleParams.from_config(loaded_cfg)
    lot = layout if layout is not None else ParkingLotLayout.load(loaded_cfg)
    min_clr = float(loaded_cfg["success"]["min_boundary_clearance_m"])
    eps = float(loaded_cfg["geometry"]["epsilon_m"])

    req_width_m = vp.width_m + 2.0 * min_clr
    req_depth_m = vp.length_m + 2.0 * min_clr

    aisle_union = shapely.union_all([shapely.Polygon(p) for p in lot.aisle_polygons])

    records: list[dict[str, Any]] = []
    counts_by_category: dict[str, int] = {}

    for bay in lot.bays:
        scene = TargetBayCollisionScene(lot, bay.id, vp, epsilon_m=eps)
        goal_state = bay.goal_vehicle_state(vp)
        in_bay, bay_clr = scene.target_bay_containment_clearance(goal_state)
        verdict = scene.check_state(goal_state)
        width_ok = bay.width_m >= req_width_m - 1e-9
        depth_ok = bay.depth_m >= req_depth_m - 1e-9
        entrance_aisle_contact_m = float(scene.target_bay_poly.boundary.intersection(aisle_union).length)

        goal_body_feasible = bool(
            width_ok and depth_ok and in_bay and (bay_clr >= min_clr - 1e-9) and (not verdict.violated)
        )

        if not goal_body_feasible:
            category = "geometrically_impossible"
        elif bay.parking_style == "parallel":
            category = "excluded_parallel_bay"
        elif bay.catalog_state != "selectable":
            if "특수" in bay.catalog_reason:
                category = "excluded_special_bay"
            else:
                category = "unverified_aisle_access"
        else:
            category = "feasible_rear_target"

        counts_by_category[category] = counts_by_category.get(category, 0) + 1
        records.append(
            {
                "bay_id": bay.id,
                "parking_style": bay.parking_style,
                "catalog_state": bay.catalog_state,
                "catalog_reason": bay.catalog_reason,
                "width_m": round(bay.width_m, 4),
                "depth_m": round(bay.depth_m, 4),
                "required_width_m": round(req_width_m, 4),
                "required_depth_m": round(req_depth_m, 4),
                "width_ok": width_ok,
                "depth_ok": depth_ok,
                "full_body_inside_bay": in_bay,
                "goal_boundary_clearance_m": round(bay_clr, 4),
                "goal_collision_free": not verdict.violated,
                "entrance_aisle_contact_m": round(entrance_aisle_contact_m, 4),
                "goal_body_feasible": goal_body_feasible,
                "category": category,
            }
        )

    return {
        "vehicle_length_m": vp.length_m,
        "vehicle_width_m": vp.width_m,
        "min_boundary_clearance_m": min_clr,
        "required_bay_width_m": round(req_width_m, 4),
        "required_bay_depth_m": round(req_depth_m, 4),
        "total_bays": len(records),
        "counts_by_category": counts_by_category,
        "feasible_rear_target_ids": [r["bay_id"] for r in records if r["category"] == "feasible_rear_target"],
        "geometrically_impossible_ids": [
            r["bay_id"] for r in records if r["category"] == "geometrically_impossible"
        ],
        "unverified_or_excluded_ids": [
            r["bay_id"]
            for r in records
            if r["category"] not in ("feasible_rear_target", "geometrically_impossible")
        ],
        "bays": records,
    }
