"""v1.8 Sections 8, 12.2, 14 & 23: Zero-GT MORAI Operational Parking Runtime, Wire Protocol Adapter, and Stage 6 Domain Perturbations."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Callable

import numpy as np
import shapely

from parking_v18.config import load_v18_config
from parking_v18.controllers.gear_fsm import GearFSMParams, LowLevelController
from parking_v18.envs.core_sim import OperationalEstimate
from parking_v18.geometry.collision import TargetBayCollisionScene
from parking_v18.geometry.lot_map import ObstacleSpec, ParkingBay, ParkingLotLayout
from parking_v18.perception.observation import ObservationBuilder
from parking_v18.safety.monitor import PredictiveSafetyMonitor, SafetyMonitorConfig
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, body_polygon, wrap_angle


@dataclass(frozen=True)
class MoraiWireConfig:
    """Verified MORAI UDP / ROS 2 ego control wire mapping for 2016 Hyundai Ioniq (`mgeo_local`)."""

    frame_id: str = "mgeo_local"
    command_udp_port: int = 9093
    status_udp_port: int = 9094
    wire_gear_park: int = 1
    wire_gear_reverse: int = 2
    wire_gear_neutral: int = 3
    wire_gear_drive: int = 4
    steer_command_sign: int = -1
    kp_accel: float = 0.85
    kp_brake: float = 1.10


@dataclass(frozen=True)
class MoraiWireCommand:
    """Low-level MORAI actuator packet produced at 100 Hz without Ground Truth."""

    wire_gear: int
    accel_norm: float
    brake_norm: float
    steer_wire_rad: float
    operational_status: str  # "ACTIVE" | "COMPLETED_HOLD" | "COMPLETED_REPORTED" | "TIMEOUT_SAFE_STOP"
    safety_intervened: bool
    fsm_state: str


@dataclass(frozen=True)
class Stage6DomainPerturbationConfig:
    """Candidate MORAI perception, localization, occlusion, and timing perturbations for Stage 6 2D adaptation."""

    pos_noise_std_m: float = 0.010
    heading_noise_std_deg: float = 0.25
    speed_noise_std_mps: float = 0.008
    reported_pos_unc_m: float = 0.010
    reported_heading_unc_deg: float = 0.30
    camera_dropout_inside_dist_m: float = 1.80
    occluded_ray_indices: tuple[int, ...] = (19, 20, 21, 27, 28, 29)
    occluded_ray_visible_m: float = 3.20
    obstacle_loc_age_s: float = 0.03
    control_feedback_age_s: float = 0.02
    command_delay_substeps: int = 2
    safety_margin_m: float = 0.015
    safety_reaction_delay_s: float = 0.04


class Stage6OperationalEstimator:
    """Picklable Stage 6 operational estimator injecting localization noise, bay camera dropout, LiDAR occlusion, and sensor latency.

    Never alters Ground Truth physics or GT collision/success verdicts; affects ONLY OperationalEstimate seen by policy,
    PredictiveSafetyMonitor, and PARKING_COMPLETED_HOLD trigger/verification.
    """

    def __init__(
        self,
        domain_cfg: Stage6DomainPerturbationConfig | None = None,
        seed: int = 20261212,
    ) -> None:
        self.dcfg = domain_cfg if domain_cfg is not None else Stage6DomainPerturbationConfig()
        self.seed = int(seed)
        self._rng: np.random.Generator | None = None
        self._last_camera_obs_time_s: float = 0.0
        self._cached_bay_verts: np.ndarray | None = None
        self._cached_goal_pose: tuple[float, float, float] | None = None
        self._last_bay_id: str | None = None
        self._sim_ref: Any = None

    def bind_simulator(self, sim: Any) -> None:
        self._sim_ref = sim

    def _ensure_rng(self) -> np.random.Generator:
        if self._rng is None:
            self._rng = np.random.default_rng(self.seed)
        return self._rng

    def __call__(self, gt_state: VehicleState, target_bay: ParkingBay, vp: VehicleParams) -> OperationalEstimate:
        rng = self._ensure_rng()
        cur_t = float(self._sim_ref.controller.elapsed_time_s) if self._sim_ref is not None else 0.0

        if self._last_bay_id != target_bay.id or cur_t <= 1e-6:
            self._last_bay_id = target_bay.id
            self._last_camera_obs_time_s = cur_t
            self._cached_bay_verts = None
            self._cached_goal_pose = None

        gx_gt, gy_gt, gth_gt = target_bay.goal_rear_axle_pose(vp)
        dist_to_goal = math.hypot(gt_state.x - gx_gt, gt_state.y - gy_gt)

        # Update camera bay observation only when outside close rear blind-zone; otherwise track via map memory (Ch. 8.2)
        if dist_to_goal > self.dcfg.camera_dropout_inside_dist_m or self._cached_bay_verts is None:
            self._last_camera_obs_time_s = cur_t
            bay_jit = rng.normal(0.0, 0.004, size=(1, 2))
            self._cached_bay_verts = np.asarray(target_bay.vertices, dtype=np.float64) + bay_jit
            self._cached_goal_pose = (
                gx_gt + float(bay_jit[0, 0]),
                gy_gt + float(bay_jit[0, 1]),
                wrap_angle(gth_gt + float(rng.normal(0.0, math.radians(0.10)))),
            )

        est_x = gt_state.x + float(rng.normal(0.0, self.dcfg.pos_noise_std_m))
        est_y = gt_state.y + float(rng.normal(0.0, self.dcfg.pos_noise_std_m))
        est_th = wrap_angle(gt_state.theta + float(rng.normal(0.0, math.radians(self.dcfg.heading_noise_std_deg))))
        est_v = (
            0.0
            if abs(gt_state.v) <= 0.015
            else gt_state.v + float(rng.normal(0.0, self.dcfg.speed_noise_std_mps))
        )

        # Partial LiDAR occlusion array (48 center rays): finite visible range sets validity=0 if unobstructed up to limit (Ch. 9.6)
        vis_center = np.full(48, 100.0, dtype=np.float64)
        for occ_idx in self.dcfg.occluded_ray_indices:
            if 0 <= occ_idx < 48:
                vis_center[occ_idx] = self.dcfg.occluded_ray_visible_m

        perceived_polys: tuple[np.ndarray, ...] = ()
        if self._sim_ref is not None and self._sim_ref.scene is not None:
            perceived_polys = tuple(ob.vertices.copy() for ob in self._sim_ref.scene.obstacle_specs)

        assert self._cached_goal_pose is not None and self._cached_bay_verts is not None
        return OperationalEstimate(
            x=est_x,
            y=est_y,
            theta=est_th,
            v=est_v,
            delta=gt_state.delta,
            goal_x=self._cached_goal_pose[0],
            goal_y=self._cached_goal_pose[1],
            goal_theta=self._cached_goal_pose[2],
            target_bay_vertices=self._cached_bay_verts.copy(),
            target_tracking_valid=True,
            pos_uncertainty_xy_m=(self.dcfg.reported_pos_unc_m, self.dcfg.reported_pos_unc_m),
            heading_uncertainty_rad=math.radians(self.dcfg.reported_heading_unc_deg),
            uncertainty_valid=True,
            uncertainty_within_bounds=True,
            current_time_s=cur_t,
            last_target_obs_timestamp_s=self._last_camera_obs_time_s,
            obstacle_loc_timestamp_s=max(0.0, cur_t - self.dcfg.obstacle_loc_age_s),
            control_feedback_timestamp_s=max(0.0, cur_t - self.dcfg.control_feedback_age_s),
            perceived_obstacle_polygons=perceived_polys,
            center_ray_visible_range_m=vis_center,
            contour_sensor_visible_range_m=None,
        )


class MoraiOperationalParkingRuntime:
    """Operational MORAI deployment adapter (10Hz policy + 100Hz controller/SafetyMonitor/PARKING_COMPLETED_HOLD).

    Strictly enforces v1.8 Chapters 8, 12.2, 14, and 23:
      - Uses deterministic policy action (`deterministic=True`).
      - Uses ZERO Ground Truth inputs: operates purely on `OperationalEstimate` + static parking lot map.
      - Enforces `PARKING_COMPLETED_HOLD` (0.50s estimated entry -> brake & steer hold -> 0.50s estimated stop confirmation).
      - Enforces 90.0s operational time limit -> safe brake stop & `TIMEOUT_SAFE_STOP` failure report to upper module.
    """

    def __init__(
        self,
        policy_predict_fn: Callable[[np.ndarray, bool], np.ndarray],
        cfg: dict[str, Any] | None = None,
        layout: ParkingLotLayout | None = None,
        wire_cfg: MoraiWireConfig | None = None,
        safety_cfg: SafetyMonitorConfig | None = None,
    ) -> None:
        self.cfg = load_v18_config(cfg)
        self.vp = VehicleParams.from_config(self.cfg)
        self.fp = GearFSMParams.from_config(self.cfg)
        self.layout = layout if layout is not None else ParkingLotLayout.load(self.cfg)
        self.wire_cfg = wire_cfg if wire_cfg is not None else MoraiWireConfig()
        self.policy_predict_fn = policy_predict_fn

        self.obs_builder = ObservationBuilder(self.cfg, self.vp, self.fp)
        self.controller = LowLevelController(self.vp, self.fp)
        self.safety_monitor = PredictiveSafetyMonitor(
            self.vp,
            safety_cfg
            if safety_cfg is not None
            else SafetyMonitorConfig(enabled=True, safety_margin_m=0.015, reaction_delay_s=0.04),
        )

        suc = self.cfg["success"]
        self.min_clr_m = float(suc["min_boundary_clearance_m"])
        self.max_pos_err_m = float(suc["max_position_error_m"])
        self.max_hdg_err_deg = float(suc["max_heading_error_deg"])
        self.max_spd_mps = float(suc["max_speed_mps"])
        self.hold_trigger_s = float(suc["hold_duration_s"])
        self.verify_hold_s = float(suc["completion_sequence_verify_hold_s"])
        self.hold_max_s = float(suc["completion_sequence_max_s"])
        self.max_operational_time_s = float(self.cfg["control"]["max_policy_time_s"])
        self.physics_dt_s = float(self.cfg["control"]["physics_dt_s"])

        self.scene: TargetBayCollisionScene | None = None
        self.est_hold_timer_s: float = 0.0
        self.verify_timer_s: float = 0.0
        self.in_hold_elapsed_s: float = 0.0
        self.operational_status: str = "ACTIVE"
        self.current_policy_action: tuple[float, float] = (0.0, 0.0)
        self.last_safety_intervened: bool = False
        self.continuous_safety_s: float = 0.0

    def reset_mission(self, target_bay_id: str, initial_state: VehicleState | None = None, initial_engaged_gear: int = -1) -> None:
        self.scene = TargetBayCollisionScene(
            self.layout,
            target_bay_id,
            self.vp,
            epsilon_m=float(self.cfg["geometry"]["epsilon_m"]),
        )
        init_st = (
            initial_state.copy()
            if initial_state is not None
            else VehicleState(x=0.0, y=0.0, theta=0.0, v=0.0, delta=0.0, engaged_gear=initial_engaged_gear)
        )
        self.controller.reset(init_st)
        self.est_hold_timer_s = 0.0
        self.verify_timer_s = 0.0
        self.in_hold_elapsed_s = 0.0
        self.operational_status = "ACTIVE"
        self.current_policy_action = (0.0, 0.0)
        self.last_safety_intervened = False
        self.continuous_safety_s = 0.0

    def _check_estimated_success(self, est: OperationalEstimate) -> bool:
        assert self.scene is not None
        if not est.target_tracking_valid or not est.uncertainty_valid or not est.uncertainty_within_bounds:
            return False
        est_st = VehicleState(x=est.x, y=est.y, theta=est.theta, v=est.v, delta=est.delta)
        est_body = shapely.Polygon(body_polygon(est_st, self.vp))
        est_bay = shapely.Polygon(est.target_bay_vertices)
        in_bay = bool(shapely.covers(est_bay, est_body))
        clr = float(est_bay.boundary.distance(est_body)) if in_bay else -1.0
        pos_err = math.hypot(est.x - est.goal_x, est.y - est.goal_y)
        hdg_err = abs(math.degrees(wrap_angle(est.theta - est.goal_theta)))
        return (
            in_bay
            and clr >= self.min_clr_m - 1e-9
            and pos_err <= self.max_pos_err_m + 1e-9
            and hdg_err <= self.max_hdg_err_deg + 1e-9
            and abs(est.v) <= self.max_spd_mps + 1e-9
        )

    def build_observation(self, est: OperationalEstimate, engaged_gear: int) -> np.ndarray:
        assert self.scene is not None
        allowed = self.scene.map_allowed_region
        obs = self.obs_builder.build(
            estimate=est,
            controller=self.controller,
            forbidden_boundary_segments=self.scene.forbidden_boundary_segments,
            map_allowed_contains_point_fn=lambda px, py: bool(shapely.covers(allowed, shapely.Point(px, py))),
            est_success_hold_time_s=self.est_hold_timer_s,
            prev_safety_intervened=self.last_safety_intervened,
            continuous_safety_time_s=self.continuous_safety_s,
        )
        return self.obs_builder.populate_gear_one_hots_and_validate(
            obs,
            engaged_gear=engaged_gear,
            controller=self.controller,
        )

    def step_policy_10hz(self, est: OperationalEstimate, engaged_gear: int) -> tuple[float, float]:
        """Compute deterministic 10 Hz policy action from operational estimate (muted once in COMPLETED_HOLD or terminal)."""
        if self.operational_status != "ACTIVE":
            self.current_policy_action = (0.0, 0.0)
            return (0.0, 0.0)
        obs = self.build_observation(est, engaged_gear)
        act = np.asarray(self.policy_predict_fn(obs, True), dtype=np.float64).reshape(2)
        act_clipped = (float(np.clip(act[0], -1.0, 1.0)), float(np.clip(act[1], -1.0, 1.0)))
        self.controller.submit_policy_action(act_clipped, record_history=True)
        self.current_policy_action = act_clipped
        return act_clipped

    def step_control_100hz(
        self,
        est: OperationalEstimate,
        actual_state_feedback: VehicleState,
        mutate_state_in_place: bool = False,
    ) -> MoraiWireCommand:
        """Execute one 100 Hz control tick returning MORAI UDP/ROS2 wire command packet."""
        assert self.scene is not None
        work_state = actual_state_feedback if mutate_state_in_place else actual_state_feedback.copy()

        if self.operational_status in ("COMPLETED_REPORTED", "TIMEOUT_SAFE_STOP", "HOLD_FAILED_SAFE_STOP"):
            return MoraiWireCommand(
                wire_gear=self.wire_cfg.wire_gear_park,
                accel_norm=0.0,
                brake_norm=1.0,
                steer_wire_rad=float(self.wire_cfg.steer_command_sign * work_state.delta),
                operational_status=self.operational_status,
                safety_intervened=False,
                fsm_state=self.controller.fsm_state.name,
            )

        # Operational timeout check (90.0s before entering hold -> safe stop & report failure per Ch. 14)
        if self.operational_status == "ACTIVE" and self.controller.elapsed_time_s >= self.max_operational_time_s - 1e-9:
            self.operational_status = "TIMEOUT_SAFE_STOP"
            return MoraiWireCommand(
                wire_gear=self.wire_cfg.wire_gear_park,
                accel_norm=0.0,
                brake_norm=1.0,
                steer_wire_rad=float(self.wire_cfg.steer_command_sign * work_state.delta),
                operational_status=self.operational_status,
                safety_intervened=True,
                fsm_state=self.controller.fsm_state.name,
            )

        cur_spd_mag = abs(work_state.v)
        if self.operational_status == "ACTIVE":
            av, ad = self.current_policy_action
            req_v = (
                0.0
                if abs(av) < self.fp.command_deadzone
                else (av * self.vp.max_forward_speed_mps if av > 0 else av * self.vp.max_reverse_speed_mps)
            )
            req_d = ad * self.vp.max_steer_rad
            ebrake = self.safety_monitor.should_emergency_brake(
                estimate=est,
                requested_speed_mps=req_v,
                requested_steer_rad=req_d,
                engaged_gear=work_state.engaged_gear,
                # A caller may give the monitor a separate region (MORAI live runner: bounded
                # intrusion into neighbouring bays); observations keep the strict map region.
                map_allowed_region=(self.scene.safety_allowed_region
                                    if getattr(self.scene, "safety_allowed_region", None) is not None
                                    else self.scene.map_allowed_region),
            )
            self.last_safety_intervened = ebrake
            self.continuous_safety_s = (self.continuous_safety_s + self.physics_dt_s) if ebrake else 0.0

            trace = self.controller.step_substep(work_state, safety_ebrake=ebrake)

            if self._check_estimated_success(est):
                self.est_hold_timer_s += self.physics_dt_s
            else:
                self.est_hold_timer_s = 0.0

            if self.est_hold_timer_s >= self.hold_trigger_s - 1e-9:
                self.controller.enter_completed_hold(work_state)
                self.operational_status = "COMPLETED_HOLD"
                self.verify_timer_s = 0.0
                self.in_hold_elapsed_s = 0.0
        else:
            # COMPLETED_HOLD execution (Ch. 12.2)
            ebrake = False
            trace = self.controller.step_substep(work_state, safety_ebrake=False)
            self.in_hold_elapsed_s += self.physics_dt_s
            if self._check_estimated_success(est):
                self.verify_timer_s += self.physics_dt_s
            else:
                self.verify_timer_s = 0.0

            if self.verify_timer_s >= self.verify_hold_s - 1e-9:
                self.operational_status = "COMPLETED_REPORTED"
            elif self.in_hold_elapsed_s >= self.hold_max_s - 1e-9:
                self.operational_status = "HOLD_FAILED_SAFE_STOP"

        # Convert low-level applied target speed (m/s) & steer (rad) to MORAI wire packet
        wire_gear = (
            self.wire_cfg.wire_gear_park
            if self.operational_status == "COMPLETED_REPORTED"
            else (
                self.wire_cfg.wire_gear_drive
                if trace.engaged_gear == 1
                else self.wire_cfg.wire_gear_reverse
            )
        )
        tgt_spd_mag = abs(trace.applied_command[0])

        if self.operational_status != "ACTIVE" or ebrake or tgt_spd_mag <= 1e-4:
            accel_norm = 0.0
            brake_norm = 1.0 if (cur_spd_mag > 0.01 or self.operational_status != "ACTIVE" or ebrake) else 0.35
        else:
            spd_err = tgt_spd_mag - cur_spd_mag
            if spd_err >= 0.0:
                accel_norm = float(np.clip(self.wire_cfg.kp_accel * spd_err, 0.0, 1.0))
                brake_norm = 0.0
            else:
                accel_norm = 0.0
                brake_norm = float(np.clip(self.wire_cfg.kp_brake * (-spd_err), 0.0, 1.0))

        steer_wire = float(self.wire_cfg.steer_command_sign * trace.applied_command[1])
        return MoraiWireCommand(
            wire_gear=wire_gear,
            accel_norm=round(accel_norm, 4),
            brake_norm=round(brake_norm, 4),
            steer_wire_rad=round(steer_wire, 6),
            operational_status=self.operational_status,
            safety_intervened=bool(ebrake),
            fsm_state=self.controller.fsm_state.name,
        )
