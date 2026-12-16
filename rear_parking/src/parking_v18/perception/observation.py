"""v1.8 Observation space (207 base / 216 extended / 218 + 3*L_q full), raycasting, fixed normalization, and mirror symmetry."""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Callable

import numpy as np

from parking_v18.config import DEFAULT_CONFIG_PATH
from parking_v18.controllers.gear_fsm import GearFSMParams, LowLevelController
from parking_v18.envs.core_sim import OperationalEstimate
from parking_v18.geometry.reference_numpy import point_in_ring_inclusive
from parking_v18.vehicle.kinematics import VehicleParams, wrap_angle


@dataclass(frozen=True)
class ObsFieldSpec:
    name: str
    start: int
    dim: int
    low: float
    high: float
    section: str  # "base_207" | "extended_9" | "delay_ext"
    description: str

    @property
    def end(self) -> int:
        return self.start + self.dim

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "start": self.start,
            "end": self.end,
            "dim": self.dim,
            "low": self.low,
            "high": self.high,
            "section": self.section,
            "description": self.description,
        }


def build_obs_schema(max_queue_len_Lq: int = 0) -> list[ObsFieldSpec]:
    """Return authoritative v1.8 observation schema of total dimension 218 + 3 * L_q."""
    if max_queue_len_Lq < 0:
        raise ValueError(f"max_queue_len_Lq must be >= 0, got {max_queue_len_Lq}")

    specs: list[ObsFieldSpec] = []
    idx = 0

    def _add(name: str, dim: int, low: float, high: float, section: str, desc: str) -> None:
        nonlocal idx
        specs.append(
            ObsFieldSpec(
                name=name,
                start=idx,
                dim=dim,
                low=low,
                high=high,
                section=section,
                description=desc,
            )
        )
        idx += dim

    # Section 9.1 Base Observation: 207 dims
    _add("target_rel_pos_xy", 2, -3.0, 3.0, "base_207", "목표 상대 위치 dx, dy (/15m)")
    _add("target_rel_heading_sincos", 2, -1.0, 1.0, "base_207", "목표 상대 방향 sin, cos")
    _add("target_bay_corners_rel_xy", 8, -3.0, 3.0, "base_207", "목표 주차칸 네 꼭짓점 [EL, RL, RR, ER] 상대 좌표 (/15m)")
    _add("actual_speed_and_steer", 2, -1.0, 1.0, "base_207", "실제 속도(/1.5m/s) 및 조향각(/max_steer)")
    _add("engaged_gear_onehot", 2, 0.0, 1.0, "base_207", "현재 체결 기어 One-hot [D(+1), R(-1)]")
    _add("requested_gear_onehot", 3, 0.0, 1.0, "base_207", "요청 기어 One-hot [D(+1), Stop(0), R(-1)]")
    _add("gear_fsm_state_onehot", 5, 0.0, 1.0, "base_207", "기어 FSM 5상태 One-hot")
    _add("shift_remaining_time", 1, 0.0, 1.0, "base_207", "변속 잔여시간 (/shift_duration)")
    _add("opposite_cmd_hold_time", 1, 0.0, 1.0, "base_207", "반대 명령 유지시간 (/reverse_intent_hold)")
    _add("stopped_cumulative_time", 1, 0.0, 1.0, "base_207", "정지 누적시간 (/5.0s 상한)")
    _add("estimated_success_hold_time", 1, 0.0, 1.0, "base_207", "추정 성공 유지시간 (/0.50s)")
    _add("action_history_5steps", 10, -1.0, 1.0, "base_207", "최근 5스텝 정책 명령 (a_v, a_delta) x 5")
    _add("target_tracking_valid", 1, 0.0, 1.0, "base_207", "목표칸 추적 유효성")
    _add("center_obstacle_rays", 48, 0.0, 1.0, "base_207", "중심 장애물 거리 레이 48개 (/max_range)")
    _add("center_obstacle_validity", 48, 0.0, 1.0, "base_207", "중심 장애물 유효성 마스크 48개")
    _add("center_forbidden_rays", 48, 0.0, 1.0, "base_207", "중심 지도 기반 금지 영역 레이 48개 (/max_range)")
    _add("contour_obstacle_sensors", 8, 0.0, 1.0, "base_207", "외곽 장애물 거리 센서 8개 (/max_range)")
    _add("contour_obstacle_validity", 8, 0.0, 1.0, "base_207", "외곽 장애물 유효성 마스크 8개")
    _add("contour_forbidden_sensors", 8, 0.0, 1.0, "base_207", "외곽 지도 기반 금지 영역 센서 8개 (/max_range)")
    assert idx == 207, f"Base observation dim mismatch: {idx} != 207"

    # Section 9.2 Basic Extended Observation: +9 dims -> 216 dims
    _add("time_since_last_target_obs", 1, 0.0, 1.0, "extended_9", "마지막 목표칸 관측 이후 경과시간 (/5.0s)")
    _add("target_pos_uncertainty_xy", 2, 0.0, 1.0, "extended_9", "목표칸 상대 위치 X, Y 추정 불확실성 (/1.0m)")
    _add("target_heading_uncertainty", 1, 0.0, 1.0, "extended_9", "목표칸 방향 추정 불확실성 (/30deg)")
    _add("uncertainty_valid", 1, 0.0, 1.0, "extended_9", "불확실성 추정 유효성")
    _add("applied_speed_and_steer_cmd", 2, -1.0, 1.0, "extended_9", "실제 적용 속도 및 조향 명령")
    _add("prev_safety_intervened", 1, 0.0, 1.0, "extended_9", "직전 Safety Monitor 개입 여부")
    _add("continuous_safety_time", 1, 0.0, 1.0, "extended_9", "연속 안전 개입 시간 (/5.0s)")
    assert idx == 216, f"Extended observation dim mismatch: {idx} != 216"

    # Section 9.3 Control Delay Extension: +2 + 3 * L_q -> 218 + 3 * L_q dims
    _add("obstacle_localization_age", 1, 0.0, 1.0, "delay_ext", "장애물 및 측위 센서 데이터 경과시간 (/1.0s)")
    _add("control_feedback_age", 1, 0.0, 1.0, "delay_ext", "차량 제어 피드백 경과시간 (/1.0s)")
    if max_queue_len_Lq > 0:
        _add(
            "unexecuted_command_queue",
            3 * max_queue_len_Lq,
            -1.0,
            1.0,
            "delay_ext",
            f"미실행 명령 대기열 FIFO (v, steer, valid) x {max_queue_len_Lq}",
        )
    assert idx == 218 + 3 * max_queue_len_Lq
    return specs


def export_obs_schema_json(path: str | Path | None = None, max_queue_len_Lq: int = 0) -> Path:
    target = Path(path) if path is not None else (DEFAULT_CONFIG_PATH.parent / "obs_schema_v18.json")
    schema = build_obs_schema(max_queue_len_Lq)
    payload = {
        "schema_version": "v18_obs_218_plus_3Lq",
        "max_queue_len_Lq": max_queue_len_Lq,
        "total_dim": 218 + 3 * max_queue_len_Lq,
        "fields": [f.to_dict() for f in schema],
    }
    target.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return target


def canonicalize_bay_corners(vertices: np.ndarray, goal_theta: float) -> np.ndarray:
    """Order 4 bay corners canonically as [Entrance-Left, Rear-Left, Rear-Right, Entrance-Right] in world coords."""
    verts = np.asarray(vertices, dtype=np.float64)
    if verts.shape != (4, 2):
        raise ValueError(f"Expected (4, 2) bay vertices, got {verts.shape}")
    centroid = verts.mean(axis=0)
    c, s = math.cos(goal_theta), math.sin(goal_theta)
    rel = verts - centroid
    bx = rel[:, 0] * c + rel[:, 1] * s
    by = -rel[:, 0] * s + rel[:, 1] * c

    order_x = np.argsort(-bx)  # top 2 are front/entrance, bottom 2 are rear
    front_two = order_x[:2]
    rear_two = order_x[2:]

    el_idx = front_two[0] if by[front_two[0]] >= by[front_two[1]] else front_two[1]
    er_idx = front_two[1] if el_idx == front_two[0] else front_two[0]
    rl_idx = rear_two[0] if by[rear_two[0]] >= by[rear_two[1]] else rear_two[1]
    rr_idx = rear_two[1] if rl_idx == rear_two[0] else rear_two[0]
    return verts[[el_idx, rl_idx, rr_idx, er_idx]]


def vectorized_raycast(
    origins_xy: np.ndarray,
    dirs_xy: np.ndarray,
    segments_ab: np.ndarray,
    max_ranges: np.ndarray,
) -> np.ndarray:
    """Exact vectorized ray-segment intersection distances for R rays against M segments.

    origins_xy: (R, 2), dirs_xy: (R, 2) unit vectors, segments_ab: (M, 2, 2), max_ranges: (R,)
    Returns distances (R,) in [0, max_ranges].
    """
    r_count = len(origins_xy)
    out = np.asarray(max_ranges, dtype=np.float64).copy()
    if len(segments_ab) == 0 or r_count == 0:
        return out

    seg_a = segments_ab[:, 0, :]            # (M, 2)
    seg_e = segments_ab[:, 1, :] - seg_a    # (M, 2)

    # det[r, m] = dir_x * edge_y - dir_y * edge_x
    det = dirs_xy[:, 0, None] * seg_e[None, :, 1] - dirs_xy[:, 1, None] * seg_e[None, :, 0]
    valid_det = np.abs(det) > 1e-11
    safe_det = np.where(valid_det, det, 1.0)

    # q[r, m, :] = seg_a[m] - origins[r]
    qx = seg_a[None, :, 0] - origins_xy[:, 0, None]
    qy = seg_a[None, :, 1] - origins_xy[:, 1, None]

    t = (qx * seg_e[None, :, 1] - qy * seg_e[None, :, 0]) / safe_det
    u = (qx * dirs_xy[:, 1, None] - qy * dirs_xy[:, 0, None]) / safe_det

    hit = valid_det & (t >= -1e-9) & (u >= -1e-9) & (u <= 1.0 + 1e-9)
    t_clamped = np.maximum(0.0, t)
    min_hits = np.where(hit, t_clamped, np.inf).min(axis=1)
    return np.minimum(out, min_hits)


@dataclass(frozen=True)
class SensorRayDebug:
    center_origins_xy: np.ndarray
    center_dirs_xy: np.ndarray
    center_obs_dist_m: np.ndarray
    center_obs_valid: np.ndarray
    center_forb_dist_m: np.ndarray
    contour_origins_xy: np.ndarray
    contour_dirs_xy: np.ndarray
    contour_obs_dist_m: np.ndarray
    contour_obs_valid: np.ndarray
    contour_forb_dist_m: np.ndarray


class ObservationBuilder:
    """Fixed-scale observation builder enforcing Section 8.2 GT isolation & Section 9.1-9.8 schema."""

    def __init__(
        self,
        cfg: dict[str, Any],
        vehicle_params: VehicleParams,
        fsm_params: GearFSMParams,
    ) -> None:
        self.cfg = cfg
        self.vp = vehicle_params
        self.fp = fsm_params

        obs_cfg = cfg["observation"]
        self.max_queue_len_Lq = int(obs_cfg["max_queue_len_Lq"])
        self.center_ray_count = int(obs_cfg["center_ray_count"])
        self.center_ray_max_m = float(obs_cfg["center_ray_max_m"])
        self.contour_sensor_count = int(obs_cfg["contour_sensor_count"])
        self.contour_sensor_max_m = float(obs_cfg["contour_sensor_max_m"])
        if self.center_ray_count != 48 or self.contour_sensor_count != 8:
            raise ValueError("v1.8 requires 48 center rays and 8 contour sensors")

        scales = obs_cfg["scales"]
        self.pos_scale_m = float(scales["position_m"])
        self.speed_scale_mps = float(scales["max_forward_speed_mps"])
        self.steer_scale_rad = float(scales["max_steer_rad"])
        self.stopped_time_cap_s = float(scales["stopped_time_cap_s"])
        self.est_hold_ref_s = float(scales["estimated_hold_ref_s"])

        self.schema = build_obs_schema(self.max_queue_len_Lq)
        self.obs_dim = 218 + 3 * self.max_queue_len_Lq
        self.low = np.zeros(self.obs_dim, dtype=np.float32)
        self.high = np.zeros(self.obs_dim, dtype=np.float32)
        for f in self.schema:
            self.low[f.start : f.end] = f.low
            self.high[f.start : f.end] = f.high

        # Precompute ego-local sensor geometry (rear-axle local coordinates)
        self.body_center_offset_m = 0.5 * (self.vp.front_from_rear_axle_m - self.vp.rear_overhang_m)
        self.center_local_angles = np.arange(48, dtype=np.float64) * (2.0 * math.pi / 48.0)

        xf = self.vp.front_from_rear_axle_m
        xr = -self.vp.rear_overhang_m
        xm = self.body_center_offset_m
        hw = self.vp.half_width_m
        self.contour_local_origins = np.array(
            [
                [xf, 0.0],   # 0: Front-Center (+0 deg)
                [xf, hw],    # 1: Front-Left (+45 deg)
                [xm, hw],    # 2: Mid-Left (+90 deg)
                [xr, hw],    # 3: Rear-Left (+135 deg)
                [xr, 0.0],   # 4: Rear-Center (180 deg)
                [xr, -hw],   # 5: Rear-Right (-135 deg)
                [xm, -hw],   # 6: Mid-Right (-90 deg)
                [xf, -hw],   # 7: Front-Right (-45 deg)
            ],
            dtype=np.float64,
        )
        self.contour_local_angles = np.arange(8, dtype=np.float64) * (2.0 * math.pi / 8.0)
        self.last_ray_debug: SensorRayDebug | None = None

    @staticmethod
    def _obstacle_polys_to_segments(polys: tuple[np.ndarray, ...] | None) -> np.ndarray:
        if not polys:
            return np.empty((0, 2, 2), dtype=np.float64)
        segs = []
        for poly in polys:
            arr = np.asarray(poly, dtype=np.float64)
            nxt = np.roll(arr, -1, axis=0)
            segs.append(np.stack([arr, nxt], axis=1))
        return np.concatenate(segs, axis=0)

    def _compute_obstacle_channel(
        self,
        origins_xy: np.ndarray,
        dirs_xy: np.ndarray,
        obs_polys: tuple[np.ndarray, ...] | None,
        obs_segs: np.ndarray,
        max_range_m: float,
        visible_ranges_m: np.ndarray | None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Implement v1.8 Section 9.6 4-state obstacle distance & validity rules."""
        n = len(origins_xy)
        max_arr = np.full(n, max_range_m, dtype=np.float64)
        raw_hits = vectorized_raycast(origins_xy, dirs_xy, obs_segs, max_arr)

        if obs_polys:
            for i in range(n):
                if raw_hits[i] > 0.0:
                    for poly in obs_polys:
                        if point_in_ring_inclusive(origins_xy[i], poly):
                            raw_hits[i] = 0.0
                            break

        if visible_ranges_m is None:
            vis = max_arr
        else:
            vis = np.clip(np.asarray(visible_ranges_m, dtype=np.float64), 0.0, max_range_m)
            if vis.shape != (n,):
                raise ValueError(f"Expected visible_ranges_m shape {(n,)}, got {vis.shape}")

        norm_dist = np.zeros(n, dtype=np.float32)
        validity = np.zeros(n, dtype=np.float32)
        actual_dist_m = np.zeros(n, dtype=np.float64)

        for i in range(n):
            v_lim = float(vis[i])
            d_hit = float(raw_hits[i])
            if v_lim <= 0.0:
                # Row 4: Completely unobserved space -> (0, 0)
                norm_dist[i] = 0.0
                validity[i] = 0.0
                actual_dist_m[i] = 0.0
            elif d_hit < max_range_m - 1e-9 and d_hit <= v_lim + 1e-9:
                # Row 2: Confirmed obstacle within observed range -> (d / max, 1)
                d_clamped = min(d_hit, v_lim)
                norm_dist[i] = float(np.clip(d_clamped / max_range_m, 0.0, 1.0))
                validity[i] = 1.0
                actual_dist_m[i] = d_clamped
            elif v_lim >= max_range_m - 1e-9:
                # Row 1: Verified empty space up to max range -> (1, 1)
                norm_dist[i] = 1.0
                validity[i] = 1.0
                actual_dist_m[i] = max_range_m
            else:
                # Row 3: Partially observed empty space up to v_lim < max_range -> (v_lim / max, 0)
                norm_dist[i] = float(np.clip(v_lim / max_range_m, 0.0, 1.0))
                validity[i] = 0.0
                actual_dist_m[i] = v_lim

        return norm_dist, validity, actual_dist_m

    def build(
        self,
        estimate: OperationalEstimate,
        controller: LowLevelController,
        forbidden_boundary_segments: np.ndarray,
        map_allowed_contains_point_fn: Callable[[float, float], bool] | None,
        est_success_hold_time_s: float,
        prev_safety_intervened: bool,
        continuous_safety_time_s: float,
    ) -> np.ndarray:
        """Build 1D float32 observation vector of length 218 + 3 * L_q using ONLY operational inputs."""
        obs = np.zeros(self.obs_dim, dtype=np.float32)
        c = math.cos(estimate.theta)
        s = math.sin(estimate.theta)
        rot_world_to_ego = np.array([[c, s], [-s, c]], dtype=np.float64)
        ego_xy = np.array([estimate.x, estimate.y], dtype=np.float64)

        # [0:2] Target relative position & [2:4] Target relative heading (sin, cos) & [4:12] 4 corners
        if estimate.target_tracking_valid:
            rel_goal = rot_world_to_ego @ (np.array([estimate.goal_x, estimate.goal_y]) - ego_xy)
            obs[0:2] = np.clip(rel_goal / self.pos_scale_m, -3.0, 3.0)
            dtheta = wrap_angle(estimate.goal_theta - estimate.theta)
            obs[2] = float(math.sin(dtheta))
            obs[3] = float(math.cos(dtheta))

            canon_corners = canonicalize_bay_corners(estimate.target_bay_vertices, estimate.goal_theta)
            rel_corners = (canon_corners - ego_xy[None, :]) @ rot_world_to_ego.T
            obs[4:12] = np.clip(rel_corners.reshape(-1) / self.pos_scale_m, -3.0, 3.0)
        else:
            obs[0:12] = 0.0

        # [12:14] Actual speed & steering angle
        obs[12] = float(np.clip(estimate.v / self.speed_scale_mps, -1.0, 1.0))
        obs[13] = float(np.clip(estimate.delta / self.steer_scale_rad, -1.0, 1.0))

        # [14:16] Engaged gear one-hot, [16:19] Requested gear one-hot, [19:24] FSM state one-hot
        engaged_gear = controller._active_command  # unused; read engaged gear via controller one-hot helper
        # Note: engaged_gear is an observable vehicle transmission feedback state (+1 or -1)
        # passed via controller state helper below.
        raise_if_nan = False  # validated at end

        # [24:28] Internal FSM & estimated hold timers
        obs[24] = float(
            np.clip(controller.shift_remaining_time_s / max(self.fp.shift_duration_s, 1e-6), 0.0, 1.0)
        )
        obs[25] = float(
            np.clip(controller.opposite_hold_time_s / max(self.fp.reverse_intent_hold_s, 1e-6), 0.0, 1.0)
        )
        obs[26] = float(np.clip(controller.stopped_time_s / self.stopped_time_cap_s, 0.0, 1.0))
        obs[27] = float(np.clip(est_success_hold_time_s / self.est_hold_ref_s, 0.0, 1.0))

        # [28:38] Last 5 policy actions
        hist = np.asarray(list(controller.action_history), dtype=np.float32).reshape(-1)
        obs[28:38] = np.clip(hist, -1.0, 1.0)

        # [38] Target tracking valid
        obs[38] = 1.0 if estimate.target_tracking_valid else 0.0

        # Sensor rays: 48 center rays + 8 contour sensors
        center_origin = np.array(
            [
                estimate.x + self.body_center_offset_m * c,
                estimate.y + self.body_center_offset_m * s,
            ],
            dtype=np.float64,
        )
        center_origins = np.broadcast_to(center_origin, (48, 2)).copy()
        center_world_angles = estimate.theta + self.center_local_angles
        center_dirs = np.column_stack([np.cos(center_world_angles), np.sin(center_world_angles)])

        rot_ego_to_world_T = np.array([[c, s], [-s, c]], dtype=np.float64)
        contour_origins = self.contour_local_origins @ rot_ego_to_world_T + ego_xy[None, :]
        contour_world_angles = estimate.theta + self.contour_local_angles
        contour_dirs = np.column_stack([np.cos(contour_world_angles), np.sin(contour_world_angles)])

        obs_segs = self._obstacle_polys_to_segments(estimate.perceived_obstacle_polygons)

        c_obs_norm, c_obs_val, c_obs_m = self._compute_obstacle_channel(
            center_origins,
            center_dirs,
            estimate.perceived_obstacle_polygons,
            obs_segs,
            self.center_ray_max_m,
            estimate.center_ray_visible_range_m,
        )
        k_obs_norm, k_obs_val, k_obs_m = self._compute_obstacle_channel(
            contour_origins,
            contour_dirs,
            estimate.perceived_obstacle_polygons,
            obs_segs,
            self.contour_sensor_max_m,
            estimate.contour_sensor_visible_range_m,
        )

        # Map-based forbidden rays (Section 9.7: non-target bays U outside drivable U forbidden zones \ target bay)
        c_forb_m = vectorized_raycast(
            center_origins,
            center_dirs,
            forbidden_boundary_segments,
            np.full(48, self.center_ray_max_m, dtype=np.float64),
        )
        if map_allowed_contains_point_fn is not None and not map_allowed_contains_point_fn(
            float(center_origin[0]), float(center_origin[1])
        ):
            c_forb_m[:] = 0.0

        k_forb_m = vectorized_raycast(
            contour_origins,
            contour_dirs,
            forbidden_boundary_segments,
            np.full(8, self.contour_sensor_max_m, dtype=np.float64),
        )
        if map_allowed_contains_point_fn is not None:
            for idx_k in range(8):
                if not map_allowed_contains_point_fn(
                    float(contour_origins[idx_k, 0]), float(contour_origins[idx_k, 1])
                ):
                    k_forb_m[idx_k] = 0.0

        obs[39:87] = np.clip(c_obs_norm, 0.0, 1.0)
        obs[87:135] = c_obs_val
        obs[135:183] = np.clip(c_forb_m / self.center_ray_max_m, 0.0, 1.0).astype(np.float32)

        obs[183:191] = np.clip(k_obs_norm, 0.0, 1.0)
        obs[191:199] = k_obs_val
        obs[199:207] = np.clip(k_forb_m / self.contour_sensor_max_m, 0.0, 1.0).astype(np.float32)

        # Section 9.2 Extended Observation [207:216]
        target_obs_age = max(0.0, estimate.current_time_s - estimate.last_target_obs_timestamp_s)
        obs[207] = float(np.clip(target_obs_age / 5.0, 0.0, 1.0))
        obs[208] = float(np.clip(estimate.pos_uncertainty_xy_m[0] / 1.0, 0.0, 1.0))
        obs[209] = float(np.clip(estimate.pos_uncertainty_xy_m[1] / 1.0, 0.0, 1.0))
        obs[210] = float(np.clip(estimate.heading_uncertainty_rad / (math.pi / 6.0), 0.0, 1.0))
        obs[211] = 1.0 if estimate.uncertainty_valid else 0.0

        app_v, app_steer = controller.last_applied_command
        obs[212] = float(np.clip(app_v / self.speed_scale_mps, -1.0, 1.0))
        obs[213] = float(np.clip(app_steer / self.steer_scale_rad, -1.0, 1.0))
        obs[214] = 1.0 if prev_safety_intervened else 0.0
        obs[215] = float(np.clip(continuous_safety_time_s / 5.0, 0.0, 1.0))

        # Section 9.3 Control Delay Extension [216 : 218 + 3*L_q]
        sensor_age = max(0.0, estimate.current_time_s - estimate.obstacle_loc_timestamp_s)
        feedback_age = max(0.0, estimate.current_time_s - estimate.control_feedback_timestamp_s)
        obs[216] = float(np.clip(sensor_age / 1.0, 0.0, 1.0))
        obs[217] = float(np.clip(feedback_age / 1.0, 0.0, 1.0))
        if self.max_queue_len_Lq > 0:
            obs[218 : 218 + 3 * self.max_queue_len_Lq] = np.clip(
                controller.get_queue_observation_vector(), -1.0, 1.0
            )

        self.last_ray_debug = SensorRayDebug(
            center_origins_xy=center_origins,
            center_dirs_xy=center_dirs,
            center_obs_dist_m=c_obs_m,
            center_obs_valid=c_obs_val,
            center_forb_dist_m=c_forb_m,
            contour_origins_xy=contour_origins,
            contour_dirs_xy=contour_dirs,
            contour_obs_dist_m=k_obs_m,
            contour_obs_valid=k_obs_val,
            contour_forb_dist_m=k_forb_m,
        )
        return obs

    def populate_gear_one_hots_and_validate(self, obs: np.ndarray, engaged_gear: int, controller: LowLevelController) -> np.ndarray:
        """Populate transmission one-hots [14:24] and assert zero NaN/Inf/range violations."""
        obs[14] = 1.0 if engaged_gear == 1 else 0.0
        obs[15] = 1.0 if engaged_gear == -1 else 0.0

        rg = 0 if controller.completed_hold else controller._active_command.requested_gear
        obs[16] = 1.0 if rg == 1 else 0.0
        obs[17] = 1.0 if rg == 0 else 0.0
        obs[18] = 1.0 if rg == -1 else 0.0

        obs[19:24] = 0.0
        obs[19 + int(controller.fsm_state)] = 1.0

        self.validate_observation(obs)
        return obs

    def validate_observation(self, obs: np.ndarray) -> None:
        if obs.shape != (self.obs_dim,):
            raise ValueError(f"Observation shape mismatch: {obs.shape} != {(self.obs_dim,)}")
        if not np.all(np.isfinite(obs)):
            raise ValueError("Observation contains NaN or Inf")
        tol = 1e-6
        if np.any(obs < self.low - tol) or np.any(obs > self.high + tol):
            bad = np.flatnonzero((obs < self.low - tol) | (obs > self.high + tol))
            idx0 = int(bad[0])
            raise ValueError(
                f"Observation out of bounds at index {idx0}: val={obs[idx0]}, bounds=[{self.low[idx0]}, {self.high[idx0]}]"
            )


def mirror_observation_vector(obs: np.ndarray, max_queue_len_Lq: int = 0) -> np.ndarray:
    """Exact left-right reflection mapping (x, y, theta, delta) -> (x, -y, -theta, -delta) in observation space."""
    expected_dim = 218 + 3 * max_queue_len_Lq
    if obs.shape != (expected_dim,):
        raise ValueError(f"Expected shape {(expected_dim,)}, got {obs.shape}")

    m = obs.copy()
    # [0:2] target dy negates
    m[1] = -obs[1]
    # [2:4] sin(dtheta) negates, cos(dtheta) unchanged
    m[2] = -obs[2]
    # [4:12] corners [EL(0), RL(1), RR(2), ER(3)] swap 0<->3 and 1<->2, with y negated!
    corners = obs[4:12].reshape(4, 2)
    m_corners = corners[[3, 2, 1, 0]].copy()
    m_corners[:, 1] *= -1.0
    m[4:12] = m_corners.reshape(-1)
    # [12:14] speed unchanged, steering angle negates
    m[13] = -obs[13]
    # [28:38] last 5 policy commands: negate steering indices 29, 31, 33, 35, 37
    m[29:38:2] = -obs[29:38:2]

    # 48 center rays: perm[k] = (-k) % 48
    perm48 = (-np.arange(48)) % 48
    m[39:87] = obs[39:87][perm48]
    m[87:135] = obs[87:135][perm48]
    m[135:183] = obs[135:183][perm48]

    # 8 contour sensors: perm[k] = (-k) % 8
    perm8 = (-np.arange(8)) % 8
    m[183:191] = obs[183:191][perm8]
    m[191:199] = obs[191:199][perm8]
    m[199:207] = obs[199:207][perm8]

    # [212:214] applied speed unchanged, applied steering command negates
    m[213] = -obs[213]

    # [218 : 218 + 3*L_q] queued steering commands negate
    for i in range(max_queue_len_Lq):
        m[218 + 3 * i + 1] = -obs[218 + 3 * i + 1]

    return m


def mirror_action_vector(action: np.ndarray | tuple[float, float] | list[float]) -> np.ndarray:
    """Reflect action (a_v, a_delta) -> (a_v, -a_delta)."""
    return np.array([float(action[0]), -float(action[1])], dtype=np.float32)
