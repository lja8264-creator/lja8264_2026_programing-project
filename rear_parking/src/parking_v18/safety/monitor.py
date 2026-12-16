"""Predictive Safety Monitor (v1.8 Section 4.4).

Predicts future swept vehicle footprint under worst-case braking + delay + uncertainty margin
using ONLY operational estimates (never hidden Ground Truth), triggering emergency_brake when needed
while allowing post-intervention recovery motion in the safe opposite direction.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable

import numpy as np
import shapely

from parking_v18.envs.core_sim import OperationalEstimate
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, body_polygon, integrate_kinematics


@dataclass(frozen=True)
class SafetyMonitorConfig:
    enabled: bool = False
    policy_dt_s: float = 0.10
    reaction_delay_s: float = 0.10
    safety_margin_m: float = 0.04
    min_predict_horizon_s: float = 0.30
    substep_dt_s: float = 0.05
    # Off by default (training / evaluation / previews unchanged). When the body already
    # touches or crosses the map boundary, every motion fails the plain check and the
    # vehicle deadlocks; with this on, motion that does not deepen the violation is allowed.
    # Obstacle checks are unchanged.
    recover_when_on_boundary: bool = False


class PredictiveSafetyMonitor:
    """Risk-blocking emergency brake monitor (never plans paths or overrides steering direction)."""

    def __init__(self, vehicle_params: VehicleParams, config: SafetyMonitorConfig | None = None) -> None:
        self.vp = vehicle_params
        self.cfg = config if config is not None else SafetyMonitorConfig()

    def should_emergency_brake(
        self,
        estimate: OperationalEstimate,
        requested_speed_mps: float,
        requested_steer_rad: float,
        engaged_gear: int,
        map_allowed_region: shapely.Geometry,
    ) -> bool:
        if not self.cfg.enabled:
            return False

        # Determine intended motion direction over the short prediction horizon.
        # If both actual speed and requested speed in the engaged gear are 0, no movement hazard exists.
        eff_req_v = (
            max(0.0, requested_speed_mps)
            if engaged_gear == 1
            else min(0.0, requested_speed_mps)
        )
        if abs(estimate.v) <= 1e-4 and abs(eff_req_v) <= 1e-4:
            return False

        # Uncertainty inflation margin
        pos_unc = math.hypot(estimate.pos_uncertainty_xy_m[0], estimate.pos_uncertainty_xy_m[1])
        margin = self.cfg.safety_margin_m + (pos_unc if estimate.uncertainty_valid else 0.05)

        # Predict full upcoming policy interval + reaction delay before braking to 0
        drive_window_s = self.cfg.policy_dt_s + self.cfg.reaction_delay_s
        peak_speed = max(
            abs(estimate.v),
            min(abs(eff_req_v), abs(estimate.v) + self.vp.max_accel_mps2 * drive_window_s),
        )
        stop_time_s = peak_speed / max(self.vp.max_decel_mps2, 0.1)
        horizon_s = max(self.cfg.min_predict_horizon_s, drive_window_s + stop_time_s)
        n_steps = max(2, int(math.ceil(horizon_s / self.cfg.substep_dt_s)))
        dt = horizon_s / n_steps

        sim_st = VehicleState(
            x=estimate.x,
            y=estimate.y,
            theta=estimate.theta,
            v=estimate.v,
            delta=estimate.delta,
            engaged_gear=engaged_gear,
        )
        obs_polys = [
            shapely.Polygon(p) for p in (estimate.perceived_obstacle_polygons or ())
        ]

        t_acc = 0.0
        prev_poly = body_polygon(sim_st, self.vp)
        # Recovery mode: the current body already violates the map boundary check.
        start_body = shapely.Polygon(prev_poly)
        start_out = float(start_body.difference(map_allowed_region).area)
        start_dist = float(map_allowed_region.boundary.distance(start_body))
        recovering = bool(self.cfg.recover_when_on_boundary
                          and (start_out > 1e-9 or start_dist <= margin))
        for _ in range(n_steps):
            if t_acc < drive_window_s:
                # Coast / accelerate toward requested speed during reaction delay
                dv_max = self.vp.max_accel_mps2 * dt
                diff_v = eff_req_v - sim_st.v
                v_next = sim_st.v + math.copysign(min(abs(diff_v), dv_max), diff_v) if abs(diff_v) > 0 else sim_st.v
            else:
                # Full deceleration toward 0
                dv_max = self.vp.max_decel_mps2 * dt
                if abs(sim_st.v) <= dv_max:
                    v_next = 0.0
                else:
                    v_next = sim_st.v - math.copysign(dv_max, sim_st.v)

            d_diff = requested_steer_rad - sim_st.delta
            d_max = self.vp.steer_rate_rad_s * dt
            delta_next = (
                sim_st.delta + math.copysign(min(abs(d_diff), d_max), d_diff)
                if abs(d_diff) > 0
                else sim_st.delta
            )
            avg_v = 0.5 * (sim_st.v + v_next)
            avg_d = 0.5 * (sim_st.delta + delta_next)
            if abs(avg_v) <= 1e-6:
                break

            integrate_kinematics(sim_st, avg_v, avg_d, dt, self.vp.wheelbase_m)
            sim_st.v = v_next
            sim_st.delta = delta_next
            t_acc += dt

            cur_poly = body_polygon(sim_st, self.vp)
            hull = shapely.multipoints(np.vstack((prev_poly, cur_poly))).convex_hull
            prev_poly = cur_poly

            if recovering:
                body = shapely.Polygon(cur_poly)
                if start_out > 1e-9:
                    # Started outside: the protrusion must not grow.
                    if float(body.difference(map_allowed_region).area) > start_out + 1e-5:
                        return True
                elif (not shapely.covers(map_allowed_region, body)
                      or float(map_allowed_region.boundary.distance(body)) < start_dist - 1e-3):
                    # Started inside within the margin: must stay inside and not move closer.
                    return True
            elif not shapely.covers(map_allowed_region, hull) or map_allowed_region.boundary.distance(hull) <= margin:
                return True
            for op in obs_polys:
                if op.distance(hull) <= margin:
                    return True

        return False
