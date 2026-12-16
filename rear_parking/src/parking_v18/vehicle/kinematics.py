"""Rear-axle-centered Kinematic Bicycle Model (v1.8 Section 5.1 & 11)."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any

import numpy as np


def wrap_angle(angle_rad: float) -> float:
    """Wrap angle into (-pi, pi]."""
    wrapped = (float(angle_rad) + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


@dataclass(frozen=True)
class VehicleParams:
    length_m: float
    width_m: float
    wheelbase_m: float
    front_overhang_m: float
    rear_overhang_m: float
    max_forward_speed_mps: float
    max_reverse_speed_mps: float
    max_steer_rad: float
    max_accel_mps2: float
    max_decel_mps2: float
    steer_rate_rad_s: float
    allow_static_steering: bool
    steer_rate_static_rad_s: float

    @property
    def front_from_rear_axle_m(self) -> float:
        return self.wheelbase_m + self.front_overhang_m

    @property
    def half_width_m(self) -> float:
        return 0.5 * self.width_m

    @classmethod
    def from_config(cls, cfg: dict[str, Any]) -> "VehicleParams":
        v = cfg["vehicle"]
        return cls(
            length_m=float(v["length_m"]),
            width_m=float(v["width_m"]),
            wheelbase_m=float(v["wheelbase_m"]),
            front_overhang_m=float(v["front_overhang_m"]),
            rear_overhang_m=float(v["rear_overhang_m"]),
            max_forward_speed_mps=float(v["max_forward_speed_mps"]),
            max_reverse_speed_mps=float(v["max_reverse_speed_mps"]),
            max_steer_rad=float(v["max_steer_rad"]),
            max_accel_mps2=float(v["max_accel_mps2"]),
            max_decel_mps2=float(v["max_decel_mps2"]),
            steer_rate_rad_s=float(v["steer_rate_rad_s"]),
            allow_static_steering=bool(v["allow_static_steering"]),
            steer_rate_static_rad_s=float(v["steer_rate_static_rad_s"]),
        )


@dataclass
class VehicleState:
    """Rear-axle-centered physical state.

    engaged_gear: +1 for Forward (D), -1 for Reverse (R).
    v: signed longitudinal velocity along vehicle heading (m/s).
    delta: front wheel steering angle (rad, +left / CCW).
    """

    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    v: float = 0.0
    delta: float = 0.0
    engaged_gear: int = -1

    def copy(self) -> "VehicleState":
        return VehicleState(
            x=self.x,
            y=self.y,
            theta=self.theta,
            v=self.v,
            delta=self.delta,
            engaged_gear=self.engaged_gear,
        )

    def pose_array(self) -> np.ndarray:
        return np.array([self.x, self.y, self.theta], dtype=np.float64)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def integrate_kinematics(
    state: VehicleState,
    avg_speed_mps: float,
    avg_steer_rad: float,
    dt_s: float,
    wheelbase_m: float,
) -> None:
    """Integrate dx = v cos(theta), dy = v sin(theta), dtheta = (v / L_w) tan(delta) over dt_s."""
    distance = float(avg_speed_mps) * float(dt_s)
    if distance == 0.0:
        return
    curvature = math.tan(float(avg_steer_rad)) / float(wheelbase_m)
    dtheta = distance * curvature
    if abs(curvature) < 1e-12:
        mid_theta = state.theta + 0.5 * dtheta
        state.x += distance * math.cos(mid_theta)
        state.y += distance * math.sin(mid_theta)
    else:
        next_theta = state.theta + dtheta
        state.x += (math.sin(next_theta) - math.sin(state.theta)) / curvature
        state.y += (-math.cos(next_theta) + math.cos(state.theta)) / curvature
    state.theta = wrap_angle(state.theta + dtheta)


def body_polygon(state: VehicleState, params: VehicleParams) -> np.ndarray:
    """Return 4x2 CCW vehicle footprint vertices [FL, RL, RR, FR] in world coordinates."""
    c = math.cos(state.theta)
    s = math.sin(state.theta)
    xf = params.front_from_rear_axle_m
    xr = -params.rear_overhang_m
    hw = params.half_width_m
    local = np.array(
        [
            [xf, hw],   # Front-Left
            [xr, hw],   # Rear-Left
            [xr, -hw],  # Rear-Right
            [xf, -hw],  # Front-Right
        ],
        dtype=np.float64,
    )
    rot_T = np.array([[c, s], [-s, c]], dtype=np.float64)
    return local @ rot_T + np.array([state.x, state.y], dtype=np.float64)


def theoretical_turning_radius(
    params: VehicleParams,
    steer_rad: float | None = None,
    reference: str = "rear_axle_center",
) -> float:
    """Compute theoretical turning radius at a specified geometric reference point."""
    delta = abs(params.max_steer_rad if steer_rad is None else float(steer_rad))
    if delta <= 1e-12:
        return math.inf
    r_rear = params.wheelbase_m / math.tan(delta)
    if reference == "rear_axle_center":
        return r_rear
    if reference == "front_axle_center":
        return math.hypot(params.wheelbase_m, r_rear)
    if reference == "front_outer_wheel":
        return math.hypot(params.wheelbase_m, r_rear + params.half_width_m)
    if reference == "body_outer_corner":
        return math.hypot(params.front_from_rear_axle_m, r_rear + params.half_width_m)
    raise ValueError(f"Unknown turning-radius reference point: {reference!r}")
