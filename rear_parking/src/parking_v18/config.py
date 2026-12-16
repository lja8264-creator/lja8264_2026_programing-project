"""Configuration loading and strict v1.8 invariant checks."""
from __future__ import annotations

import copy
import math
from pathlib import Path
from typing import Any

import yaml

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / "configs" / "v18" / "default.yaml"


def load_v18_config(path: str | Path | dict[str, Any] | None = None) -> dict[str, Any]:
    if isinstance(path, dict):
        cfg = copy.deepcopy(path)
    else:
        target = Path(path) if path is not None else DEFAULT_CONFIG_PATH
        cfg = yaml.safe_load(target.read_text(encoding="utf-8"))
    validate_v18_config(cfg)
    return cfg


def validate_v18_config(cfg: dict[str, Any]) -> None:
    veh = cfg["vehicle"]
    expected_len = float(veh["wheelbase_m"]) + float(veh["front_overhang_m"]) + float(veh["rear_overhang_m"])
    if abs(float(veh["length_m"]) - expected_len) > 1e-4:
        raise ValueError(
            f"vehicle.length_m ({veh['length_m']}) != wheelbase + front_overhang + rear_overhang ({expected_len})"
        )
    for key in (
        "length_m",
        "width_m",
        "wheelbase_m",
        "front_overhang_m",
        "rear_overhang_m",
        "max_forward_speed_mps",
        "max_reverse_speed_mps",
        "max_steer_rad",
        "max_accel_mps2",
        "max_decel_mps2",
        "steer_rate_rad_s",
        "steer_rate_static_rad_s",
    ):
        val = float(veh[key])
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"Invalid positive vehicle parameter {key}={veh[key]!r}")
    if not isinstance(veh["allow_static_steering"], bool):
        raise ValueError("vehicle.allow_static_steering must be boolean")

    ctrl = cfg["control"]
    substeps = int(ctrl["substeps_per_policy_step"])
    if abs(float(ctrl["physics_dt_s"]) * substeps - float(ctrl["policy_dt_s"])) > 1e-9:
        raise ValueError("policy_dt_s must equal physics_dt_s * substeps_per_policy_step")

    # v1.8 13.3 & 18: PBRS and RL algorithm MUST share a single gamma value.
    r_gamma = float(cfg["reward"]["gamma"])
    t_gamma = float(cfg["training"]["gamma"])
    if abs(r_gamma - t_gamma) > 1e-12:
        raise ValueError(f"Gamma mismatch between reward ({r_gamma}) and training ({t_gamma})")
    if not (0.0 < r_gamma < 1.0):
        raise ValueError(f"Invalid discount factor gamma={r_gamma}")

    obs = cfg["observation"]
    lq = int(obs["max_queue_len_Lq"])
    if lq < 0:
        raise ValueError("max_queue_len_Lq must be non-negative")
    total_obs = int(obs["base_dim"]) + int(obs["extended_dim"]) + int(obs["delay_header_dim"]) + 3 * lq
    if total_obs != 218 + 3 * lq:
        raise ValueError(f"v1.8 observation dimension mismatch: got {total_obs}, expected {218 + 3 * lq}")
