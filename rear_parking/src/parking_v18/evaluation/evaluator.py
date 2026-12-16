"""Quantitative policy evaluation, deterministic/stochastic comparison, and Section 17/24 failure & stall classification."""
from __future__ import annotations

import csv
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Any, Callable

import numpy as np

from parking_v18.config import load_v18_config
from parking_v18.controllers.gear_fsm import GearFSMState
from parking_v18.envs.gym_env import ParkingV18Env


@dataclass
class EpisodeEvalRecord:
    episode_idx: int
    target_bay_id: str
    outcome: str
    failure_subtype: str
    is_success: bool
    policy_steps: int
    elapsed_time_s: float
    total_reward: float
    num_gear_shifts: int
    min_clearance_m: float
    final_position_error_m: float
    final_heading_error_deg: float
    stalled_deadzone_seconds: float
    safety_interventions: int


def evaluate_policy_episodes(
    action_fn: Callable[[np.ndarray, bool], np.ndarray],
    episode_options_list: list[dict[str, Any]],
    cfg: dict[str, Any] | None = None,
    deterministic: bool = True,
    csv_output_path: str | Path | None = None,
) -> dict[str, Any]:
    """Evaluate a policy across fixed episodes and classify outcomes & stall causes (v1.8 Sections 13.4, 17, 24)."""
    loaded_cfg = load_v18_config(cfg)
    env = ParkingV18Env(cfg=loaded_cfg)
    deadzone = float(loaded_cfg["gear_fsm"]["command_deadzone"])

    records: list[EpisodeEvalRecord] = []
    outcome_counts: dict[str, int] = {}
    subtype_counts: dict[str, int] = {}

    for ep_idx, opts in enumerate(episode_options_list):
        obs, info = env.reset(options=opts)
        ep_rew = 0.0
        gears = [env.sim.state.engaged_gear]
        min_clr = math.inf
        deadzone_stall_steps = 0
        cmd_move_but_stopped_steps = 0
        safety_steps = 0

        while True:
            act = np.asarray(action_fn(obs, deterministic), dtype=np.float32)
            obs, rew, term, trunc, info = env.step(act)
            ep_rew += float(rew)

            assert env.sim.scene is not None
            if not term or info["is_success"]:
                min_clr = min(min_clr, env.sim.scene.exact_clearance_m(env.sim.state))

            if env.sim.state.engaged_gear != gears[-1]:
                gears.append(env.sim.state.engaged_gear)

            fsm_st = env.sim.controller.fsm_state
            in_normal_wait = (
                fsm_st in (GearFSMState.SHIFTING, GearFSMState.BRAKING_TO_SHIFT)
                or env.sim.controller.completed_hold
                or env.sim.est_success_hold_steps > 0
            )
            if not in_normal_wait and abs(env.sim.state.v) <= 0.05:
                if abs(float(act[0])) < deadzone:
                    deadzone_stall_steps += 1
                elif not info["safety_intervened"]:
                    cmd_move_but_stopped_steps += 1

            if info["safety_intervened"]:
                safety_steps += 1

            if term or trunc:
                break

        outcome = str(info["outcome"])
        num_shifts = len(gears) - 1
        deadzone_s = round(deadzone_stall_steps * 0.10, 3)

        # Classify Section 17 & 24 failure subtype
        if outcome == "success":
            subtype = "success"
        elif outcome == "timeout":
            if safety_steps >= 15:
                subtype = "safety_monitor_repeated_intervention"
            elif deadzone_s >= 3.0:
                subtype = "policy_stall"
            elif cmd_move_but_stopped_steps >= 30:
                subtype = "fsm_or_controller_stall"
            elif num_shifts >= 8:
                subtype = "action_gear_oscillation"
            else:
                subtype = "active_timeout"
        else:
            subtype = outcome

        outcome_counts[outcome] = outcome_counts.get(outcome, 0) + 1
        subtype_counts[subtype] = subtype_counts.get(subtype, 0) + 1

        records.append(
            EpisodeEvalRecord(
                episode_idx=ep_idx,
                target_bay_id=str(info["target_bay_id"]),
                outcome=outcome,
                failure_subtype=subtype,
                is_success=bool(info["is_success"]),
                policy_steps=int(info["policy_steps"]),
                elapsed_time_s=round(float(info["elapsed_time_s"]), 4),
                total_reward=round(ep_rew, 4),
                num_gear_shifts=num_shifts,
                min_clearance_m=round(0.0 if not math.isfinite(min_clr) else min_clr, 4),
                final_position_error_m=round(float(info["position_error_m"]), 4),
                final_heading_error_deg=round(float(info["heading_error_deg"]), 4),
                stalled_deadzone_seconds=deadzone_s,
                safety_interventions=safety_steps,
            )
        )

    env.close()

    n_eps = max(1, len(records))
    succ_recs = [r for r in records if r.is_success]
    collision_total = (
        outcome_counts.get("obstacle_collision", 0)
        + outcome_counts.get("other_bay_intrusion", 0)
        + outcome_counts.get("out_of_drivable", 0)
        + outcome_counts.get("forbidden_zone_intrusion", 0)
    )

    summary = {
        "deterministic": bool(deterministic),
        "num_episodes": len(records),
        "success_count": len(succ_recs),
        "success_rate": round(len(succ_recs) / n_eps, 4),
        "collision_or_intrusion_rate": round(collision_total / n_eps, 4),
        "obstacle_collision_rate": round(outcome_counts.get("obstacle_collision", 0) / n_eps, 4),
        "other_bay_intrusion_rate": round(outcome_counts.get("other_bay_intrusion", 0) / n_eps, 4),
        "out_of_drivable_rate": round(outcome_counts.get("out_of_drivable", 0) / n_eps, 4),
        "forbidden_zone_intrusion_rate": round(outcome_counts.get("forbidden_zone_intrusion", 0) / n_eps, 4),
        "false_completion_rate": round(outcome_counts.get("false_completion", 0) / n_eps, 4),
        "completion_hold_failure_rate": round(outcome_counts.get("completion_hold_failure", 0) / n_eps, 4),
        "timeout_rate": round(outcome_counts.get("timeout", 0) / n_eps, 4),
        "policy_stall_rate": round(subtype_counts.get("policy_stall", 0) / n_eps, 4),
        "mean_reward": round(float(np.mean([r.total_reward for r in records])), 4),
        "mean_success_time_s": round(
            float(np.mean([r.elapsed_time_s for r in succ_recs])) if succ_recs else 0.0, 4
        ),
        "mean_gear_shifts": round(float(np.mean([r.num_gear_shifts for r in records])), 4),
        "mean_min_clearance_m": round(float(np.mean([r.min_clearance_m for r in records])), 4),
        "outcome_counts": outcome_counts,
        "failure_subtype_counts": subtype_counts,
    }

    if csv_output_path is not None and records:
        cpath = Path(csv_output_path)
        cpath.parent.mkdir(parents=True, exist_ok=True)
        fieldnames = list(asdict(records[0]).keys())
        with cpath.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for r in records:
                writer.writerow(asdict(r))

    return {"summary": summary, "episodes": [asdict(r) for r in records]}
