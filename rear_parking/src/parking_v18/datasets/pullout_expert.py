"""Step 5 multi-mode pull-out initial pose generation, forward-replay expert verification, recovery snapshots, and trajectory-unit splitting (v1.8 Sections 15-17)."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from parking_v18.config import DEFAULT_CONFIG_PATH, load_v18_config
from parking_v18.envs.core_sim import CoreParkingSimulator, audit_all_bays_feasibility
from parking_v18.envs.gym_env import ParkingV18Env
from parking_v18.envs.manual_scenarios import build_step3_manual_scenarios
from parking_v18.geometry.lot_map import ObstacleSpec, ParkingBay, ParkingLotLayout
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, wrap_angle


PULLOUT_TYPES = (
    "straight_pullout",
    "steered_pullout",
    "multipoint_pullout",
    "mid_realignment",
    "narrow_aisle_turn",
    "obstacle_stop",
)

FEASIBILITY_CLASSES = (
    "verified_feasible",
    "unverified",
    "verified_impossible",
)


@dataclass
class InitialPoseRecord:
    record_id: str
    pullout_trajectory_id: str
    target_bay_id: str
    parking_style: str
    pullout_type: str
    feasibility_class: str
    split: str  # "train" | "val" | "test" | "none"
    curriculum_stage: int  # 1..5
    bucket_tag: str  # "stage_1".."stage_5" | "recovery" | "handover"
    difficulty_score: float
    initial_state: dict[str, Any]
    extra_obstacles: list[dict[str, Any]]
    expert_actions: list[tuple[float, float]] = field(default_factory=list)
    recovery_snapshot: dict[str, Any] | None = None
    metrics: dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "InitialPoseRecord":
        return cls(
            record_id=str(d["record_id"]),
            pullout_trajectory_id=str(d["pullout_trajectory_id"]),
            target_bay_id=str(d["target_bay_id"]),
            parking_style=str(d["parking_style"]),
            pullout_type=str(d["pullout_type"]),
            feasibility_class=str(d["feasibility_class"]),
            split=str(d["split"]),
            curriculum_stage=int(d["curriculum_stage"]),
            bucket_tag=str(d["bucket_tag"]),
            difficulty_score=float(d["difficulty_score"]),
            initial_state=dict(d["initial_state"]),
            extra_obstacles=list(d["extra_obstacles"]),
            expert_actions=[tuple(a) for a in d.get("expert_actions", [])],
            recovery_snapshot=d.get("recovery_snapshot"),
            metrics={k: float(v) for k, v in d.get("metrics", {}).items()},
        )

    def to_episode_options(self) -> dict[str, Any]:
        if self.recovery_snapshot is not None:
            return {
                "recovery_snapshot": self.recovery_snapshot,
                "reset_elapsed_time": True,
            }
        obs_specs = tuple(
            ObstacleSpec(
                id=str(o["id"]),
                kind=str(o["kind"]),
                vertices=np.asarray(o["vertices"], dtype=np.float64),
            )
            for o in self.extra_obstacles
        )
        return {
            "target_bay_id": self.target_bay_id,
            "initial_state": VehicleState(**self.initial_state),
            "extra_obstacles": obs_specs,
        }


def _to_goal_local(goal_pose: tuple[float, float, float], st: VehicleState) -> tuple[float, float, float]:
    gx, gy, gth = goal_pose
    c, s = math.cos(gth), math.sin(gth)
    dx = st.x - gx
    dy = st.y - gy
    return (dx * c + dy * s, -dx * s + dy * c, wrap_angle(st.theta - gth))


def _neighbor_obstacles_for_bay(
    layout: ParkingLotLayout,
    target_bay: ParkingBay,
    vp: VehicleParams,
    max_neighbors: int = 2,
) -> tuple[ObstacleSpec, ...]:
    """Select nearest physically valid non-target bays and place parked neighbor vehicles in them."""
    tx, ty = target_bay.center_x, target_bay.center_y
    candidates: list[tuple[float, ParkingBay]] = []
    for b in layout.bays:
        if b.id == target_bay.id:
            continue
        if not b.is_selectable_rear_target and b.parking_style != "parallel":
            continue
        dist = math.hypot(b.center_x - tx, b.center_y - ty)
        if 1.8 <= dist <= 7.5:
            candidates.append((dist, b))
    candidates.sort(key=lambda item: item[0])
    return tuple(b.spawn_parked_vehicle(vp) for _, b in candidates[:max_neighbors])


def compute_difficulty_and_stage(
    path_length_m: float,
    num_gear_shifts: int,
    min_clearance_m: float,
    initial_distance_m: float,
    initial_heading_diff_deg: float,
    aisle_width_m: float,
    is_recovery: bool,
) -> tuple[float, int]:
    """Compute composite Section 16.2 difficulty score and assign Stage 1..4."""
    clr_term = max(0.0, 0.50 - min(min_clearance_m, 0.50)) * 3.0
    aisle_term = max(0.0, 7.5 - min(aisle_width_m, 7.5)) * 0.25
    score = (
        0.15 * path_length_m
        + 1.50 * num_gear_shifts
        + 0.03 * initial_heading_diff_deg
        + clr_term
        + aisle_term
        + (1.50 if is_recovery else 0.0)
    )
    if is_recovery:
        stage = 4
    elif num_gear_shifts >= 1:
        stage = 3
    elif initial_distance_m <= 3.0 and initial_heading_diff_deg <= 6.0:
        stage = 1
    else:
        stage = 2
    return (round(float(score), 4), stage)


def verify_pose_with_expert_pilot(
    sim: CoreParkingSimulator,
    target_bay_id: str,
    initial_state: VehicleState,
    extra_obstacles: tuple[ObstacleSpec, ...] = (),
    force_multipoint: bool = False,
    forward_target_lx: float | None = None,
    forward_target_ly: float = 0.0,
    max_steps: int = 550,
) -> tuple[bool, list[tuple[float, float]], dict[str, float]]:
    """Run actual forward-in-time physics & PARKING_COMPLETED_HOLD verification (never reversed pull-out!)."""
    vp = sim.vehicle_params
    try:
        sim.reset(target_bay_id, initial_state, extra_obstacles=extra_obstacles)
    except ValueError:
        return (False, [], {})

    gx, gy, gth = sim.goal_pose
    lx0, ly0, lth0 = _to_goal_local(sim.goal_pose, sim.state)
    init_dist_m = math.hypot(lx0, ly0)
    init_head_deg = abs(math.degrees(lth0))

    need_fwd = (
        force_multipoint
        or (forward_target_lx is not None)
        or (sim.state.engaged_gear == 1)
        or (lx0 < 4.6 and (abs(ly0) > 0.22 or abs(lth0) > 0.20))
    )
    phase = "fwd_stage" if need_fwd else "rev_track"
    tgt_lx = forward_target_lx if forward_target_lx is not None else min(6.2, max(5.1, lx0 + 1.25))

    actions: list[tuple[float, float]] = []
    gears = [sim.state.engaged_gear]
    min_clr = math.inf
    path_len_m = 0.0
    realigned_once = False

    for _ in range(max_steps):
        prev_xy = (sim.state.x, sim.state.y)
        lx, ly, lth = _to_goal_local((gx, gy, gth), sim.state)

        if phase == "fwd_stage":
            if lx >= tgt_lx or (
                not force_multipoint
                and forward_target_lx is None
                and lx >= 4.9
                and abs(ly - forward_target_ly) <= 0.14
                and abs(lth) <= 0.12
            ):
                act = (0.0, 0.0)
                if abs(sim.state.v) <= 0.01:
                    phase = "rev_track"
            else:
                ey = ly - forward_target_ly
                th_des = float(np.clip(math.atan(-0.80 * ey), -0.55, 0.55))
                th_err = wrap_angle(th_des - lth)
                ad = float(np.clip(math.atan(vp.wheelbase_m * 2.6 * th_err) / vp.max_steer_rad, -1.0, 1.0))
                av = float(np.clip(0.14 + 0.35 * max(0.0, tgt_lx - lx), 0.14, 0.50))
                act = (av, ad)
        else:
            if (not realigned_once) and (3.2 <= lx <= 3.9) and (abs(ly) > 0.17 or abs(lth) > 0.15):
                act = (0.0, 0.0)
                if abs(sim.state.v) <= 0.01:
                    realigned_once = True
                    tgt_lx = 5.30
                    forward_target_ly = 0.0
                    phase = "fwd_stage"
            elif lx <= 0.02 and math.hypot(lx, ly) <= 0.06 and abs(lth) <= math.radians(2.0):
                act = (0.0, 0.0)
            elif lx <= -0.02:
                if math.hypot(lx, ly) <= 0.07 and abs(lth) <= math.radians(2.2):
                    act = (0.0, 0.0)
                else:
                    ad = float(np.clip((2.2 * (-lth) + 1.2 * (-ly)) / vp.max_steer_rad, -1.0, 1.0))
                    act = (0.14, ad)
            else:
                if lx > 4.2:
                    max_ang, ky, kth = 0.72, 0.55, 2.5
                elif lx > 2.2:
                    max_ang, ky, kth = 0.24, 0.65, 2.9
                else:
                    max_ang, ky, kth = 0.10, 0.75, 3.2
                th_des = float(np.clip(math.atan(ky * ly), -max_ang, max_ang))
                th_err = wrap_angle(th_des - lth)
                denom = max(0.35, min(1.0, 0.3 + 0.3 * lx))
                ad = float(
                    np.clip(math.atan(-vp.wheelbase_m * kth * th_err / denom) / vp.max_steer_rad, -1.0, 1.0)
                )
                spd = float(np.clip(0.10 + 0.28 * lx, 0.10, 0.56))
                if abs(th_err) > 0.28:
                    spd = min(spd, 0.28)
                act = (-spd, ad)

        actions.append((float(act[0]), float(act[1])))
        res = sim.step(act)
        path_len_m += math.hypot(sim.state.x - prev_xy[0], sim.state.y - prev_xy[1])
        assert sim.scene is not None
        if not res.terminated or res.outcome == "success":
            min_clr = min(min_clr, sim.scene.exact_clearance_m(sim.state))
        if sim.state.engaged_gear != gears[-1]:
            gears.append(sim.state.engaged_gear)

        if res.terminated or res.truncated:
            if res.outcome == "success":
                metrics = {
                    "elapsed_time_s": round(sim.controller.elapsed_time_s, 4),
                    "path_length_m": round(path_len_m, 4),
                    "num_gear_shifts": float(len(gears) - 1),
                    "min_clearance_m": round(float(min_clr), 4),
                    "initial_distance_m": round(init_dist_m, 4),
                    "initial_heading_diff_deg": round(init_head_deg, 4),
                    "final_position_error_m": round(res.gt_success_detail.position_error_m, 5),
                    "final_heading_error_deg": round(res.gt_success_detail.heading_error_deg, 4),
                }
                return (True, actions, metrics)
            return (False, actions, {})

    return (False, actions, {})


def _simulate_pullout_pose(
    sim: CoreParkingSimulator,
    bay: ParkingBay,
    extra_obstacles: tuple[ObstacleSpec, ...],
    command_phases: list[tuple[int, float, float]],
    final_gear: int = -1,
) -> VehicleState | None:
    """Drive out from bay's parked goal pose using real forward/reverse physics, returning stopped pose if collision-free."""
    start = bay.goal_vehicle_state(sim.vehicle_params)
    start.engaged_gear = 1
    sim.reset(bay.id, start, extra_obstacles=extra_obstacles)

    last_safe = sim.state.copy()
    for n_steps, av, ad in command_phases:
        for _ in range(n_steps):
            res = sim.step((av, ad))
            if res.terminated:
                return last_safe
            if sim.scene is not None and sim.scene.exact_clearance_m(sim.state) >= 0.06:
                last_safe = sim.state.copy()

    cand = last_safe.copy()
    cand.v = 0.0
    cand.delta = 0.0
    cand.engaged_gear = final_gear
    assert sim.scene is not None
    if sim.scene.check_state(cand).violated:
        return None
    return cand


def build_step5_expert_dataset(
    cfg: dict[str, Any] | None = None,
    layout: ParkingLotLayout | None = None,
    save_path: str | Path | None = None,
) -> dict[str, Any]:
    """Generate multi-mode pull-out poses across all 17 rear bays, verify via forward replay, and split by trajectory ID."""
    loaded_cfg = load_v18_config(cfg)
    vp = VehicleParams.from_config(loaded_cfg)
    lot = layout if layout is not None else ParkingLotLayout.load(loaded_cfg)
    sim = CoreParkingSimulator(loaded_cfg, lot)
    snap_env = ParkingV18Env(loaded_cfg, lot)

    records: list[InitialPoseRecord] = []
    rec_counter = 0

    # 1) Record verified_impossible entries for the 7 geometrically impossible bays (Section 15 classification 3)
    feas_audit = audit_all_bays_feasibility(loaded_cfg, lot)
    for imp_id in feas_audit["geometrically_impossible_ids"]:
        ibay = lot.get_bay(imp_id)
        gst = ibay.goal_vehicle_state(vp)
        rec_counter += 1
        records.append(
            InitialPoseRecord(
                record_id=f"rec_{rec_counter:04d}",
                pullout_trajectory_id=f"impossible_{imp_id}",
                target_bay_id=imp_id,
                parking_style=ibay.parking_style,
                pullout_type="none_impossible_bay",
                feasibility_class="verified_impossible",
                split="none",
                curriculum_stage=0,
                bucket_tag="impossible",
                difficulty_score=0.0,
                initial_state=gst.to_dict(),
                extra_obstacles=[],
                expert_actions=[],
                metrics={},
            )
        )

    # 2) Generate pull-out trajectories across ALL 17 feasible rear bays covering all 6 pull-out types!
    rear_bays = lot.selectable_rear_bays()
    for bay_idx, bay in enumerate(rear_bays):
        open_turn = 1.0 if (bay.aisle_heading is not None and wrap_angle(bay.aisle_heading - bay.yaw) > 0.0) else -1.0
        aisle_w_est = 5.5 if bay.id == "bay_21" else (7.0 if bay.id in ("bay_19", "bay_20") else 8.5)
        neighbors = _neighbor_obstacles_for_bay(lot, bay, vp, max_neighbors=2)
        obs_dicts = [{"id": ob.id, "kind": ob.kind, "vertices": ob.vertices.tolist()} for ob in neighbors]

        # Mode A: straight_pullout (2 distinct trajectory lengths -> Stage 1 & Stage 2)
        for v_idx, pull_steps in enumerate((38, 48)):
            traj_id = f"traj_{bay.id}_straight_{v_idx}"
            cand = _simulate_pullout_pose(sim, bay, (), [(pull_steps, 0.50, 0.05 * open_turn)], final_gear=-1)
            if cand is None:
                continue
            ok, acts, met = verify_pose_with_expert_pilot(sim, bay.id, cand, ())
            rec_counter += 1
            diff, stg = (
                compute_difficulty_and_stage(
                    met["path_length_m"],
                    int(met["num_gear_shifts"]),
                    met["min_clearance_m"],
                    met["initial_distance_m"],
                    met["initial_heading_diff_deg"],
                    aisle_w_est,
                    is_recovery=False,
                )
                if ok
                else (0.0, 1)
            )
            records.append(
                InitialPoseRecord(
                    record_id=f"rec_{rec_counter:04d}",
                    pullout_trajectory_id=traj_id,
                    target_bay_id=bay.id,
                    parking_style=bay.parking_style,
                    pullout_type="straight_pullout",
                    feasibility_class="verified_feasible" if ok else "unverified",
                    split="pending",
                    curriculum_stage=stg,
                    bucket_tag=f"stage_{stg}",
                    difficulty_score=diff,
                    initial_state=cand.to_dict(),
                    extra_obstacles=[],
                    expert_actions=acts if ok else [],
                    metrics=met,
                )
            )

        # Mode B: steered_pullout (left/right steered aisle handover poses)
        for v_idx, steer_mag in enumerate((0.55, -0.45)):
            traj_id = f"traj_{bay.id}_steered_{v_idx}"
            cand = _simulate_pullout_pose(
                sim,
                bay,
                neighbors,
                [(34, 0.52, 0.0), (22, 0.48, steer_mag * open_turn)],
                final_gear=-1,
            )
            if cand is None:
                continue
            ok, acts, met = verify_pose_with_expert_pilot(sim, bay.id, cand, neighbors)
            rec_counter += 1
            diff, stg = (
                compute_difficulty_and_stage(
                    met["path_length_m"],
                    int(met["num_gear_shifts"]),
                    met["min_clearance_m"],
                    met["initial_distance_m"],
                    met["initial_heading_diff_deg"],
                    aisle_w_est,
                    is_recovery=False,
                )
                if ok
                else (0.0, 2)
            )
            records.append(
                InitialPoseRecord(
                    record_id=f"rec_{rec_counter:04d}",
                    pullout_trajectory_id=traj_id,
                    target_bay_id=bay.id,
                    parking_style=bay.parking_style,
                    pullout_type="steered_pullout",
                    feasibility_class="verified_feasible" if ok else "unverified",
                    split="pending",
                    curriculum_stage=stg,
                    bucket_tag="handover" if v_idx == 0 else f"stage_{stg}",
                    difficulty_score=diff,
                    initial_state=cand.to_dict(),
                    extra_obstacles=obs_dicts,
                    expert_actions=acts if ok else [],
                    metrics=met,
                )
            )

        # Mode C: mid_realignment (misaligned pose near bay mouth requiring trajectory correction)
        traj_mid = f"traj_{bay.id}_mid_realign"
        cand_mid = _simulate_pullout_pose(
            sim,
            bay,
            neighbors,
            [(28, 0.45, 0.0), (14, 0.38, 0.70 * open_turn)],
            final_gear=-1,
        )
        if cand_mid is not None:
            ok, acts, met = verify_pose_with_expert_pilot(sim, bay.id, cand_mid, neighbors)
            rec_counter += 1
            diff, stg = (
                compute_difficulty_and_stage(
                    met["path_length_m"],
                    int(met["num_gear_shifts"]),
                    met["min_clearance_m"],
                    met["initial_distance_m"],
                    met["initial_heading_diff_deg"],
                    aisle_w_est,
                    is_recovery=False,
                )
                if ok
                else (0.0, 2)
            )
            records.append(
                InitialPoseRecord(
                    record_id=f"rec_{rec_counter:04d}",
                    pullout_trajectory_id=traj_mid,
                    target_bay_id=bay.id,
                    parking_style=bay.parking_style,
                    pullout_type="mid_realignment",
                    feasibility_class="verified_feasible" if ok else "unverified",
                    split="pending",
                    curriculum_stage=stg,
                    bucket_tag=f"stage_{stg}",
                    difficulty_score=diff,
                    initial_state=cand_mid.to_dict(),
                    extra_obstacles=obs_dicts,
                    expert_actions=acts if ok else [],
                    metrics=met,
                )
            )

        # Mode D: multipoint_pullout (starts in Forward gear requiring explicit D -> R multi-point maneuver)
        traj_mp = f"traj_{bay.id}_multipoint"
        cand_mp = _simulate_pullout_pose(
            sim,
            bay,
            neighbors,
            [(30, 0.50, 0.0), (20, 0.45, 0.80 * open_turn), (12, -0.35, -0.60 * open_turn)],
            final_gear=1,
        )
        if cand_mp is not None:
            ok, acts, met = verify_pose_with_expert_pilot(
                sim, bay.id, cand_mp, neighbors, force_multipoint=True
            )
            rec_counter += 1
            diff, stg = (
                compute_difficulty_and_stage(
                    met["path_length_m"],
                    int(met["num_gear_shifts"]),
                    met["min_clearance_m"],
                    met["initial_distance_m"],
                    met["initial_heading_diff_deg"],
                    aisle_w_est,
                    is_recovery=False,
                )
                if ok
                else (0.0, 3)
            )
            records.append(
                InitialPoseRecord(
                    record_id=f"rec_{rec_counter:04d}",
                    pullout_trajectory_id=traj_mp,
                    target_bay_id=bay.id,
                    parking_style=bay.parking_style,
                    pullout_type="multipoint_pullout",
                    feasibility_class="verified_feasible" if ok else "unverified",
                    split="pending",
                    curriculum_stage=max(3, stg) if ok else 3,
                    bucket_tag="stage_3",
                    difficulty_score=diff,
                    initial_state=cand_mp.to_dict(),
                    extra_obstacles=obs_dicts,
                    expert_actions=acts if ok else [],
                    metrics=met,
                )
            )

        # Mode E: narrow_aisle_turn (sharp turn in aisle flanked by parked cars)
        traj_na = f"traj_{bay.id}_narrow_turn"
        cand_na = _simulate_pullout_pose(
            sim,
            bay,
            neighbors,
            [(33, 0.50, 0.0), (28, 0.46, 0.92 * open_turn)],
            final_gear=1,
        )
        if cand_na is not None:
            ok, acts, met = verify_pose_with_expert_pilot(sim, bay.id, cand_na, neighbors)
            rec_counter += 1
            diff, stg = (
                compute_difficulty_and_stage(
                    met["path_length_m"],
                    int(met["num_gear_shifts"]),
                    met["min_clearance_m"],
                    met["initial_distance_m"],
                    met["initial_heading_diff_deg"],
                    aisle_w_est,
                    is_recovery=False,
                )
                if ok
                else (0.0, 3)
            )
            records.append(
                InitialPoseRecord(
                    record_id=f"rec_{rec_counter:04d}",
                    pullout_trajectory_id=traj_na,
                    target_bay_id=bay.id,
                    parking_style=bay.parking_style,
                    pullout_type="narrow_aisle_turn",
                    feasibility_class="verified_feasible" if ok else "unverified",
                    split="pending",
                    curriculum_stage=stg,
                    bucket_tag="handover" if bay_idx % 2 == 1 else f"stage_{stg}",
                    difficulty_score=diff,
                    initial_state=cand_na.to_dict(),
                    extra_obstacles=obs_dicts,
                    expert_actions=acts if ok else [],
                    metrics=met,
                )
            )

    # 3) Mode F: obstacle_stop with full Section 17.1 Recovery Snapshots across perpendicular & angled bays!
    for rec_bay_id, fwd_lx in [("bay_15", 8.4), ("bay_16", 8.2), ("bay_17", 8.2), ("angled_06", 7.8), ("angled_11", 7.6), ("angled_01", 6.2)]:
        rbay = lot.get_bay(rec_bay_id)
        gpose = rbay.goal_rear_axle_pose(vp)
        gx, gy, gth = gpose
        c, s = math.cos(gth), math.sin(gth)
        pillar_loc = np.array([[4.10, 1.15], [4.45, 1.15], [4.45, 1.70], [4.10, 1.70]], dtype=np.float64)
        pillar_w = np.column_stack(
            [gx + pillar_loc[:, 0] * c - pillar_loc[:, 1] * s, gy + pillar_loc[:, 0] * s + pillar_loc[:, 1] * c]
        )
        pillar = ObstacleSpec(id=f"stall_pillar_{rec_bay_id}", kind="obstacle", vertices=pillar_w)
        n_obs = (pillar, *_neighbor_obstacles_for_bay(lot, rbay, vp, max_neighbors=1))
        st_stall = VehicleState(
            x=gx + 5.42 * c - 0.70 * s,
            y=gy + 5.42 * s + 0.70 * c,
            theta=wrap_angle(gth + 0.05),
            v=0.0,
            delta=0.0,
            engaged_gear=-1,
        )
        ok, acts, met = verify_pose_with_expert_pilot(
            sim,
            rec_bay_id,
            st_stall,
            n_obs,
            force_multipoint=True,
            forward_target_lx=fwd_lx,
            forward_target_ly=-0.08,
        )
        if ok:
            # Capture genuine Section 17.1 Recovery Snapshot after 3 seconds (30 steps) of stalled stop
            snap_env.reset(
                options={
                    "target_bay_id": rec_bay_id,
                    "initial_state": st_stall,
                    "extra_obstacles": n_obs,
                }
            )
            for _ in range(30):
                snap_env.step((0.0, 0.0))
            snapshot = snap_env.get_recovery_snapshot()
            # Re-verify that replaying from the restored snapshot also succeeds 100%!
            snap_env.reset(options={"recovery_snapshot": snapshot, "reset_elapsed_time": True})
            snap_ok = False
            for act in acts:
                _, _, term, trunc, inf = snap_env.step(act)
                if term or trunc:
                    snap_ok = bool(inf["is_success"])
                    break
            if snap_ok:
                rec_counter += 1
                diff, _ = compute_difficulty_and_stage(
                    met["path_length_m"],
                    int(met["num_gear_shifts"]),
                    met["min_clearance_m"],
                    met["initial_distance_m"],
                    met["initial_heading_diff_deg"],
                    7.5,
                    is_recovery=True,
                )
                records.append(
                    InitialPoseRecord(
                        record_id=f"rec_{rec_counter:04d}",
                        pullout_trajectory_id=f"traj_{rec_bay_id}_obstacle_stop",
                        target_bay_id=rec_bay_id,
                        parking_style=rbay.parking_style,
                        pullout_type="obstacle_stop",
                        feasibility_class="verified_feasible",
                        split="pending",
                        curriculum_stage=4,
                        bucket_tag="recovery",
                        difficulty_score=diff,
                        initial_state=st_stall.to_dict(),
                        extra_obstacles=[{"id": o.id, "kind": o.kind, "vertices": o.vertices.tolist()} for o in n_obs],
                        expert_actions=acts,
                        recovery_snapshot=snapshot,
                        metrics=met,
                    )
                )

    snap_env.close()

    # 4) Trajectory-unit deterministic stratified split into train (70%) / val (15%) / test (15%)
    #    Strictly BEFORE any mirror augmentation (Section 5.3 & 15)!
    verified_trajs: list[str] = []
    seen_traj: set[str] = set()
    for r in records:
        if r.feasibility_class == "verified_feasible":
            if r.pullout_trajectory_id not in seen_traj:
                seen_traj.add(r.pullout_trajectory_id)
                verified_trajs.append(r.pullout_trajectory_id)
        elif r.split == "pending":
            r.split = "none"

    rng = np.random.default_rng(int(loaded_cfg["meta"]["seed"]))
    perm = rng.permutation(len(verified_trajs))
    n_total = len(verified_trajs)
    n_val = max(3, int(round(0.15 * n_total)))
    n_test = max(3, int(round(0.15 * n_total)))
    val_ids = {verified_trajs[i] for i in perm[:n_val]}
    test_ids = {verified_trajs[i] for i in perm[n_val : n_val + n_test]}
    train_ids = {verified_trajs[i] for i in perm[n_val + n_test :]}

    for r in records:
        if r.feasibility_class != "verified_feasible":
            continue
        if r.pullout_trajectory_id in train_ids:
            r.split = "train"
        elif r.pullout_trajectory_id in val_ids:
            r.split = "val"
        else:
            r.split = "test"

    per_bay_status: dict[str, dict[str, int]] = {}
    for b in rear_bays:
        b_recs = [r for r in records if r.target_bay_id == b.id]
        per_bay_status[b.id] = {
            "verified_feasible": sum(1 for r in b_recs if r.feasibility_class == "verified_feasible"),
            "unverified": sum(1 for r in b_recs if r.feasibility_class == "unverified"),
            "multipoint_verified": sum(
                1
                for r in b_recs
                if r.feasibility_class == "verified_feasible" and r.metrics.get("num_gear_shifts", 0.0) >= 1.0
            ),
        }

    dataset = {
        "dataset_version": "v18_step5_expert_0.1.0",
        "seed": int(loaded_cfg["meta"]["seed"]),
        "total_records": len(records),
        "counts_by_feasibility": {
            fc: sum(1 for r in records if r.feasibility_class == fc)
            for fc in FEASIBILITY_CLASSES
        },
        "counts_by_split": {
            sp: sum(1 for r in records if r.split == sp)
            for sp in ("train", "val", "test", "none")
        },
        "counts_by_pullout_type": {
            pt: sum(1 for r in records if r.pullout_type == pt and r.feasibility_class == "verified_feasible")
            for pt in PULLOUT_TYPES
        },
        "per_bay_verification_status": per_bay_status,
        "records": [r.to_dict() for r in records],
    }

    verify_dataset_split_integrity(dataset)

    if save_path is not None:
        target = Path(save_path)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(dataset, indent=2, ensure_ascii=False), encoding="utf-8")

    return dataset


def verify_dataset_split_integrity(dataset: dict[str, Any]) -> None:
    """Assert zero trajectory overlap and zero pose / mirrored-pose overlap across train, val, and test (Section 15)."""
    by_split: dict[str, list[InitialPoseRecord]] = {"train": [], "val": [], "test": []}
    for raw in dataset["records"]:
        rec = InitialPoseRecord.from_dict(raw)
        if rec.split in by_split:
            by_split[rec.split].append(rec)

    traj_sets = {sp: {r.pullout_trajectory_id for r in recs} for sp, recs in by_split.items()}
    if (traj_sets["train"] & traj_sets["val"]) or (traj_sets["train"] & traj_sets["test"]) or (
        traj_sets["val"] & traj_sets["test"]
    ):
        raise ValueError("Trajectory ID leakage across train/val/test splits!")

    # Check pose AND Y-mirrored pose disjointness across splits
    split_names = ("train", "val", "test")
    for i in range(len(split_names)):
        for j in range(i + 1, len(split_names)):
            for ra in by_split[split_names[i]]:
                xa, ya, tha = float(ra.initial_state["x"]), float(ra.initial_state["y"]), float(ra.initial_state["theta"])
                for rb in by_split[split_names[j]]:
                    xb, yb, thb = float(rb.initial_state["x"]), float(rb.initial_state["y"]), float(rb.initial_state["theta"])
                    direct_close = (
                        ra.target_bay_id == rb.target_bay_id
                        and math.hypot(xa - xb, ya - yb) < 1e-3
                        and abs(wrap_angle(tha - thb)) < 1e-3
                    )
                    mirror_close = (
                        math.hypot(xa - xb, (-ya) - yb) < 1e-3
                        and abs(wrap_angle((-tha) - thb)) < 1e-3
                    )
                    if direct_close or mirror_close:
                        raise ValueError(
                            f"Pose/mirror overlap between {split_names[i]} ({ra.record_id}) and {split_names[j]} ({rb.record_id})"
                        )


def collect_expert_transitions(
    dataset: dict[str, Any],
    split: str = "train",
    max_episodes: int | None = None,
    cfg: dict[str, Any] | None = None,
) -> dict[str, np.ndarray]:
    """Roll out verified expert episodes in ParkingV18Env to collect (obs, actions, rewards, next_obs, terminated)."""
    loaded_cfg = load_v18_config(cfg)
    env = ParkingV18Env(cfg=loaded_cfg)

    obs_list: list[np.ndarray] = []
    act_list: list[np.ndarray] = []
    rew_list: list[float] = []
    next_obs_list: list[np.ndarray] = []
    term_list: list[bool] = []

    recs = [
        InitialPoseRecord.from_dict(r)
        for r in dataset["records"]
        if r["feasibility_class"] == "verified_feasible" and r["split"] == split
    ]
    if max_episodes is not None:
        recs = recs[:max_episodes]

    for rec in recs:
        obs, _ = env.reset(options=rec.to_episode_options())
        for act in rec.expert_actions:
            act_arr = np.asarray(act, dtype=np.float32)
            next_obs, rew, term, trunc, info = env.step(act_arr)
            obs_list.append(obs.copy())
            act_list.append(act_arr)
            rew_list.append(float(rew))
            next_obs_list.append(next_obs.copy())
            term_list.append(bool(term))
            obs = next_obs
            if term or trunc:
                if not info["is_success"]:
                    env.close()
                    raise RuntimeError(f"Verified expert record {rec.record_id} failed replay: {info['outcome']}")
                break

    env.close()
    return {
        "obs": np.asarray(obs_list, dtype=np.float32),
        "actions": np.asarray(act_list, dtype=np.float32),
        "rewards": np.asarray(rew_list, dtype=np.float32),
        "next_obs": np.asarray(next_obs_list, dtype=np.float32),
        "terminated": np.asarray(term_list, dtype=bool),
    }
