"""Step 3 manual parking scenario definitions and open-loop trajectory recording/replay (v1.8 Section 25 Step 3)."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

import numpy as np

from parking_v18.config import load_v18_config
from parking_v18.envs.core_sim import CoreParkingSimulator, SimStepResult
from parking_v18.geometry.lot_map import ObstacleSpec, ParkingLotLayout
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, wrap_angle


@dataclass(frozen=True)
class ManualParkingScenario:
    """Self-contained manual parking scenario with recorded open-loop normalized command sequence."""

    scenario_id: str
    parking_type: str
    description: str
    target_bay_id: str
    initial_state: VehicleState
    extra_obstacles: tuple[ObstacleSpec, ...]
    actions: tuple[tuple[float, float], ...]


@dataclass
class ManualScenarioReplayReport:
    scenario_id: str
    parking_type: str
    target_bay_id: str
    final_result: SimStepResult
    final_state: VehicleState
    policy_steps: int
    physics_steps: int
    elapsed_time_s: float
    gear_sequence: list[int]
    step_rewards: list[float]
    step_shaping_rewards: list[float]
    initial_phi: float


def _goal_local_to_world(
    goal_pose: tuple[float, float, float],
    lx: float,
    ly: float,
    lth: float,
    engaged_gear: int = -1,
) -> VehicleState:
    gx, gy, gth = goal_pose
    c, s = math.cos(gth), math.sin(gth)
    return VehicleState(
        x=gx + lx * c - ly * s,
        y=gy + lx * s + ly * c,
        theta=wrap_angle(gth + lth),
        v=0.0,
        delta=0.0,
        engaged_gear=engaged_gear,
    )


def _world_to_goal_local(
    goal_pose: tuple[float, float, float],
    state: VehicleState,
) -> tuple[float, float, float]:
    gx, gy, gth = goal_pose
    c, s = math.cos(gth), math.sin(gth)
    dx = state.x - gx
    dy = state.y - gy
    return (dx * c + dy * s, -dx * s + dy * c, wrap_angle(state.theta - gth))


def _local_box_to_world(goal_pose: tuple[float, float, float], local_verts: np.ndarray) -> np.ndarray:
    gx, gy, gth = goal_pose
    c, s = math.cos(gth), math.sin(gth)
    return np.column_stack(
        [
            gx + local_verts[:, 0] * c - local_verts[:, 1] * s,
            gy + local_verts[:, 0] * s + local_verts[:, 1] * c,
        ]
    )


def _reverse_pilot_action(
    lx: float,
    ly: float,
    lth: float,
    vp: VehicleParams,
    y_target: float = 0.0,
) -> tuple[float, float]:
    ey = ly - y_target
    if lx <= 0.02 and math.hypot(lx, ey) <= 0.06 and abs(lth) <= math.radians(2.0):
        return (0.0, 0.0)
    if lx <= -0.02:
        if math.hypot(lx, ey) <= 0.07 and abs(lth) <= math.radians(2.2):
            return (0.0, 0.0)
        steer = np.clip((2.2 * (-lth) + 1.2 * (-ey)) / vp.max_steer_rad, -1.0, 1.0)
        return (0.15, float(steer))

    if lx > 4.2:
        max_ang, ky, kth = 0.78, 0.55, 2.4
    elif lx > 2.2:
        max_ang, ky, kth = 0.28, 0.65, 2.8
    else:
        max_ang, ky, kth = 0.12, 0.75, 3.2

    th_des = float(np.clip(math.atan(ky * ey), -max_ang, max_ang))
    th_err = wrap_angle(th_des - lth)
    desired_kappa = -(kth * th_err) / max(0.35, min(1.0, 0.3 + 0.3 * lx))
    delta_des = math.atan(vp.wheelbase_m * desired_kappa)
    a_delta = float(np.clip(delta_des / vp.max_steer_rad, -1.0, 1.0))

    spd_norm = float(np.clip(0.10 + 0.30 * lx, 0.10, 0.58))
    if abs(th_err) > 0.30:
        spd_norm = min(spd_norm, 0.32)
    return (-spd_norm, a_delta)


def _forward_pilot_action(
    lx: float,
    ly: float,
    lth: float,
    target_lx: float,
    vp: VehicleParams,
    y_target: float = 0.0,
    ky: float = 0.80,
) -> tuple[tuple[float, float], bool]:
    if lx >= target_lx:
        return (0.0, 0.0), True
    ey = ly - y_target
    th_des = float(np.clip(math.atan(-ky * ey), -0.55, 0.55))
    th_err = wrap_angle(th_des - lth)
    delta_des = math.atan(vp.wheelbase_m * (2.6 * th_err))
    a_delta = float(np.clip(delta_des / vp.max_steer_rad, -1.0, 1.0))
    rem = target_lx - lx
    a_v = float(np.clip(0.12 + 0.35 * rem, 0.12, 0.52))
    return (a_v, a_delta), False


def _record_open_loop_commands(
    sim: CoreParkingSimulator,
    target_bay_id: str,
    initial_state: VehicleState,
    extra_obstacles: tuple[ObstacleSpec, ...],
    pilot_mode: str,
    max_steps: int = 700,
) -> tuple[tuple[float, float], ...]:
    vp = sim.vehicle_params
    sim.reset(target_bay_id, initial_state, extra_obstacles=extra_obstacles)
    goal_pose = sim.goal_pose
    phase = pilot_mode
    recorded: list[tuple[float, float]] = []

    for _ in range(max_steps):
        lx, ly, lth = _world_to_goal_local(goal_pose, sim.state)
        if phase == "multipoint_leg1_fwd":
            act, done_fwd = _forward_pilot_action(lx, ly, lth, target_lx=6.4, vp=vp, y_target=0.22)
            if done_fwd:
                act = (0.0, 0.0)
                if abs(sim.state.v) <= 0.01:
                    phase = "multipoint_leg2_rev"
        elif phase == "multipoint_leg2_rev":
            if lx <= 3.7:
                act = (0.0, 0.0)
                if abs(sim.state.v) <= 0.01:
                    phase = "multipoint_leg3_fwd"
            else:
                act = _reverse_pilot_action(lx, ly, lth, vp, y_target=0.20)
        elif phase == "multipoint_leg3_fwd":
            act, done_fwd = _forward_pilot_action(lx, ly, lth, target_lx=5.4, vp=vp, y_target=0.0)
            if done_fwd:
                act = (0.0, 0.0)
                if abs(sim.state.v) <= 0.01:
                    phase = "reverse_final"
        elif phase == "escape_obstacle_forward":
            act, done_fwd = _forward_pilot_action(
                lx, ly, lth, target_lx=8.4, vp=vp, y_target=-0.08, ky=0.85
            )
            if done_fwd:
                act = (0.0, 0.0)
                if abs(sim.state.v) <= 0.01:
                    phase = "reverse_final"
        else:
            act = _reverse_pilot_action(lx, ly, lth, vp, y_target=0.0)

        recorded.append((float(act[0]), float(act[1])))
        res = sim.step(act)
        if res.terminated or res.truncated:
            break

    return tuple(recorded)


def build_step3_manual_scenarios(
    cfg: dict[str, Any] | None = None,
    layout: ParkingLotLayout | None = None,
) -> list[ManualParkingScenario]:
    """Build all 6 canonical Step 3 manual parking scenarios with open-loop command sequences."""
    loaded_cfg = load_v18_config(cfg)
    vp = VehicleParams.from_config(loaded_cfg)
    lot = layout if layout is not None else ParkingLotLayout.load(loaded_cfg)
    recorder_sim = CoreParkingSimulator(loaded_cfg, lot)

    scenarios: list[ManualParkingScenario] = []

    # 1. Easy perpendicular bay (bay_19, open neighbor bays)
    g19 = lot.get_bay("bay_19").goal_rear_axle_pose(vp)
    init_1 = _goal_local_to_world(g19, lx=5.20, ly=0.65, lth=0.28, engaged_gear=-1)
    obs_1: tuple[ObstacleSpec, ...] = ()
    acts_1 = _record_open_loop_commands(recorder_sim, "bay_19", init_1, obs_1, "direct_reverse")
    scenarios.append(
        ManualParkingScenario(
            scenario_id="step3_01_easy_perpendicular",
            parking_type="easy_perpendicular",
            description="쉬운 직각 주차칸 (bay_19, 여유 통로에서 단일 후진 진입)",
            target_bay_id="bay_19",
            initial_state=init_1,
            extra_obstacles=obs_1,
            actions=acts_1,
        )
    )

    # 2. Narrow perpendicular bay (bay_21, width=2.461m, narrow 5.5m aisle + parked neighbors)
    g21 = lot.get_bay("bay_21").goal_rear_axle_pose(vp)
    init_2 = _goal_local_to_world(g21, lx=5.10, ly=0.40, lth=0.26, engaged_gear=-1)
    obs_2 = (
        lot.get_bay("bay_20").spawn_parked_vehicle(vp),
        lot.get_bay("bay_19").spawn_parked_vehicle(vp),
    )
    acts_2 = _record_open_loop_commands(recorder_sim, "bay_21", init_2, obs_2, "direct_reverse")
    scenarios.append(
        ManualParkingScenario(
            scenario_id="step3_02_narrow_perpendicular",
            parking_type="narrow_perpendicular",
            description="좁은 직각 주차칸 (bay_21, 폭 2.461m·통로 5.5m·인접 주차차량 배치)",
            target_bay_id="bay_21",
            initial_state=init_2,
            extra_obstacles=obs_2,
            actions=acts_2,
        )
    )

    # 3. Diagonal / angled bay (angled_06, 60-deg echelon bay flanked by parked neighbors)
    ga6 = lot.get_bay("angled_06").goal_rear_axle_pose(vp)
    init_3 = _goal_local_to_world(ga6, lx=6.20, ly=1.50, lth=0.65, engaged_gear=-1)
    obs_3 = (
        lot.get_bay("angled_04").spawn_parked_vehicle(vp),
        lot.get_bay("angled_08").spawn_parked_vehicle(vp),
    )
    acts_3 = _record_open_loop_commands(recorder_sim, "angled_06", init_3, obs_3, "direct_reverse")
    scenarios.append(
        ManualParkingScenario(
            scenario_id="step3_03_angled_diagonal",
            parking_type="angled_diagonal",
            description="사선 주차칸 (angled_06, 60도 사선 통로 및 양옆 주차차량 배치)",
            target_bay_id="angled_06",
            initial_state=init_3,
            extra_obstacles=obs_3,
            actions=acts_3,
        )
    )

    # 4. Wall-adjacent bay (bay_15, concrete wall 5cm outside outer bay boundary + neighbor car in bay_16)
    g15 = lot.get_bay("bay_15").goal_rear_axle_pose(vp)
    init_4 = _goal_local_to_world(g15, lx=5.40, ly=0.70, lth=0.32, engaged_gear=-1)
    wall_local = np.array([[-1.30, -1.70], [4.00, -1.70], [4.00, -1.39], [-1.30, -1.39]], dtype=np.float64)
    obs_4 = (
        ObstacleSpec(id="side_concrete_wall", kind="wall", vertices=_local_box_to_world(g15, wall_local)),
        lot.get_bay("bay_16").spawn_parked_vehicle(vp),
    )
    acts_4 = _record_open_loop_commands(recorder_sim, "bay_15", init_4, obs_4, "direct_reverse")
    scenarios.append(
        ManualParkingScenario(
            scenario_id="step3_04_wall_adjacent",
            parking_type="wall_adjacent",
            description="벽 옆 주차칸 (bay_15, 외측 주차선 5cm 옆 콘크리트 벽 + bay_16 주차차량)",
            target_bay_id="bay_15",
            initial_state=init_4,
            extra_obstacles=obs_4,
            actions=acts_4,
        )
    )

    # 5. Multi-point D -> R -> D -> R parking (bay_20 flanked by parked cars in bay_19 and bay_21)
    g20 = lot.get_bay("bay_20").goal_rear_axle_pose(vp)
    init_5 = _goal_local_to_world(g20, lx=4.90, ly=-1.05, lth=0.62, engaged_gear=1)
    obs_5 = (
        lot.get_bay("bay_19").spawn_parked_vehicle(vp),
        lot.get_bay("bay_21").spawn_parked_vehicle(vp),
    )
    acts_5 = _record_open_loop_commands(recorder_sim, "bay_20", init_5, obs_5, "multipoint_leg1_fwd")
    scenarios.append(
        ManualParkingScenario(
            scenario_id="step3_05_multi_point",
            parking_type="multi_point",
            description="다단 주차 (bay_20, 양옆 주차차량 사이 D->R->D->R 4단 전후진 정렬)",
            target_bay_id="bay_20",
            initial_state=init_5,
            extra_obstacles=obs_5,
            actions=acts_5,
        )
    )

    # 6. Obstacle-front stall recovery (bay_15, stalled in R directly blocked by rear-left aisle pillar -> R->D->R)
    init_6 = _goal_local_to_world(g15, lx=5.42, ly=0.70, lth=0.05, engaged_gear=-1)
    pillar_local = np.array([[4.10, 1.15], [4.45, 1.15], [4.45, 1.70], [4.10, 1.70]], dtype=np.float64)
    obs_6 = (
        ObstacleSpec(
            id="blocking_aisle_pillar",
            kind="obstacle",
            vertices=_local_box_to_world(g15, pillar_local),
        ),
        lot.get_bay("bay_16").spawn_parked_vehicle(vp),
    )
    acts_6 = _record_open_loop_commands(recorder_sim, "bay_15", init_6, obs_6, "escape_obstacle_forward")
    scenarios.append(
        ManualParkingScenario(
            scenario_id="step3_06_obstacle_stall_recovery",
            parking_type="obstacle_stall_recovery",
            description="장애물 앞 회복 (bay_15, 후방 통로 기둥 앞 정지 상태에서 전진 회피·재정렬 후 후진 완료)",
            target_bay_id="bay_15",
            initial_state=init_6,
            extra_obstacles=obs_6,
            actions=acts_6,
        )
    )

    return scenarios


def replay_recorded_scenario(
    scenario: ManualParkingScenario,
    cfg: dict[str, Any] | None = None,
    layout: ParkingLotLayout | None = None,
) -> ManualScenarioReplayReport:
    """Replay a recorded open-loop (a_v, a_delta) command sequence purely through CoreParkingSimulator."""
    sim = CoreParkingSimulator(cfg=cfg, layout=layout)
    sim.reset(
        target_bay_id=scenario.target_bay_id,
        initial_state=scenario.initial_state,
        extra_obstacles=scenario.extra_obstacles,
    )
    initial_phi = sim.current_phi(sim.state)
    gear_seq = [sim.state.engaged_gear]
    step_rewards: list[float] = []
    step_shaping_rewards: list[float] = []
    last_res: SimStepResult | None = None

    for act in scenario.actions:
        last_res = sim.step(act)
        step_rewards.append(last_res.reward)
        step_shaping_rewards.append(last_res.reward_breakdown.shaping)
        if sim.state.engaged_gear != gear_seq[-1]:
            gear_seq.append(sim.state.engaged_gear)
        if last_res.terminated or last_res.truncated:
            break

    assert last_res is not None
    return ManualScenarioReplayReport(
        scenario_id=scenario.scenario_id,
        parking_type=scenario.parking_type,
        target_bay_id=scenario.target_bay_id,
        final_result=last_res,
        final_state=sim.state.copy(),
        policy_steps=sim.policy_steps,
        physics_steps=sim.controller.physics_steps,
        elapsed_time_s=sim.controller.elapsed_time_s,
        gear_sequence=gear_seq,
        step_rewards=step_rewards,
        step_shaping_rewards=step_shaping_rewards,
        initial_phi=initial_phi,
    )
