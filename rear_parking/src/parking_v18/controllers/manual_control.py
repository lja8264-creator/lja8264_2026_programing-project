"""Manual driving & deterministic trajectory replay controller sharing the exact v1.8 Gear FSM."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

import numpy as np

from parking_v18.controllers.gear_fsm import LowLevelController, PolicyStepResult
from parking_v18.vehicle.kinematics import VehicleState


@dataclass(frozen=True)
class ManualReplayResult:
    final_state: VehicleState
    total_policy_steps: int
    total_physics_steps: int
    elapsed_time_s: float
    trajectory_xytheta: np.ndarray


class ManualDrivingController:
    """Manual & scripted driving adapter enforcing identical FSM and low-level control (Section 6.1)."""

    def __init__(self, controller: LowLevelController) -> None:
        self.controller = controller

    @staticmethod
    def key_state_to_action(
        throttle_forward: bool = False,
        throttle_reverse: bool = False,
        steer_left: bool = False,
        steer_right: bool = False,
        speed_scale: float = 1.0,
        steer_scale: float = 1.0,
    ) -> tuple[float, float]:
        """Map discrete manual key inputs into normalized [-1, 1]^2 policy actions."""
        s_scale = float(np.clip(speed_scale, 0.0, 1.0))
        d_scale = float(np.clip(steer_scale, 0.0, 1.0))
        if throttle_forward and not throttle_reverse:
            a_v = s_scale
        elif throttle_reverse and not throttle_forward:
            a_v = -s_scale
        else:
            a_v = 0.0

        if steer_left and not steer_right:
            a_delta = d_scale
        elif steer_right and not steer_left:
            a_delta = -d_scale
        else:
            a_delta = 0.0
        return (a_v, a_delta)

    def step_command(
        self,
        state: VehicleState,
        normalized_action: Sequence[float],
    ) -> PolicyStepResult:
        return self.controller.step_policy(state, (float(normalized_action[0]), float(normalized_action[1])))

    def replay_actions(
        self,
        initial_state: VehicleState,
        actions: Iterable[Sequence[float]],
    ) -> ManualReplayResult:
        state = initial_state.copy()
        self.controller.reset(state)
        poses = [state.pose_array()]
        policy_steps = 0
        for act in actions:
            self.step_command(state, act)
            poses.append(state.pose_array())
            policy_steps += 1
        return ManualReplayResult(
            final_state=state,
            total_policy_steps=policy_steps,
            total_physics_steps=self.controller.physics_steps,
            elapsed_time_s=self.controller.elapsed_time_s,
            trajectory_xytheta=np.vstack(poses),
        )
