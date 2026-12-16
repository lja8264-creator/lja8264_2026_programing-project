"""Gear transition FSM and 100Hz low-level vehicle controller (v1.8 Sections 5, 6, 10)."""
from __future__ import annotations

from collections import deque
from dataclasses import asdict, dataclass
from enum import IntEnum
import math
from typing import Any, Callable

import numpy as np

from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, integrate_kinematics


class GearFSMState(IntEnum):
    """Five mandatory Gear FSM states (v1.8 Section 6)."""

    MOVING_FORWARD = 0
    MOVING_REVERSE = 1
    STOPPED = 2
    BRAKING_TO_SHIFT = 3
    SHIFTING = 4


@dataclass(frozen=True)
class GearFSMParams:
    command_deadzone: float = 0.05
    physical_stop_speed_mps: float = 0.05
    reverse_intent_hold_s: float = 0.30
    shift_duration_s: float = 0.35
    physics_dt_s: float = 0.01
    substeps_per_policy_step: int = 10
    max_queue_len_Lq: int = 0
    command_delay_substeps: int = 0

    @property
    def reverse_intent_hold_steps(self) -> int:
        return int(round(self.reverse_intent_hold_s / self.physics_dt_s))

    @property
    def shift_duration_steps(self) -> int:
        return int(round(self.shift_duration_s / self.physics_dt_s))

    @classmethod
    def from_config(cls, cfg: dict[str, Any]) -> "GearFSMParams":
        g = cfg["gear_fsm"]
        c = cfg["control"]
        obs = cfg["observation"]
        return cls(
            command_deadzone=float(g["command_deadzone"]),
            physical_stop_speed_mps=float(g["physical_stop_speed_mps"]),
            reverse_intent_hold_s=float(g["reverse_intent_hold_s"]),
            shift_duration_s=float(g["shift_duration_s"]),
            physics_dt_s=float(c["physics_dt_s"]),
            substeps_per_policy_step=int(c["substeps_per_policy_step"]),
            max_queue_len_Lq=int(obs.get("max_queue_len_Lq", 0)),
            command_delay_substeps=int(c.get("command_delay_substeps", 0)),
        )


@dataclass(frozen=True)
class DecodedCommand:
    raw_action: tuple[float, float]
    env_action: tuple[float, float]
    requested_gear: int  # +1 (D), 0 (Stop), -1 (R)
    requested_speed_mps: float
    requested_steer_rad: float
    seq_id: int


@dataclass(frozen=True)
class QueuedCommand:
    ready_at_physics_step: int
    command: DecodedCommand


@dataclass(frozen=True)
class ActionTrace:
    """Six-level action log required by v1.8 Section 10.4."""

    physics_step: int
    elapsed_time_s: float
    raw_policy_action: tuple[float, float]
    env_action: tuple[float, float]
    fsm_command: tuple[float, float]
    safety_command: tuple[float, float]
    applied_command: tuple[float, float]
    actual_output: tuple[float, float]
    engaged_gear: int
    requested_gear: int
    fsm_state: GearFSMState
    emergency_brake: bool
    completed_hold: bool

    def to_dict(self) -> dict[str, Any]:
        out = asdict(self)
        out["fsm_state"] = self.fsm_state.name
        return out


@dataclass
class PolicyStepResult:
    substeps_executed: int
    elapsed_dt_s: float
    terminated_early: bool
    last_trace: ActionTrace
    traces: list[ActionTrace]


def decode_normalized_action(
    raw_action: tuple[float, float] | np.ndarray | list[float],
    vehicle_params: VehicleParams,
    fsm_params: GearFSMParams,
    seq_id: int = 0,
) -> DecodedCommand:
    """Decode continuous 2D action a = (a_v, a_delta) in [-1, 1]^2 (v1.8 Section 10.1)."""
    if len(raw_action) != 2:
        raise ValueError(f"Expected 2D action, got length {len(raw_action)}")
    raw_v = float(raw_action[0])
    raw_delta = float(raw_action[1])
    if not (math.isfinite(raw_v) and math.isfinite(raw_delta)):
        raise ValueError(f"Non-finite policy action: ({raw_v}, {raw_delta})")

    a_v = float(np.clip(raw_v, -1.0, 1.0))
    a_delta = float(np.clip(raw_delta, -1.0, 1.0))

    if abs(a_v) < fsm_params.command_deadzone:
        req_gear = 0
        req_speed = 0.0
    elif a_v > 0.0:
        req_gear = 1
        req_speed = a_v * vehicle_params.max_forward_speed_mps
    else:
        req_gear = -1
        req_speed = a_v * vehicle_params.max_reverse_speed_mps

    req_steer = a_delta * vehicle_params.max_steer_rad
    return DecodedCommand(
        raw_action=(raw_v, raw_delta),
        env_action=(a_v, a_delta),
        requested_gear=req_gear,
        requested_speed_mps=req_speed,
        requested_steer_rad=req_steer,
        seq_id=seq_id,
    )


def _advance_rate_limited(current: float, target: float, max_rate: float, dt_s: float) -> tuple[float, float]:
    """Advance scalar state toward target with rate limit, returning (next_val, exact_time_avg_val)."""
    if dt_s <= 0.0:
        return current, current
    diff = target - current
    if max_rate <= 0.0 or abs(diff) == 0.0:
        return current, current
    max_delta = max_rate * dt_s
    if abs(diff) >= max_delta:
        next_val = current + math.copysign(max_delta, diff)
        avg_val = 0.5 * (current + next_val)
        return next_val, avg_val
    t_reach = abs(diff) / max_rate
    next_val = target
    avg_val = (0.5 * (current + target) * t_reach + target * (dt_s - t_reach)) / dt_s
    return next_val, avg_val


class LowLevelController:
    """100Hz vehicle controller implementing v1.8 Section 6 Gear FSM & steering rules."""

    def __init__(self, vehicle_params: VehicleParams, fsm_params: GearFSMParams) -> None:
        self.vehicle_params = vehicle_params
        self.fsm_params = fsm_params

        self.fsm_state: GearFSMState = GearFSMState.STOPPED
        self.physics_steps: int = 0
        self.opposite_hold_steps: int = 0
        self.shift_remaining_steps: int = 0
        self.shift_target_gear: int = -1
        self.stopped_steps: int = 0

        self.emergency_brake: bool = False
        self.completed_hold: bool = False
        self.held_steer_cmd_rad: float = 0.0

        self._next_seq_id: int = 1
        self._ebrake_latched_seq_id: int = 0
        self._active_command: DecodedCommand = decode_normalized_action(
            (0.0, 0.0), self.vehicle_params, self.fsm_params, seq_id=0
        )
        self._latest_submitted_command: DecodedCommand = self._active_command
        self._command_queue: deque[QueuedCommand] = deque()
        self.action_history: deque[tuple[float, float]] = deque(
            [(0.0, 0.0)] * 5, maxlen=5
        )
        self.last_applied_command: tuple[float, float] = (0.0, 0.0)

    @property
    def elapsed_time_s(self) -> float:
        return self.physics_steps * self.fsm_params.physics_dt_s

    @property
    def shift_remaining_time_s(self) -> float:
        return self.shift_remaining_steps * self.fsm_params.physics_dt_s

    @property
    def opposite_hold_time_s(self) -> float:
        return self.opposite_hold_steps * self.fsm_params.physics_dt_s

    @property
    def stopped_time_s(self) -> float:
        return self.stopped_steps * self.fsm_params.physics_dt_s

    @property
    def requested_gear(self) -> int:
        return self._active_command.requested_gear

    def reset(self, state: VehicleState) -> None:
        if state.engaged_gear not in (-1, 1):
            raise ValueError(f"engaged_gear must be +1 or -1, got {state.engaged_gear}")
        if (state.engaged_gear == 1 and state.v < -1e-9) or (state.engaged_gear == -1 and state.v > 1e-9):
            raise ValueError(
                f"Initial velocity v={state.v} opposes engaged_gear={state.engaged_gear}"
            )
        self.physics_steps = 0
        self.opposite_hold_steps = 0
        self.shift_remaining_steps = 0
        self.shift_target_gear = state.engaged_gear
        self.stopped_steps = 0
        self.emergency_brake = False
        self.completed_hold = False
        self.held_steer_cmd_rad = state.delta

        self._next_seq_id = 1
        self._ebrake_latched_seq_id = 0
        self._active_command = decode_normalized_action(
            (0.0, 0.0), self.vehicle_params, self.fsm_params, seq_id=0
        )
        self._latest_submitted_command = self._active_command
        self._command_queue.clear()
        self.action_history = deque([(0.0, 0.0)] * 5, maxlen=5)
        self.last_applied_command = (0.0, state.delta)

        if abs(state.v) <= self.fsm_params.physical_stop_speed_mps:
            self.fsm_state = GearFSMState.STOPPED
        else:
            self.fsm_state = (
                GearFSMState.MOVING_FORWARD if state.engaged_gear == 1 else GearFSMState.MOVING_REVERSE
            )

    def set_emergency_brake(self, active: bool, state: VehicleState) -> None:
        """Activate or release emergency braking (v1.8 Section 6.1 Rules 8 & 9, Section 6.2)."""
        active = bool(active)
        if active:
            if not self.emergency_brake and not self.completed_hold:
                self.held_steer_cmd_rad = state.delta
            self.emergency_brake = True
            self.opposite_hold_steps = 0
            # Invalidate all unexecuted queued commands and latch current sequence ID
            # so past commands cannot auto-launch after emergency brake release (Rule 9).
            self._command_queue.clear()
            self._ebrake_latched_seq_id = max(
                self._ebrake_latched_seq_id,
                self._active_command.seq_id,
                self._latest_submitted_command.seq_id,
            )
        else:
            self.emergency_brake = False

    def enter_completed_hold(self, state: VehicleState) -> None:
        """Enter PARKING_COMPLETED_HOLD: invalidate motion commands & hold current steering (Section 12.2)."""
        if not self.completed_hold:
            self.held_steer_cmd_rad = state.delta
        self.completed_hold = True
        self.opposite_hold_steps = 0
        self._command_queue.clear()

    def submit_policy_action(
        self,
        raw_action: tuple[float, float] | np.ndarray | list[float],
        record_history: bool = True,
    ) -> DecodedCommand:
        """Decode and enqueue/activate a new 10Hz policy command."""
        seq_id = self._next_seq_id
        self._next_seq_id += 1
        cmd = decode_normalized_action(raw_action, self.vehicle_params, self.fsm_params, seq_id=seq_id)
        self._latest_submitted_command = cmd
        if record_history:
            self.action_history.append(cmd.env_action)

        if self.completed_hold or self.emergency_brake:
            # While e-brake or completed_hold is active, commands submitted during the hold
            # are also latched as pre-release commands and cannot queue motion.
            if self.emergency_brake:
                self._ebrake_latched_seq_id = max(self._ebrake_latched_seq_id, seq_id)
            self._active_command = cmd
            self._command_queue.clear()
            return cmd

        if self.fsm_params.command_delay_substeps <= 0:
            self._active_command = cmd
        else:
            ready_step = self.physics_steps + self.fsm_params.command_delay_substeps
            self._command_queue.append(QueuedCommand(ready_at_physics_step=ready_step, command=cmd))
            if self.fsm_params.max_queue_len_Lq > 0:
                while len(self._command_queue) > self.fsm_params.max_queue_len_Lq:
                    self._command_queue.popleft()
        return cmd

    def get_queue_observation_vector(self) -> np.ndarray:
        """Return flattened FIFO queue vector of shape (3 * L_q,) per v1.8 Section 9.3."""
        lq = self.fsm_params.max_queue_len_Lq
        if lq <= 0:
            return np.zeros(0, dtype=np.float32)
        out = np.zeros(3 * lq, dtype=np.float32)
        for idx, item in enumerate(list(self._command_queue)[:lq]):
            a_v, a_delta = item.command.env_action
            out[3 * idx] = a_v
            out[3 * idx + 1] = a_delta
            out[3 * idx + 2] = 1.0
        return out

    def get_fsm_one_hots(self, state: VehicleState) -> dict[str, np.ndarray]:
        """Return engaged gear (2), requested gear (3), and FSM state (5) one-hot vectors (Section 9.1)."""
        engaged_oh = np.array(
            [1.0 if state.engaged_gear == 1 else 0.0, 1.0 if state.engaged_gear == -1 else 0.0],
            dtype=np.float32,
        )
        rg = 0 if self.completed_hold else self._active_command.requested_gear
        requested_oh = np.array(
            [1.0 if rg == 1 else 0.0, 1.0 if rg == 0 else 0.0, 1.0 if rg == -1 else 0.0],
            dtype=np.float32,
        )
        fsm_oh = np.zeros(5, dtype=np.float32)
        fsm_oh[int(self.fsm_state)] = 1.0
        return {
            "engaged_gear": engaged_oh,
            "requested_gear": requested_oh,
            "fsm_state": fsm_oh,
        }

    def get_snapshot(self) -> dict[str, Any]:
        """Serialize full controller & timer state for recovery snapshots (v1.8 Section 17.1)."""
        return {
            "fsm_state": int(self.fsm_state),
            "physics_steps": int(self.physics_steps),
            "opposite_hold_steps": int(self.opposite_hold_steps),
            "shift_remaining_steps": int(self.shift_remaining_steps),
            "shift_target_gear": int(self.shift_target_gear),
            "stopped_steps": int(self.stopped_steps),
            "emergency_brake": bool(self.emergency_brake),
            "completed_hold": bool(self.completed_hold),
            "held_steer_cmd_rad": float(self.held_steer_cmd_rad),
            "next_seq_id": int(self._next_seq_id),
            "ebrake_latched_seq_id": int(self._ebrake_latched_seq_id),
            "active_command": asdict(self._active_command),
            "latest_submitted_command": asdict(self._latest_submitted_command),
            "command_queue": [
                {
                    "ready_at_physics_step": int(q.ready_at_physics_step),
                    "command": asdict(q.command),
                }
                for q in self._command_queue
            ],
            "action_history": [tuple(a) for a in self.action_history],
            "last_applied_command": tuple(self.last_applied_command),
        }

    def load_snapshot(self, snap: dict[str, Any], reset_elapsed_time: bool = False) -> None:
        """Restore controller state; per v1.8 Ch. 17, only episode elapsed time is optionally zeroed."""
        old_steps = int(snap["physics_steps"])
        step_offset = -old_steps if reset_elapsed_time else 0
        self.fsm_state = GearFSMState(int(snap["fsm_state"]))
        self.physics_steps = 0 if reset_elapsed_time else old_steps
        self.opposite_hold_steps = int(snap["opposite_hold_steps"])
        self.shift_remaining_steps = int(snap["shift_remaining_steps"])
        self.shift_target_gear = int(snap["shift_target_gear"])
        self.stopped_steps = int(snap["stopped_steps"])
        self.emergency_brake = bool(snap["emergency_brake"])
        self.completed_hold = bool(snap["completed_hold"])
        self.held_steer_cmd_rad = float(snap["held_steer_cmd_rad"])
        self._next_seq_id = int(snap["next_seq_id"])
        self._ebrake_latched_seq_id = int(snap["ebrake_latched_seq_id"])
        self._active_command = DecodedCommand(**snap["active_command"])
        self._latest_submitted_command = DecodedCommand(**snap["latest_submitted_command"])
        self._command_queue = deque(
            QueuedCommand(
                ready_at_physics_step=max(0, int(item["ready_at_physics_step"]) + step_offset),
                command=DecodedCommand(**item["command"]),
            )
            for item in snap["command_queue"]
        )
        self.action_history = deque([tuple(a) for a in snap["action_history"]], maxlen=5)
        self.last_applied_command = tuple(snap["last_applied_command"])

    def _is_motion_suppressed(self) -> bool:
        return (
            self.completed_hold
            or self.emergency_brake
            or (self._active_command.seq_id <= self._ebrake_latched_seq_id and self._ebrake_latched_seq_id > 0)
        )

    def _pop_due_commands(self) -> None:
        while self._command_queue and self._command_queue[0].ready_at_physics_step <= self.physics_steps:
            due = self._command_queue.popleft()
            self._active_command = due.command

    def _compute_next_velocity(self, v_before: float, target_v: float, engaged_gear: int, dt_s: float) -> tuple[float, float]:
        # Enforce physical direction lock: target_v can never oppose engaged_gear.
        if engaged_gear == 1:
            target_v = max(0.0, min(target_v, self.vehicle_params.max_forward_speed_mps))
        else:
            target_v = min(0.0, max(target_v, -self.vehicle_params.max_reverse_speed_mps))

        if abs(v_before) == 0.0:
            rate = self.vehicle_params.max_accel_mps2 if abs(target_v) > 0.0 else 0.0
        elif v_before > 0.0:
            rate = (
                self.vehicle_params.max_accel_mps2
                if target_v > v_before
                else self.vehicle_params.max_decel_mps2
            )
        else:
            rate = (
                self.vehicle_params.max_accel_mps2
                if target_v < v_before
                else self.vehicle_params.max_decel_mps2
            )
        return _advance_rate_limited(v_before, target_v, rate, dt_s)

    def step_substep(
        self,
        state: VehicleState,
        safety_ebrake: bool | None = None,
    ) -> ActionTrace:
        """Execute a single 100Hz (0.01s) low-level control and physics integration substep."""
        if safety_ebrake is not None:
            self.set_emergency_brake(safety_ebrake, state)

        self._pop_due_commands()

        dt_s = self.fsm_params.physics_dt_s
        v_before = state.v
        delta_before = state.delta
        stop_band = self.fsm_params.physical_stop_speed_mps
        in_stop_band_before = abs(v_before) <= stop_band + 1e-12

        stale_post_ebrake = (
            not self.emergency_brake
            and not self.completed_hold
            and self._ebrake_latched_seq_id > 0
            and self._active_command.seq_id <= self._ebrake_latched_seq_id
        )

        # 1) Gear FSM command before Safety Monitor override (for 6-level logging & transitions)
        raw_req_gear = 0 if (self.completed_hold or stale_post_ebrake) else self._active_command.requested_gear
        raw_req_speed = 0.0 if (self.completed_hold or stale_post_ebrake) else self._active_command.requested_speed_mps

        if self.fsm_state == GearFSMState.SHIFTING:
            fsm_target_v = 0.0
        elif raw_req_gear == 0:
            fsm_target_v = 0.0
        elif raw_req_gear == state.engaged_gear:
            fsm_target_v = raw_req_speed
        else:
            fsm_target_v = 0.0

        if self.completed_hold:
            fsm_steer_cmd = self.held_steer_cmd_rad
        else:
            fsm_steer_cmd = float(
                np.clip(
                    self._active_command.requested_steer_rad,
                    -self.vehicle_params.max_steer_rad,
                    self.vehicle_params.max_steer_rad,
                )
            )

        # 2) Safety Monitor override (Rule 8 & Section 6.2)
        if self.emergency_brake:
            safety_target_v = 0.0
            safety_steer_cmd = self.held_steer_cmd_rad
            eff_req_gear = 0
            eff_req_speed = 0.0
        else:
            safety_target_v = fsm_target_v
            safety_steer_cmd = fsm_steer_cmd
            eff_req_gear = raw_req_gear
            eff_req_speed = raw_req_speed

        applied_target_v = safety_target_v
        applied_steer_cmd = safety_steer_cmd

        # 3) Longitudinal velocity integration (strictly acceleration/deceleration bounded; Rule 4)
        v_after, avg_v = self._compute_next_velocity(v_before, applied_target_v, state.engaged_gear, dt_s)

        # 4) Independent steering channel integration (Section 6.2)
        is_stationary = abs(v_before) == 0.0 and abs(v_after) == 0.0
        if is_stationary:
            steer_rate = (
                self.vehicle_params.steer_rate_static_rad_s
                if self.vehicle_params.allow_static_steering
                else 0.0
            )
        else:
            steer_rate = self.vehicle_params.steer_rate_rad_s

        delta_after, avg_delta = _advance_rate_limited(delta_before, applied_steer_cmd, steer_rate, dt_s)
        delta_after = float(
            np.clip(delta_after, -self.vehicle_params.max_steer_rad, self.vehicle_params.max_steer_rad)
        )

        # 5) Kinematic bicycle pose integration
        integrate_kinematics(state, avg_v, avg_delta, dt_s, self.vehicle_params.wheelbase_m)
        state.v = v_after
        state.delta = delta_after

        # 6) Advance physical clock & timers
        self.physics_steps += 1
        if abs(state.v) <= stop_band + 1e-12:
            self.stopped_steps += 1
        else:
            self.stopped_steps = 0

        # 7) Update Gear FSM transitions (Rules 1-7)
        if self.fsm_state == GearFSMState.SHIFTING:
            # Rule 5: target gear & brake remain locked during SHIFTING
            self.opposite_hold_steps = 0
            if self.shift_remaining_steps > 0:
                self.shift_remaining_steps -= 1
            # Rule 6 & 7: upon shift timer completion AND confirmed physical stop (v == 0), engage gear
            # and re-evaluate current command without auto-launching on stop command.
            if self.shift_remaining_steps == 0 and abs(state.v) <= 1e-9:
                state.engaged_gear = self.shift_target_gear
                if eff_req_gear == 0:
                    self.fsm_state = GearFSMState.STOPPED
                elif eff_req_gear == state.engaged_gear:
                    self.fsm_state = (
                        GearFSMState.MOVING_FORWARD
                        if state.engaged_gear == 1
                        else GearFSMState.MOVING_REVERSE
                    )
                else:
                    self.fsm_state = GearFSMState.BRAKING_TO_SHIFT
                    self.opposite_hold_steps = 0
        else:
            if eff_req_gear == 0:
                # Rule 3: stop command cancels shift preparation
                self.opposite_hold_steps = 0
                if abs(state.v) <= stop_band + 1e-12:
                    self.fsm_state = GearFSMState.STOPPED
                else:
                    self.fsm_state = (
                        GearFSMState.MOVING_FORWARD
                        if state.engaged_gear == 1
                        else GearFSMState.MOVING_REVERSE
                    )
            elif eff_req_gear == state.engaged_gear:
                # Rule 3: returning to original direction cancels shift preparation
                self.opposite_hold_steps = 0
                self.fsm_state = (
                    GearFSMState.MOVING_FORWARD
                    if state.engaged_gear == 1
                    else GearFSMState.MOVING_REVERSE
                )
            else:
                # Rule 1 & 2: opposite direction requested -> brake first, then accumulate hold in stop band
                self.fsm_state = GearFSMState.BRAKING_TO_SHIFT
                if in_stop_band_before and abs(state.v) <= stop_band + 1e-12:
                    self.opposite_hold_steps += 1
                    if self.opposite_hold_steps >= self.fsm_params.reverse_intent_hold_steps:
                        self.fsm_state = GearFSMState.SHIFTING
                        self.shift_target_gear = eff_req_gear
                        self.shift_remaining_steps = self.fsm_params.shift_duration_steps
                        self.opposite_hold_steps = 0
                else:
                    self.opposite_hold_steps = 0

        self.last_applied_command = (applied_target_v, applied_steer_cmd)

        return ActionTrace(
            physics_step=self.physics_steps,
            elapsed_time_s=self.elapsed_time_s,
            raw_policy_action=self._latest_submitted_command.raw_action,
            env_action=self._latest_submitted_command.env_action,
            fsm_command=(fsm_target_v, fsm_steer_cmd),
            safety_command=(safety_target_v, safety_steer_cmd),
            applied_command=(applied_target_v, applied_steer_cmd),
            actual_output=(state.v, state.delta),
            engaged_gear=state.engaged_gear,
            requested_gear=eff_req_gear,
            fsm_state=self.fsm_state,
            emergency_brake=self.emergency_brake,
            completed_hold=self.completed_hold,
        )

    def step_policy(
        self,
        state: VehicleState,
        raw_action: tuple[float, float] | np.ndarray | list[float],
        substeps: int | None = None,
        safety_ebrake_fn: Callable[[VehicleState, int], bool] | None = None,
        early_stop_fn: Callable[[VehicleState, ActionTrace, int], bool] | None = None,
    ) -> PolicyStepResult:
        """Execute one 10Hz policy step (up to 10 x 100Hz substeps; stops immediately on termination)."""
        n_sub = self.fsm_params.substeps_per_policy_step if substeps is None else int(substeps)
        if n_sub <= 0:
            raise ValueError(f"substeps must be positive, got {n_sub}")

        self.submit_policy_action(raw_action, record_history=True)
        traces: list[ActionTrace] = []
        terminated_early = False

        for sub_idx in range(n_sub):
            ebrake = safety_ebrake_fn(state, sub_idx) if safety_ebrake_fn is not None else None
            trace = self.step_substep(state, safety_ebrake=ebrake)
            traces.append(trace)
            if early_stop_fn is not None and early_stop_fn(state, trace, sub_idx):
                terminated_early = sub_idx < (n_sub - 1)
                break

        return PolicyStepResult(
            substeps_executed=len(traces),
            elapsed_dt_s=len(traces) * self.fsm_params.physics_dt_s,
            terminated_early=terminated_early,
            last_trace=traces[-1],
            traces=traces,
        )
