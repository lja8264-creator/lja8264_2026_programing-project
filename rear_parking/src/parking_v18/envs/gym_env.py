"""Gymnasium-compatible v1.8 Autonomous Reverse Parking Environment (SB3 PPO & SAC ready)."""
from __future__ import annotations

import copy
from typing import Any, Callable, Iterable

import gymnasium as gym
import numpy as np
import shapely

from parking_v18.config import load_v18_config
from parking_v18.envs.core_sim import CoreParkingSimulator, OperationalEstimate
from parking_v18.geometry.collision import CollisionVerdict, TargetBayCollisionScene, ViolationType
from parking_v18.geometry.lot_map import ObstacleSpec, ParkingBay, ParkingLotLayout
from parking_v18.perception.observation import ObservationBuilder
from parking_v18.safety.monitor import PredictiveSafetyMonitor, SafetyMonitorConfig
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, wrap_angle
from parking_v18.visualization.renderer_2d import Parking2DRenderer


class ParkingV18Env(gym.Env[np.ndarray, np.ndarray]):
    """v1.8 Gymnasium environment enforcing 218+3L_q observation, strict Polygon collision, and PARKING_COMPLETED_HOLD."""

    metadata = {"render_modes": ["rgb_array", "human"], "render_fps": 10}

    def __init__(
        self,
        cfg: dict[str, Any] | str | None = None,
        layout: ParkingLotLayout | None = None,
        render_mode: str | None = None,
        safety_config: SafetyMonitorConfig | None = None,
        estimator_fn: Callable[[VehicleState, ParkingBay, VehicleParams], OperationalEstimate] | None = None,
        episode_sampler_fn: Callable[[np.random.Generator, ParkingLotLayout, VehicleParams], dict[str, Any]] | None = None,
    ) -> None:
        super().__init__()
        self.cfg = load_v18_config(cfg)
        self.render_mode = render_mode
        self.sim = CoreParkingSimulator(
            cfg=self.cfg,
            layout=layout,
            estimator_fn=estimator_fn,
        )
        self.obs_builder = ObservationBuilder(
            cfg=self.cfg,
            vehicle_params=self.sim.vehicle_params,
            fsm_params=self.sim.fsm_params,
        )
        self.safety_monitor = PredictiveSafetyMonitor(
            vehicle_params=self.sim.vehicle_params,
            config=safety_config,
        )
        self.episode_sampler_fn = episode_sampler_fn
        self._renderer: Parking2DRenderer | None = None

        self.observation_space = gym.spaces.Box(
            low=self.obs_builder.low.copy(),
            high=self.obs_builder.high.copy(),
            shape=(self.obs_builder.obs_dim,),
            dtype=np.float32,
        )
        self.action_space = gym.spaces.Box(
            low=np.array([-1.0, -1.0], dtype=np.float32),
            high=np.array([1.0, 1.0], dtype=np.float32),
            shape=(2,),
            dtype=np.float32,
        )

        self._trajectory_xy: list[tuple[float, float]] = []
        self._last_verdict: CollisionVerdict | None = None
        self._last_outcome: str = "running"

    def _default_sample_episode(self, rng: np.random.Generator) -> dict[str, Any]:
        rear_bays = self.sim.layout.selectable_rear_bays()
        bay = rear_bays[int(rng.integers(len(rear_bays)))]
        gx, gy, gth = bay.goal_rear_axle_pose(self.sim.vehicle_params)
        c, s = math.cos(gth) if False else (float(np.cos(gth)), float(np.sin(gth)))
        # Default Stage 1 gentle aisle start in front of target bay
        for _ in range(100):
            lx = float(rng.uniform(4.6, 5.4))
            ly = float(rng.uniform(-0.45, 0.45))
            lth = float(rng.uniform(-0.22, 0.22))
            st = VehicleState(
                x=gx + lx * c - ly * s,
                y=gy + lx * s + ly * c,
                theta=wrap_angle(gth + lth),
                v=0.0,
                delta=0.0,
                engaged_gear=-1,
            )
            scene = TargetBayCollisionScene(
                self.sim.layout,
                bay.id,
                self.sim.vehicle_params,
                epsilon_m=self.sim.epsilon_m,
            )
            if not scene.check_state(st).violated:
                return {"target_bay_id": bay.id, "initial_state": st, "extra_obstacles": (), "scene": scene}
        return {"target_bay_id": bay.id, "initial_state": bay.goal_vehicle_state(self.sim.vehicle_params), "extra_obstacles": ()}

    def _build_current_obs(self) -> np.ndarray:
        assert self.sim.scene is not None
        est = self.sim.get_operational_estimate()
        map_allowed = self.sim.scene.map_allowed_region

        def _contains_pt(px: float, py: float) -> bool:
            return bool(shapely.covers(map_allowed, shapely.Point(px, py)))

        obs = self.obs_builder.build(
            estimate=est,
            controller=self.sim.controller,
            forbidden_boundary_segments=self.sim.scene.forbidden_boundary_segments,
            map_allowed_contains_point_fn=_contains_pt,
            est_success_hold_time_s=self.sim.est_success_hold_time_s,
            prev_safety_intervened=self.sim.last_step_safety_intervened,
            continuous_safety_time_s=self.sim.continuous_safety_time_s,
        )
        return self.obs_builder.populate_gear_one_hots_and_validate(
            obs,
            engaged_gear=self.sim.state.engaged_gear,
            controller=self.sim.controller,
        )

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)

        if options is not None and "recovery_snapshot" in options:
            self.load_recovery_snapshot(
                options["recovery_snapshot"],
                reset_elapsed_time=bool(options.get("reset_elapsed_time", True)),
            )
            obs = self._build_current_obs()
            return obs, self._make_info(entered_hold=False, reward_breakdown=None)

        if options is not None and "target_bay_id" in options and "initial_state" in options:
            init_st = options["initial_state"]
            if isinstance(init_st, dict):
                init_st = VehicleState(**init_st)
            extra_obs: Iterable[ObstacleSpec] = options.get("extra_obstacles", ())
            pre_scene: TargetBayCollisionScene | None = options.get("scene")
            self.sim.reset(
                target_bay_id=str(options["target_bay_id"]),
                initial_state=init_st,
                extra_obstacles=extra_obs,
                scene=pre_scene,
            )
        elif self.episode_sampler_fn is not None:
            spec = self.episode_sampler_fn(self.np_random, self.sim.layout, self.sim.vehicle_params)
            if "recovery_snapshot" in spec:
                self.load_recovery_snapshot(
                    spec["recovery_snapshot"],
                    reset_elapsed_time=bool(spec.get("reset_elapsed_time", True)),
                )
                obs = self._build_current_obs()
                return obs, self._make_info(entered_hold=False, reward_breakdown=None)
            self.sim.reset(
                target_bay_id=spec["target_bay_id"],
                initial_state=spec["initial_state"],
                extra_obstacles=spec.get("extra_obstacles", ()),
                scene=spec.get("scene"),
            )
        else:
            spec = self._default_sample_episode(self.np_random)
            self.sim.reset(
                target_bay_id=spec["target_bay_id"],
                initial_state=spec["initial_state"],
                extra_obstacles=spec.get("extra_obstacles", ()),
                scene=spec.get("scene"),
            )

        self._trajectory_xy = [(self.sim.state.x, self.sim.state.y)]
        self._last_verdict = CollisionVerdict(violated=False, violation_type=ViolationType.NONE)
        self._last_outcome = "running"

        obs = self._build_current_obs()
        return obs, self._make_info(entered_hold=False, reward_breakdown=None)

    def step(
        self,
        action: np.ndarray | tuple[float, float] | list[float],
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        assert self.sim.scene is not None
        safety_fn = None
        if self.safety_monitor.cfg.enabled:
            scene_ref = self.sim.scene

            def _safety_ebrake(_st: VehicleState, _sub_idx: int) -> bool:
                est = self.sim.get_operational_estimate()
                cmd = self.sim.controller._active_command
                return self.safety_monitor.should_emergency_brake(
                    estimate=est,
                    requested_speed_mps=cmd.requested_speed_mps,
                    requested_steer_rad=cmd.requested_steer_rad,
                    engaged_gear=self.sim.state.engaged_gear,
                    map_allowed_region=scene_ref.map_allowed_region,
                )

            safety_fn = _safety_ebrake

        res = self.sim.step(action, safety_ebrake_fn=safety_fn)
        self._trajectory_xy.append((self.sim.state.x, self.sim.state.y))
        self._last_verdict = res.collision_verdict
        self._last_outcome = res.outcome

        obs = self._build_current_obs()
        info = self._make_info(
            entered_hold=res.entered_completed_hold,
            reward_breakdown=res.reward_breakdown,
            dt_executed_s=res.dt_executed_s,
            dt_hold_s=res.dt_hold_s,
            dt_total_s=res.dt_total_s,
            last_trace=res.traces[-1] if res.traces else None,
        )
        return obs, float(res.reward), bool(res.terminated), bool(res.truncated), info

    def _make_info(
        self,
        entered_hold: bool,
        reward_breakdown: Any,
        dt_executed_s: float = 0.0,
        dt_hold_s: float = 0.0,
        dt_total_s: float = 0.0,
        last_trace: Any = None,
    ) -> dict[str, Any]:
        gt_det = self.sim.evaluate_gt_success_instant(self.sim.state)
        info: dict[str, Any] = {
            "target_bay_id": self.sim.target_bay_id,
            "outcome": self._last_outcome,
            "is_success": self._last_outcome == "success",
            "entered_completed_hold": entered_hold,
            "policy_steps": self.sim.policy_steps,
            "physics_steps": self.sim.controller.physics_steps,
            "elapsed_time_s": self.sim.controller.elapsed_time_s,
            "dt_executed_s": dt_executed_s,
            "dt_hold_s": dt_hold_s,
            "dt_total_s": dt_total_s,
            "engaged_gear": self.sim.state.engaged_gear,
            "fsm_state": self.sim.controller.fsm_state.name,
            "position_error_m": gt_det.position_error_m,
            "heading_error_deg": gt_det.heading_error_deg,
            "boundary_clearance_m": gt_det.boundary_clearance_m,
            "phi": self.sim.current_phi(self.sim.state),
            "safety_intervened": self.sim.last_step_safety_intervened,
            "continuous_safety_time_s": self.sim.continuous_safety_time_s,
        }
        if reward_breakdown is not None:
            info["reward_terminal"] = reward_breakdown.terminal
            info["reward_time"] = reward_breakdown.time
            info["reward_shaping"] = reward_breakdown.shaping
            info["phi_before"] = reward_breakdown.phi_before
            info["phi_after"] = reward_breakdown.phi_after
        if self._last_verdict is not None:
            info["violation_type"] = self._last_verdict.violation_type.value
            info["violation_entity_id"] = self._last_verdict.entity_id
        if last_trace is not None:
            info["action_trace"] = last_trace.to_dict()
        return info

    def get_recovery_snapshot(self) -> dict[str, Any]:
        """Save full recovery snapshot per v1.8 Section 17.1."""
        assert self.sim.scene is not None
        return {
            "target_bay_id": self.sim.target_bay_id,
            "vehicle_state": self.sim.state.to_dict(),
            "extra_obstacles": [
                {"id": ob.id, "kind": ob.kind, "vertices": ob.vertices.tolist()}
                for ob in self.sim.scene.obstacle_specs
                if ob not in self.sim.layout.obstacles
            ],
            "controller_snapshot": self.sim.controller.get_snapshot(),
            "est_success_hold_steps": int(self.sim.est_success_hold_steps),
            "gt_success_hold_steps": int(self.sim.gt_success_hold_steps),
            "last_step_safety_intervened": bool(self.sim.last_step_safety_intervened),
            "continuous_safety_steps": int(self.sim.continuous_safety_steps),
        }

    def load_recovery_snapshot(
        self,
        snapshot: dict[str, Any],
        reset_elapsed_time: bool = True,
    ) -> None:
        """Restore full snapshot; per v1.8 Ch. 17, only episode elapsed time is zeroed when reset_elapsed_time=True."""
        extra_obs = tuple(
            ObstacleSpec(id=item["id"], kind=item["kind"], vertices=np.asarray(item["vertices"], dtype=np.float64))
            for item in snapshot.get("extra_obstacles", [])
        )
        st = VehicleState(**snapshot["vehicle_state"])
        self.sim.reset(
            target_bay_id=str(snapshot["target_bay_id"]),
            initial_state=st,
            extra_obstacles=extra_obs,
        )
        self.sim.controller.load_snapshot(
            copy.deepcopy(snapshot["controller_snapshot"]),
            reset_elapsed_time=reset_elapsed_time,
        )
        self.sim.est_success_hold_steps = int(snapshot["est_success_hold_steps"])
        self.sim.gt_success_hold_steps = int(snapshot["gt_success_hold_steps"])
        self.sim.last_step_safety_intervened = bool(snapshot["last_step_safety_intervened"])
        self.sim.continuous_safety_steps = int(snapshot["continuous_safety_steps"])
        self.sim.policy_steps = 0 if reset_elapsed_time else self.sim.controller.physics_steps // self.sim.substeps_per_policy_step
        self._trajectory_xy = [(self.sim.state.x, self.sim.state.y)]
        self._last_verdict = CollisionVerdict(violated=False, violation_type=ViolationType.NONE)
        self._last_outcome = "running"

    def render(
        self,
        top_banner: tuple[str, tuple[int, int, int]] | None = None,
        extra_hud_lines: list[tuple[str, tuple[int, int, int], bool]] | None = None,
    ) -> np.ndarray | None:
        if self.render_mode is None or self.sim.scene is None:
            return None
        if self._renderer is None:
            self._renderer = Parking2DRenderer(render_mode=self.render_mode)
        return self._renderer.render(
            scene=self.sim.scene,
            state=self.sim.state,
            vehicle_params=self.sim.vehicle_params,
            controller=self.sim.controller,
            ray_debug=self.obs_builder.last_ray_debug,
            trajectory_xy=self._trajectory_xy,
            est_success_hold_time_s=self.sim.est_success_hold_time_s,
            safety_intervened=self.sim.last_step_safety_intervened,
            continuous_safety_time_s=self.sim.continuous_safety_time_s,
            last_verdict=self._last_verdict,
            outcome=self._last_outcome,
            top_banner=top_banner,
            extra_hud_lines=extra_hud_lines,
        )

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
