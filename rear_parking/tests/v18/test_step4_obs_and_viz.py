"""Step 4 verification suite: 218+3L_q Observation Space, Validity Masks, Forbidden Sensors, GT Isolation, Mirror Symmetry, and 2D Visualization."""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path

from gymnasium.utils.env_checker import check_env
import numpy as np
import pytest

from parking_v18.config import DEFAULT_CONFIG_PATH, load_v18_config
from parking_v18.envs import (
    OperationalEstimate,
    ParkingV18Env,
    build_step3_manual_scenarios,
)
from parking_v18.geometry import ObstacleSpec, ParkingLotLayout, make_three_bay_test_lot
from parking_v18.perception import (
    build_obs_schema,
    export_obs_schema_json,
    mirror_action_vector,
    mirror_observation_vector,
)
from parking_v18.safety import SafetyMonitorConfig
from parking_v18.vehicle import VehicleParams, VehicleState, wrap_angle


def test_step4_schema_dimensions_export_and_gymnasium_check_env() -> None:
    """Step 4 Criterion 1: Verify 207 / 216 / 218+3L_q schema dimensions, order, no remaining_time, and gym check_env."""
    schema_path = export_obs_schema_json(max_queue_len_Lq=0)
    assert schema_path.exists()
    payload = json.loads(schema_path.read_text(encoding="utf-8"))
    assert payload["total_dim"] == 218

    field_names = [f["name"] for f in payload["fields"]]
    assert not any("remaining" in name and "shift" not in name for name in field_names)
    assert sum(f["dim"] for f in payload["fields"] if f["section"] == "base_207") == 207
    assert sum(f["dim"] for f in payload["fields"] if f["section"] == "extended_9") == 9
    assert sum(f["dim"] for f in payload["fields"] if f["section"] == "delay_ext") == 2

    for lq in (0, 2, 4):
        cfg = load_v18_config()
        cfg["observation"]["max_queue_len_Lq"] = lq
        env = ParkingV18Env(cfg=cfg)
        assert env.observation_space.shape == (218 + 3 * lq,)
        obs, _ = env.reset(seed=42)
        assert obs.shape == (218 + 3 * lq,)
        assert env.observation_space.contains(obs)
        env.close()

    # Official Gymnasium API compliance check
    env_chk = ParkingV18Env()
    check_env(env_chk, skip_render_check=True)
    env_chk.close()


def test_step4_all_manual_trajectories_zero_nan_zero_oob_and_section9_4_values() -> None:
    """Step 4 Criteria 2 & 3 & Section 9.4: Replay all 6 manual scenarios through ParkingV18Env with 0 NaN/Inf/range errors."""
    cfg = load_v18_config()
    lot = ParkingLotLayout.load(cfg)
    scenarios = build_step3_manual_scenarios(cfg, lot)
    env = ParkingV18Env(cfg=cfg, layout=lot)

    total_obs_checked = 0
    for sc in scenarios:
        obs, info = env.reset(
            options={
                "target_bay_id": sc.target_bay_id,
                "initial_state": sc.initial_state,
                "extra_obstacles": sc.extra_obstacles,
            }
        )
        assert np.all(np.isfinite(obs))
        assert env.observation_space.contains(obs)
        # Section 9.4 initial 2D check: uncertainty=0, uncertainty_valid=1, ages=0
        assert obs[208:211] == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
        assert obs[211] == pytest.approx(1.0, abs=1e-9)
        assert obs[216:218] == pytest.approx([0.0, 0.0], abs=1e-9)
        total_obs_checked += 1

        saw_nonzero_applied_cmd = False
        terminated = False
        for act in sc.actions:
            obs, rew, terminated, truncated, info = env.step(np.asarray(act, dtype=np.float32))
            assert math.isfinite(rew)
            assert np.all(np.isfinite(obs))
            assert env.observation_space.contains(obs)
            if abs(float(obs[212])) > 0.05:
                saw_nonzero_applied_cmd = True
            total_obs_checked += 1
            if terminated or truncated:
                break

        assert saw_nonzero_applied_cmd is True  # Section 9.4: applied command is real FSM output, NOT zero-filled!
        assert terminated is True
        assert info["is_success"] is True
        assert info["reward_terminal"] == pytest.approx(100.0, abs=1e-9)

    assert total_obs_checked > 1000
    env.close()


def test_step4_section9_6_four_validity_states_and_section8_2_zero_gt_leakage() -> None:
    """Section 9.6 4-state obstacle distance/validity table & Section 8.2 architectural GT isolation."""
    cfg = load_v18_config()
    vp = VehicleParams.from_config(cfg)
    lot = make_three_bay_test_lot(bay_width_m=3.0, bay_depth_m=6.0, aisle_width_m=10.0, aisle_half_length_m=15.0)

    # Place a perceived obstacle directly in front (+X, ray 0) of ego center at distance 3.0m from body center!
    # At (x=0, y=5.0, theta=0), body center is at (1.345, 5.0). Obstacle front face at x = 1.345 + 3.0 = 4.345m!
    perceived_obs = np.array([[4.345, 4.0], [5.345, 4.0], [5.345, 6.0], [4.345, 6.0]], dtype=np.float64)

    # Also add a HIDDEN GT-only obstacle (not in perceived_obstacle_polygons) and perturb GT pose
    # to prove zero GT leakage into observation!
    hidden_gt_obs = ObstacleSpec(
        id="hidden_gt_box",
        kind="obstacle",
        vertices=np.array([[1.345, 6.5], [2.345, 6.5], [2.345, 7.5], [1.345, 7.5]], dtype=np.float64),
    )

    vis_ranges = np.full(48, 6.0, dtype=np.float64)
    vis_ranges[12] = 2.40  # +90 deg left: partially observed empty space up to 2.40m / 6.0m = 0.40 -> (0.40, 0)
    vis_ranges[24] = 0.00  # 180 deg rear: completely unobserved -> (0.00, 0)
    # Ray 0 (0 deg front): obstacle at 3.0m <= 6.0m -> (0.50, 1)
    # Ray 36 (-90 deg right): empty up to max 6.0m -> (1.00, 1)

    gx, gy, gth = lot.get_bay("bay_center").goal_rear_axle_pose(vp)

    def _fixed_operational_est(_gt_state: VehicleState, bay, _vp) -> OperationalEstimate:
        return OperationalEstimate(
            x=0.0,
            y=5.0,
            theta=0.0,
            v=0.0,
            delta=0.0,
            goal_x=gx,
            goal_y=gy,
            goal_theta=gth,
            target_bay_vertices=bay.vertices,
            current_time_s=1.50,
            last_target_obs_timestamp_s=1.00,     # 0.50s / 5.0s = 0.10
            obstacle_loc_timestamp_s=1.30,        # 0.20s / 1.0s = 0.20
            control_feedback_timestamp_s=1.45,    # 0.05s / 1.0s = 0.05
            perceived_obstacle_polygons=(perceived_obs,),
            center_ray_visible_range_m=vis_ranges,
        )

    env1 = ParkingV18Env(cfg=cfg, layout=lot, estimator_fn=_fixed_operational_est)
    obs1, _ = env1.reset(
        options={
            "target_bay_id": "bay_center",
            "initial_state": VehicleState(x=0.0, y=5.0, theta=0.0, engaged_gear=-1),
            "extra_obstacles": (),
        }
    )

    # Check all 4 rows of Section 9.6 table on center rays ([39:87] dist, [87:135] valid):
    # Row 1 (Ray 36, empty to max 6m): (1.0, 1.0)
    assert (obs1[39 + 36], obs1[87 + 36]) == pytest.approx((1.0, 1.0), abs=1e-6)
    # Row 2 (Ray 0, confirmed obstacle at 3.0m / 6.0m = 0.50): (0.50, 1.0)
    assert (obs1[39 + 0], obs1[87 + 0]) == pytest.approx((0.50, 1.0), abs=1e-5)
    # Row 3 (Ray 12, partially observed empty space up to 2.4m / 6.0m = 0.40): (0.40, 0.0)
    assert (obs1[39 + 12], obs1[87 + 12]) == pytest.approx((0.40, 0.0), abs=1e-6)
    # Row 4 (Ray 24, completely unobserved): (0.0, 0.0)
    assert (obs1[39 + 24], obs1[87 + 24]) == pytest.approx((0.0, 0.0), abs=1e-6)

    # Check timestamp ages [207], [216], [217]
    assert obs1[207] == pytest.approx(0.10, abs=1e-6)
    assert obs1[216] == pytest.approx(0.20, abs=1e-6)
    assert obs1[217] == pytest.approx(0.05, abs=1e-6)

    # Section 8.2 GT isolation: perturb GT pose and inject hidden GT-only obstacle while OperationalEstimate stays identical
    env2 = ParkingV18Env(cfg=cfg, layout=lot, estimator_fn=_fixed_operational_est)
    obs2, _ = env2.reset(
        options={
            "target_bay_id": "bay_center",
            "initial_state": VehicleState(x=0.25, y=4.75, theta=0.12, engaged_gear=-1),
            "extra_obstacles": (hidden_gt_obs,),
        }
    )
    assert float(np.max(np.abs(obs1 - obs2))) == 0.0
    env1.close()
    env2.close()


def test_step4_section9_7_map_forbidden_sensors_exclude_target_entrance_and_detect_wallless_boundaries() -> None:
    """Section 9.7: Forbidden rays detect wall-less drivable edges & neighbor bays, never target bay entrance."""
    cfg = load_v18_config()
    vp = VehicleParams.from_config(cfg)
    # 3-bay lot: bay_center is x in [-1.25, +1.25], y in [-5.0, 0.0], entrance at y = 0.0; aisle top wall-less edge at y = +4.0!
    lot = make_three_bay_test_lot(bay_width_m=2.50, bay_depth_m=5.00, aisle_width_m=4.00, aisle_half_length_m=12.0)
    env = ParkingV18Env(cfg=cfg, layout=lot)

    # Place vehicle on bay_center axis at y = +0.50m facing +Y (theta = +pi/2):
    # - Front bumper is at y = 0.50 + 3.58 = 4.08 -> wait: keep inside aisle at y = +0.20m -> front bumper at 3.78m (0.22m from top wall-less drivable boundary y=4.00m!)
    # - Rear bumper is at y = 0.20 - 0.89 = -0.69m (already backing across target bay entrance y=0.0 into bay_center, 4.31m from back of bay y=-5.00m!)
    obs, _ = env.reset(
        options={
            "target_bay_id": "bay_center",
            "initial_state": VehicleState(x=0.0, y=0.20, theta=0.5 * math.pi, engaged_gear=-1),
        }
    )

    # Contour sensor 0 (Front-Center at y=3.78m shooting +Y) must see wall-less drivable boundary at 4.00 - 3.78 = 0.22m!
    contour_forb = obs[199:207]
    assert contour_forb[0] == pytest.approx(0.22 / 1.5, abs=1e-4)

    # Center ray 24 (180 deg straight rear from body center y = 0.20 + 1.345 = 1.545m shooting -Y into bay_center):
    # Must NOT hit the target bay entrance at y = 0.0 (1.545m away)! Instead it sees all the way to the back of bay_center at y = -5.00m (min(6.0, 6.545) -> 6.0m -> 1.0)!
    center_forb = obs[135:183]
    assert center_forb[24] == pytest.approx(1.0, abs=1e-5)

    # Left vs Right obstacle/boundary asymmetry distinction check:
    # Park a neighbor car ONLY on the right (bay_right), leaving bay_left empty: obstacle rays see right car, left free!
    obs_right_car = lot.get_bay("bay_right").spawn_parked_vehicle(vp)
    obs_asym, _ = env.reset(
        options={
            "target_bay_id": "bay_center",
            "initial_state": VehicleState(x=0.0, y=-2.50, theta=0.5 * math.pi, engaged_gear=-1),
            "extra_obstacles": (obs_right_car,),
        }
    )
    contour_obs = obs_asym[183:191]
    # Mid-Left (index 2) sees no obstacle (1.0), Mid-Right (index 6) sees parked car in bay_right (0.68m / 1.50m = 0.453 < 0.55)!
    assert contour_obs[2] == pytest.approx(1.0, abs=1e-5)
    assert contour_obs[6] < 0.55
    env.close()


def test_step4_exact_left_right_mirror_symmetry_across_full_multipoint_episode() -> None:
    """Section 5.3 & Step 4 & Step 5.5(F): Mirrored environment + mirrored actions yield exact mirrored observations."""
    cfg = load_v18_config()
    cfg["observation"]["max_queue_len_Lq"] = 2
    cfg["control"]["command_delay_substeps"] = 2
    lot = ParkingLotLayout.load(cfg)
    mirrored_lot = lot.mirror_y()

    # Use the 4-leg D->R->D->R multi-point scenario on bay_20 (with zero-delay scenario actions replayed on both)
    cfg_nodelay = load_v18_config()
    sc = [s for s in build_step3_manual_scenarios(cfg_nodelay, lot) if s.parking_type == "multi_point"][0]

    init_orig = sc.initial_state
    init_mirr = VehicleState(
        x=init_orig.x,
        y=-init_orig.y,
        theta=wrap_angle(-init_orig.theta),
        v=init_orig.v,
        delta=-init_orig.delta,
        engaged_gear=init_orig.engaged_gear,
    )
    obs_extra_mirr = tuple(ob.mirror_y() for ob in sc.extra_obstacles)

    # Test both zero-delay (exact trajectory completion +100) AND L_q=2 queued delay observation mapping!
    for test_cfg, lq in [(cfg_nodelay, 0), (cfg, 2)]:
        env_o = ParkingV18Env(cfg=test_cfg, layout=lot)
        env_m = ParkingV18Env(cfg=test_cfg, layout=mirrored_lot)

        o_obs, _ = env_o.reset(
            options={
                "target_bay_id": sc.target_bay_id,
                "initial_state": init_orig,
                "extra_obstacles": sc.extra_obstacles,
            }
        )
        m_obs, _ = env_m.reset(
            options={
                "target_bay_id": sc.target_bay_id,
                "initial_state": init_mirr,
                "extra_obstacles": obs_extra_mirr,
            }
        )
        assert mirror_observation_vector(o_obs, max_queue_len_Lq=lq) == pytest.approx(m_obs, abs=1e-5)

        max_steps = len(sc.actions) if lq == 0 else 40
        for act in sc.actions[:max_steps]:
            m_act = mirror_action_vector(act)
            o_obs, o_rew, o_term, o_trunc, o_info = env_o.step(act)
            m_obs, m_rew, m_term, m_trunc, m_info = env_m.step(m_act)

            assert o_term == m_term
            assert o_trunc == m_trunc
            assert o_rew == pytest.approx(m_rew, abs=1e-6)
            assert mirror_observation_vector(o_obs, max_queue_len_Lq=lq) == pytest.approx(m_obs, abs=1e-5)
            if o_term or o_trunc:
                if lq == 0:
                    assert o_info["is_success"] is True and m_info["is_success"] is True
                break

        env_o.close()
        env_m.close()


def test_step4_recovery_snapshot_safety_monitor_and_2d_renderer() -> None:
    """Section 4.4 Safety Monitor, Section 17.1 Recovery Snapshot timers, and Section 26.2 2D Renderer."""
    cfg = load_v18_config()
    lot = ParkingLotLayout.load(cfg)
    vp = VehicleParams.from_config(cfg)

    # 1) Safety Monitor blocks collision against aisle wall/obstacle and logs intervention in obs[214:216]
    g15 = lot.get_bay("bay_15").goal_rear_axle_pose(vp)
    c15, s15 = math.cos(g15[2]), math.sin(g15[2])
    # Place obstacle 0.80m behind rear bumper
    pillar_loc = np.array([[3.40, -0.80], [3.80, -0.80], [3.80, 0.80], [3.40, 0.80]], dtype=np.float64)
    pillar_w = np.column_stack(
        [g15[0] + pillar_loc[:, 0] * c15 - pillar_loc[:, 1] * s15, g15[1] + pillar_loc[:, 0] * s15 + pillar_loc[:, 1] * c15]
    )
    pillar = ObstacleSpec(id="rear_wall_block", kind="wall", vertices=pillar_w)
    start_st = VehicleState(
        x=g15[0] + 5.10 * c15,
        y=g15[1] + 5.10 * s15,
        theta=g15[2],
        v=0.0,
        delta=0.0,
        engaged_gear=-1,
    )

    env_safe = ParkingV18Env(
        cfg=cfg,
        layout=lot,
        render_mode="rgb_array",
        safety_config=SafetyMonitorConfig(enabled=True, safety_margin_m=0.06),
    )
    env_safe.reset(options={"target_bay_id": "bay_15", "initial_state": start_st, "extra_obstacles": (pillar,)})

    intervened = False
    for _ in range(25):
        obs, _, term, _, info = env_safe.step((-0.8, 0.15))
        assert term is False  # Safety Monitor prevented collision!
        if info["safety_intervened"]:
            intervened = True
            assert obs[214] == 1.0
            assert obs[215] > 0.0
    assert intervened is True

    # 2) Section 17.1 Recovery Snapshot: restores all timers & 5-step history while zeroing ONLY elapsed_time_s
    snap = env_safe.get_recovery_snapshot()
    pre_stopped = env_safe.sim.controller.stopped_steps
    pre_safety = env_safe.sim.continuous_safety_steps
    pre_hist = list(env_safe.sim.controller.action_history)
    assert env_safe.sim.controller.elapsed_time_s > 2.0

    obs_restored, info_restored = env_safe.reset(
        options={"recovery_snapshot": snap, "reset_elapsed_time": True}
    )
    assert info_restored["elapsed_time_s"] == 0.0
    assert env_safe.sim.controller.stopped_steps == pre_stopped
    assert env_safe.sim.continuous_safety_steps == pre_safety
    assert list(env_safe.sim.controller.action_history) == pre_hist
    assert obs_restored[214] == 1.0

    # 3) Section 26.2 2D Visualization headless RGB frame & PNG export
    frame = env_safe.render()
    assert frame is not None
    assert frame.shape == (760, 1080, 3)
    assert frame.dtype == np.uint8
    # Verify non-trivial multi-color rendering (background, bays, rays, vehicle, HUD text)
    assert int(frame.std()) > 20

    out_png = Path("/home/a/.gemini/antigravity/brain/630addbf-281a-4854-b7b1-5154703e0e5a/scratch/step4_preview.png")
    assert env_safe._renderer is not None
    env_safe._renderer.save_png(frame, out_png)
    assert out_png.exists() and out_png.stat().st_size > 10000
    env_safe.close()
