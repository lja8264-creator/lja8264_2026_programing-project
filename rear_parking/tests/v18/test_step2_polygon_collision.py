"""Step 2 numerical verification suite: Polygon Collision & Intrusion (v1.8 Sections 7 & 25 Step 2)."""
from __future__ import annotations

import math
import time

import numpy as np
import pytest
import shapely

from parking_v18.config import load_v18_config
from parking_v18.controllers import GearFSMParams, LowLevelController
from parking_v18.geometry import (
    ForbiddenZone,
    ObstacleSpec,
    ParkingLotLayout,
    PureNumpyReferenceChecker,
    TargetBayCollisionScene,
    ViolationType,
    make_three_bay_test_lot,
)
from parking_v18.vehicle import VehicleParams, VehicleState, body_polygon, integrate_kinematics, wrap_angle


def _load_params() -> tuple[dict, VehicleParams, GearFSMParams]:
    cfg = load_v18_config()
    return cfg, VehicleParams.from_config(cfg), GearFSMParams.from_config(cfg)


def test_step2_body_polygon_vertex_error_under_1mm() -> None:
    """Step 2 Criterion 1: Rear-axle + overhang body polygon vertex error < 1mm."""
    _, vp, _ = _load_params()
    rng = np.random.default_rng(20261212)
    xf = vp.wheelbase_m + vp.front_overhang_m  # 3.58 m
    xr = -vp.rear_overhang_m                   # -0.89 m
    hw = 0.5 * vp.width_m                      # 0.91 m

    for _ in range(200):
        x = float(rng.uniform(-30.0, 30.0))
        y = float(rng.uniform(-30.0, 30.0))
        th = float(rng.uniform(-math.pi, math.pi))
        poly = body_polygon(VehicleState(x=x, y=y, theta=th), vp)
        assert poly.shape == (4, 2)

        c, s = math.cos(th), math.sin(th)
        expected = np.array(
            [
                [x + xf * c - hw * s, y + xf * s + hw * c],
                [x + xr * c - hw * s, y + xr * s + hw * c],
                [x + xr * c + hw * s, y + xr * s - hw * c],
                [x + xf * c + hw * s, y + xf * s - hw * c],
            ],
            dtype=np.float64,
        )
        max_vertex_err_m = float(np.max(np.linalg.norm(poly - expected, axis=1)))
        assert max_vertex_err_m < 1.0e-3  # < 1mm (actual ~1e-15m)

        # Verify physical side lengths & diagonal
        len_left = float(np.linalg.norm(poly[0] - poly[1]))
        wid_rear = float(np.linalg.norm(poly[1] - poly[2]))
        diag = float(np.linalg.norm(poly[0] - poly[2]))
        assert abs(len_left - vp.length_m) < 1.0e-9
        assert abs(wid_rear - vp.width_m) < 1.0e-9
        assert abs(diag - math.hypot(vp.length_m, vp.width_m)) < 1.0e-9


@pytest.mark.parametrize("corner_idx", [0, 1, 2, 3])  # FL, RL, RR, FR
@pytest.mark.parametrize(
    "hazard_category",
    [
        "obstacle",
        "wall",
        "parked_vehicle",
        "other_bay",
        "forbidden_zone",
        "drivable_boundary",
    ],
)
def test_step2_single_vertex_1cm_intrusion_all_24_combinations(
    corner_idx: int,
    hazard_category: str,
) -> None:
    """Step 2 Criterion 2 & 3: Single vertex 1cm intrusion (4 corners x 6 hazard types = 24 cases) 100% detected."""
    _, vp, _ = _load_params()

    # Rotate vehicle so the selected corner has strictly maximal +Y coordinate among all 4 vertices!
    # Local corners: 0:FL(+xf,+hw), 1:RL(-xr,+hw), 2:RR(-xr,-hw), 3:FR(+xf,-hw)
    local_corners = body_polygon(VehicleState(0.0, 0.0, 0.0), vp)
    lx, ly = local_corners[corner_idx]
    corner_angle = math.atan2(ly, lx)
    # Place chosen corner pointing straight toward +Y (pi/2): theta = pi/2 - corner_angle
    theta = wrap_angle(0.5 * math.pi - corner_angle)
    unit_poly = body_polygon(VehicleState(0.0, 0.0, theta), vp)
    y_vals = unit_poly[:, 1]
    max_y = float(y_vals[corner_idx])
    second_max_y = float(np.max(np.delete(y_vals, corner_idx)))
    assert max_y - second_max_y > 0.40  # Chosen corner sticks out > 44cm past every other corner!

    # Boundary plane at Y = 6.00 m inside a wide test lot (bay_width=6.0m > 4.83m vehicle diagonal!)
    plane_y = 6.00
    extra_obs: list[ObstacleSpec] = []
    forb_zones: list[ForbiddenZone] = []
    lot = make_three_bay_test_lot(
        bay_width_m=6.0,
        bay_depth_m=7.0,
        aisle_width_m=12.0,
        aisle_half_length_m=15.0,
    )

    if hazard_category in ("obstacle", "wall", "parked_vehicle"):
        box = np.array([[-5.0, plane_y], [5.0, plane_y], [5.0, plane_y + 2.0], [-5.0, plane_y + 2.0]])
        extra_obs.append(ObstacleSpec(id=f"hz_{hazard_category}", kind=hazard_category, vertices=box))
        expected_vtype = ViolationType.OBSTACLE_COLLISION
    elif hazard_category == "forbidden_zone":
        box = np.array([[-5.0, plane_y], [5.0, plane_y], [5.0, plane_y + 2.0], [-5.0, plane_y + 2.0]])
        forb_zones.append(ForbiddenZone.from_polygon("fz_test", box))
        lot = make_three_bay_test_lot(
            bay_width_m=6.0,
            bay_depth_m=7.0,
            aisle_width_m=12.0,
            aisle_half_length_m=15.0,
            forbidden_zones=tuple(forb_zones),
        )
        expected_vtype = ViolationType.FORBIDDEN_ZONE_INTRUSION
    elif hazard_category == "drivable_boundary":
        # Set aisle top boundary right at Y = plane_y = 6.00 m
        lot = make_three_bay_test_lot(
            bay_width_m=6.0,
            bay_depth_m=7.0,
            aisle_width_m=plane_y,
            aisle_half_length_m=15.0,
        )
        expected_vtype = ViolationType.OUT_OF_DRIVABLE
    elif hazard_category == "other_bay":
        # Rotate setup by -90 deg so chosen corner has maximal +X and intrudes 1cm into bay_right (x >= +3.00m)!
        theta_x = wrap_angle(-corner_angle)
        unit_poly_x = body_polygon(VehicleState(0.0, 0.0, theta_x), vp)
        max_x = float(unit_poly_x[corner_idx, 0])
        assert max_x - float(np.max(np.delete(unit_poly_x[:, 0], corner_idx))) > 0.40

        scene_bay = TargetBayCollisionScene(lot, "bay_center", vp)
        # bay_right boundary is at x = +3.00 m (bay_center is [-3.0, +3.0], width 6.0m > 4.83m vehicle diagonal).
        state_intrude = VehicleState(x=3.00 - max_x + 0.01, y=-2.5, theta=theta_x)
        assert abs(state_intrude.x) < 2.2
        v_in = scene_bay.check_state(state_intrude)
        assert v_in.violated is True
        assert v_in.violation_type == ViolationType.OTHER_BAY_INTRUSION
        assert v_in.entity_id == "bay_right"

        state_safe = VehicleState(x=3.00 - max_x - 0.01, y=-2.5, theta=theta_x)
        v_ok = scene_bay.check_state(state_safe)
        assert v_ok.violated is False
        return
    else:
        raise AssertionError(hazard_category)

    scene = TargetBayCollisionScene(lot, "bay_center", vp, extra_obstacles=extra_obs)

    # 1) Intrude chosen corner by 1.0 cm (0.01 m) across Y = plane_y; vehicle rear axle & center remain > 2m inside aisle!
    state_1cm_in = VehicleState(x=0.0, y=plane_y - max_y + 0.01, theta=theta)
    assert 1.5 < state_1cm_in.y < plane_y - 1.0  # Rear axle is completely safe!
    verdict_in = scene.check_state(state_1cm_in)
    assert verdict_in.violated is True
    assert verdict_in.violation_type == expected_vtype

    # 2) Pull back by 2.0 cm (1.0 cm safe clearance) -> must NOT violate
    state_1cm_safe = VehicleState(x=0.0, y=plane_y - max_y - 0.01, theta=theta)
    verdict_safe = scene.check_state(state_1cm_safe)
    assert verdict_safe.violated is False


def test_step2_shared_boundary_zero_distance_and_epsilon_band() -> None:
    """Step 2 Criterion 4 & Section 7.1: Shared bay boundary contact (dist=0, <= epsilon) is intrusion; entrance is safe."""
    _, vp, _ = _load_params()
    lot = make_three_bay_test_lot(bay_width_m=2.50, bay_depth_m=5.00, aisle_width_m=6.00)
    scene = TargetBayCollisionScene(lot, "bay_center", vp, epsilon_m=1.0e-6)

    # bay_center has x in [-1.25, +1.25], y in [-5.0, 0.0], yaw = +pi/2.
    # At theta = +pi/2, vehicle right side is at x_axle + half_width (0.91 m).
    # Exact shared boundary touch with bay_right (x = +1.25 m) occurs at x_axle = 1.25 - 0.91 = 0.34 m!
    x_touch = 1.25 - vp.half_width_m

    # 1) Exact contact (distance == 0.0) -> intrusion into bay_right!
    v_zero = scene.check_state(VehicleState(x=x_touch, y=-2.5, theta=0.5 * math.pi))
    assert v_zero.violated is True
    assert v_zero.violation_type == ViolationType.OTHER_BAY_INTRUSION
    assert v_zero.entity_id == "bay_right"

    # 2) Within epsilon (distance == 0.5e-6 m <= 1e-6 m) -> intrusion!
    v_eps = scene.check_state(VehicleState(x=x_touch - 0.5e-6, y=-2.5, theta=0.5 * math.pi))
    assert v_eps.violated is True
    assert v_eps.violation_type == ViolationType.OTHER_BAY_INTRUSION

    # 3) Strictly outside epsilon (distance == 5.0e-6 m > 1e-6 m) -> safe!
    v_clear = scene.check_state(VehicleState(x=x_touch - 5.0e-6, y=-2.5, theta=0.5 * math.pi))
    assert v_clear.violated is False

    # 4) Straddling the target bay entrance line (y = 0.0) centered at x = 0.0 -> completely safe!
    v_entrance = scene.check_state(VehicleState(x=0.0, y=-0.5, theta=0.5 * math.pi))
    assert v_entrance.violated is False


def test_step2_geometric_truth_cases_corner_edge_containment_and_rotational_graze() -> None:
    """Step 2 Geometric Truth Tests: corner-corner contact, edge-only crossing, full containment, rotational graze."""
    _, vp, _ = _load_params()
    lot = make_three_bay_test_lot(bay_width_m=3.0, bay_depth_m=6.0, aisle_width_m=10.0, aisle_half_length_m=15.0)

    # Vehicle at (0, 4.0, theta=0): footprint is x in [-0.89, +3.58], y in [4.0 - 0.91, 4.0 + 0.91] = [3.09, 4.91]
    veh_state = VehicleState(x=0.0, y=4.0, theta=0.0)

    # Case A: Corner-to-corner exact point contact at FL vertex (3.58, 4.91)
    obs_corner = ObstacleSpec(
        id="obs_corner_touch",
        kind="obstacle",
        vertices=np.array([[3.58, 4.91], [4.50, 4.91], [4.50, 5.50], [3.58, 5.50]]),
    )
    sc_corner = TargetBayCollisionScene(lot, "bay_center", vp, extra_obstacles=[obs_corner])
    res_corner = sc_corner.check_state(veh_state)
    assert res_corner.violated is True
    assert res_corner.violation_type == ViolationType.OBSTACLE_COLLISION

    # Case B: Pure edge-crossing (all 4 obstacle vertices outside vehicle, all 4 vehicle vertices outside obstacle)
    obs_cross = ObstacleSpec(
        id="obs_edge_cross",
        kind="wall",
        vertices=np.array([[1.0, 2.50], [1.2, 2.50], [1.2, 5.50], [1.0, 5.50]]),
    )
    sc_cross = TargetBayCollisionScene(lot, "bay_center", vp, extra_obstacles=[obs_cross])
    res_cross = sc_cross.check_state(veh_state)
    assert res_cross.violated is True
    assert res_cross.entity_subkind == "wall"

    # Case C1: Obstacle completely contained INSIDE vehicle polygon (no edge intersection!)
    obs_tiny_inside = ObstacleSpec(
        id="obs_inside_car",
        kind="obstacle",
        vertices=np.array([[1.0, 3.9], [1.2, 3.9], [1.2, 4.1], [1.0, 4.1]]),
    )
    sc_in1 = TargetBayCollisionScene(lot, "bay_center", vp, extra_obstacles=[obs_tiny_inside])
    assert sc_in1.check_state(veh_state).violated is True

    # Case C2: Vehicle polygon completely contained INSIDE a large forbidden zone / other bay (no edge intersection!)
    fz_giant = ForbiddenZone.from_polygon(
        "fz_enclosing",
        np.array([[-5.0, 2.0], [6.0, 2.0], [6.0, 7.0], [-5.0, 7.0]]),
    )
    lot_fz = make_three_bay_test_lot(
        bay_width_m=3.0,
        bay_depth_m=6.0,
        aisle_width_m=10.0,
        aisle_half_length_m=15.0,
        forbidden_zones=(fz_giant,),
    )
    sc_in2 = TargetBayCollisionScene(lot_fz, "bay_center", vp)
    res_in2 = sc_in2.check_state(veh_state)
    assert res_in2.violated is True
    assert res_in2.violation_type == ViolationType.FORBIDDEN_ZONE_INTRUSION

    # Case D: Rotational corner graze mid-substep (safe at t=0 and safe at t=dt, collides ONLY at t=dt/2!)
    # Construct a max-steer turn centered symmetrically around the +X peak of the FR corner circle!
    # For left turn (+delta_max = 45 deg), ICR is at (0, +R_rear) = (0, +2.70).
    # Relative to ICR, FR corner is at (+xf, -R_rear - hw) = (+3.58, -3.61), radius R_c = hypot(3.58, 3.61).
    # Let midpoint state s_mid put FR corner right at its topmost/rightmost apex (+R_c, +2.70)!
    r_rear = vp.wheelbase_m / math.tan(vp.max_steer_rad)
    phi_fr = math.atan2(-(r_rear + vp.half_width_m), vp.front_from_rear_axle_m)  # negative angle
    theta_mid = wrap_angle(-phi_fr)  # at this heading, FR corner points purely in +X from ICR!

    # Use a 0.05s turning sweep at v = 1.5 m/s so sagitta (~0.5 mm) >> 5 um penetration:
    # start and end poses are BOTH strictly safe (> 10 um clear), while midpoint penetrates by 5 um!
    dt_graze = 0.05
    s_start = VehicleState(x=0.0, y=5.0, theta=theta_mid, v=1.5, delta=vp.max_steer_rad, engaged_gear=1)
    # Integrate backward by -dt_graze/2 to get s0, and forward by +dt_graze/2 to get s1
    s0 = s_start.copy()
    integrate_kinematics(s0, -1.5, vp.max_steer_rad, 0.5 * dt_graze, vp.wheelbase_m)
    s1 = s_start.copy()
    integrate_kinematics(s1, +1.5, vp.max_steer_rad, 0.5 * dt_graze, vp.wheelbase_m)

    x_mid_peak = float(np.max(body_polygon(s_start, vp)[:, 0]))
    x_end_max = max(
        float(np.max(body_polygon(s0, vp)[:, 0])),
        float(np.max(body_polygon(s1, vp)[:, 0])),
    )
    assert x_mid_peak - x_end_max > 2.0e-5  # Midpoint bulges > 20 um past both endpoints!

    wall_x = x_mid_peak - 5.0e-6  # Penetrated by 5 um at midpoint, but > 15 um clear at both s0 and s1!
    obs_graze = ObstacleSpec(
        id="obs_rot_graze",
        kind="wall",
        vertices=np.array([[wall_x, 0.0], [wall_x + 1.0, 0.0], [wall_x + 1.0, 10.0], [wall_x, 10.0]]),
    )
    # Force single-segment hull over [s0, s1] (`max_sweep_sub_angle_rad=0.10`) to prove the bulge bound itself catches it,
    # AND default scene (`max_sweep_sub_angle_rad=0.01`) also catches it!
    for sub_ang in (0.01, 0.10):
        sc_graze = TargetBayCollisionScene(
            lot,
            "bay_center",
            vp,
            extra_obstacles=[obs_graze],
            max_sweep_sub_angle_rad=sub_ang,
        )
        assert sc_graze.check_state(s0).violated is False
        assert sc_graze.check_state(s1).violated is False
        swept_res = sc_graze.check_swept_substep(s0, s1)
        assert swept_res.violated is True
        assert swept_res.violation_type == ViolationType.OBSTACLE_COLLISION


def test_step2_thin_1cm_obstacle_tunneling_detected_100_percent() -> None:
    """Step 2 Criterion 5: 1cm thin obstacle passed only between substeps is 100% detected."""
    _, vp, _ = _load_params()
    lot = make_three_bay_test_lot(bay_width_m=3.0, bay_depth_m=6.0, aisle_width_m=10.0, aisle_half_length_m=15.0)
    thin_wall = ObstacleSpec(
        id="thin_1cm_barrier",
        kind="obstacle",
        vertices=np.array([[0.00, 3.0], [0.01, 3.0], [0.01, 6.0], [0.00, 6.0]]),
    )
    scene = TargetBayCollisionScene(lot, "bay_center", vp, extra_obstacles=[thin_wall])

    # Case 1: Realistic 100Hz 1.5 m/s step (1.5cm travel) where front bumper crosses the 1cm blade
    s0_real = VehicleState(x=-vp.front_from_rear_axle_m - 0.002, y=4.5, theta=0.0)
    s1_real = VehicleState(x=-vp.front_from_rear_axle_m + 0.013, y=4.5, theta=0.0)
    assert scene.check_state(s0_real).violated is False
    assert scene.check_swept_substep(s0_real, s1_real).violated is True

    # Case 2: Complete leapfrog where s0 is entirely left of the 1cm wall and s1 is entirely right of it!
    s0_jump = VehicleState(x=-vp.front_from_rear_axle_m - 0.20, y=4.5, theta=0.0)
    s1_jump = VehicleState(x=vp.rear_overhang_m + 0.21, y=4.5, theta=0.0)
    assert scene.check_state(s0_jump).violated is False
    assert scene.check_state(s1_jump).violated is False
    res_jump = scene.check_swept_substep(s0_jump, s1_jump)
    assert res_jump.violated is True
    assert res_jump.entity_id == "thin_1cm_barrier"


def test_step2_independent_numpy_reference_10000_random_poses_on_morai_lot() -> None:
    """Step 2 Criterion 6: 10,000 random poses vs zero-Shapely pure-NumPy reference -> 100% agreement outside epsilon band."""
    _, vp, _ = _load_params()
    layout = ParkingLotLayout.load()

    # Add realistic parked neighbor vehicles & a wall obstacle to exercise all 4 violation classes simultaneously
    bay_16 = layout.get_bay("bay_16")
    bay_20 = layout.get_bay("bay_20")
    angled_04 = layout.get_bay("angled_04")
    extra_obs = [
        bay_16.spawn_parked_vehicle(vp),
        bay_20.spawn_parked_vehicle(vp),
        angled_04.spawn_parked_vehicle(vp),
    ]
    scene = TargetBayCollisionScene(layout, "bay_19", vp, extra_obstacles=extra_obs, epsilon_m=1.0e-6)

    # Extract raw rings once to instantiate the zero-Shapely PureNumpyReferenceChecker
    drivable_parts = []
    for part in shapely.get_parts(scene.drivable_region):
        ext = np.asarray(part.exterior.coords[:-1], dtype=np.float64)
        holes = tuple(np.asarray(h.coords[:-1], dtype=np.float64) for h in part.interiors)
        drivable_parts.append((ext, holes))

    forb_parts = []
    for fz in layout.forbidden_zones:
        for ext, holes in fz.rings:
            forb_parts.append((ext, holes))

    other_bay_polys = tuple(b.vertices for b in layout.bays if b.id != "bay_19")
    obs_polys = tuple(ob.vertices for ob in scene.obstacle_specs)

    ref_checker = PureNumpyReferenceChecker(
        vehicle_params=vp,
        drivable_parts=tuple(drivable_parts),
        other_bay_polygons=other_bay_polys,
        forbidden_parts=tuple(forb_parts),
        obstacle_polygons=obs_polys,
        epsilon_m=1.0e-6,
    )

    # Shrunk vehicle params (-5 um on every side) to distinguish shallow boundary grazes (<= 5 um)
    # from true overlapping collisions (> 5 um penetration) when ref_dist == 0.0.
    eps_band = 5.0e-6
    vp_shrunk = VehicleParams(
        length_m=vp.length_m - 2.0 * eps_band,
        width_m=vp.width_m - 2.0 * eps_band,
        wheelbase_m=vp.wheelbase_m,
        front_overhang_m=vp.front_overhang_m - eps_band,
        rear_overhang_m=vp.rear_overhang_m - eps_band,
        max_forward_speed_mps=vp.max_forward_speed_mps,
        max_reverse_speed_mps=vp.max_reverse_speed_mps,
        max_steer_rad=vp.max_steer_rad,
        max_accel_mps2=vp.max_accel_mps2,
        max_decel_mps2=vp.max_decel_mps2,
        steer_rate_rad_s=vp.steer_rate_rad_s,
        allow_static_steering=vp.allow_static_steering,
        steer_rate_static_rad_s=vp.steer_rate_static_rad_s,
    )
    ref_checker_shrunk = PureNumpyReferenceChecker(
        vehicle_params=vp_shrunk,
        drivable_parts=tuple(drivable_parts),
        other_bay_polygons=other_bay_polys,
        forbidden_parts=tuple(forb_parts),
        obstacle_polygons=obs_polys,
        epsilon_m=0.0,
    )

    rng = np.random.default_rng(20261212)
    gx, gy, gth = layout.get_bay("bay_19").goal_rear_axle_pose(vp)
    minx, miny, maxx, maxy = scene.drivable_region.bounds

    mismatches = 0
    excluded_epsilon_band = 0
    safe_count = 0
    violated_count = 0

    for i in range(10000):
        if i < 4000:
            # Near target bay & neighbor bays / aisle handover region (high mix of safe + near-boundary + intruding poses)
            x = gx + float(rng.uniform(-6.0, 6.0))
            y = gy + float(rng.uniform(-6.0, 6.0))
            th = wrap_angle(gth + float(rng.uniform(-math.pi, math.pi)))
        elif i < 7000:
            # Very tight jitter around goal pose (mostly safe or slight neighbour-line touches)
            x = gx + float(rng.uniform(-0.45, 0.45))
            y = gy + float(rng.uniform(-0.60, 1.50))
            th = wrap_angle(gth + float(rng.uniform(-0.25, 0.25)))
        else:
            # Full parking-lot wide sampling (holes, forbidden zones, angled bays, outside drivable)
            x = float(rng.uniform(minx - 2.0, maxx + 2.0))
            y = float(rng.uniform(miny - 2.0, maxy + 2.0))
            th = float(rng.uniform(-math.pi, math.pi))

        st = VehicleState(x=x, y=y, theta=th)
        v_main = scene.check_state(st)
        ref_violated, ref_dist = ref_checker.check_state_with_signed_margin(st)

        # Exclude ONLY poses within ±5 um of the exact geometric boundary
        if 0.0 < ref_dist <= (scene.epsilon_m + eps_band):
            excluded_epsilon_band += 1
            continue
        if ref_dist == 0.0:
            shrunk_violated, _ = ref_checker_shrunk.check_state_with_signed_margin(st)
            if not shrunk_violated:
                excluded_epsilon_band += 1
                continue

        if v_main.violated:
            violated_count += 1
        else:
            safe_count += 1

        if v_main.violated != ref_violated:
            mismatches += 1

    assert safe_count > 1000, f"Expected substantial safe poses in 10,000 sample, got {safe_count}"
    assert violated_count > 3000, f"Expected substantial colliding poses in 10,000 sample, got {violated_count}"
    assert mismatches == 0, (
        f"Found {mismatches} mismatches vs independent pure-NumPy reference (excluded_eps={excluded_epsilon_band})"
    )


def test_step2_1000hz_reference_zero_missed_collisions_and_throughput() -> None:
    """Step 2 Criteria 7 & 9: 0 missed collisions vs 1,000Hz reference, and >= 200 policy steps/s throughput."""
    _, vp, fp = _load_params()
    layout = ParkingLotLayout.load()
    extra_obs = [
        layout.get_bay("bay_16").spawn_parked_vehicle(vp),
        layout.get_bay("bay_20").spawn_parked_vehicle(vp),
        layout.get_bay("angled_02").spawn_parked_vehicle(vp),
    ]
    scene = TargetBayCollisionScene(layout, "bay_19", vp, extra_obstacles=extra_obs)
    ctrl = LowLevelController(vp, fp)

    rng = np.random.default_rng(181818)
    gx, gy, gth = layout.get_bay("bay_19").goal_rear_axle_pose(vp)

    missed_vs_1000hz = 0
    conservative_overdetections = 0
    total_substeps_checked = 0
    both_collided = 0

    # Roll out 250 short multi-steer trajectories (5,000 x 100Hz substeps) around bays, parked cars, and boundaries
    for ep in range(250):
        state = VehicleState(
            x=gx + float(rng.uniform(-3.0, 3.0)),
            y=gy + float(rng.uniform(-2.0, 4.0)),
            theta=wrap_angle(gth + float(rng.uniform(-1.0, 1.0))),
            v=0.0,
            delta=float(rng.uniform(-vp.max_steer_rad, vp.max_steer_rad)),
            engaged_gear=1 if ep % 2 == 0 else -1,
        )
        ctrl.reset(state)
        act = (float(rng.choice([-1.0, -0.7, 0.7, 1.0])), float(rng.choice([-1.0, -0.5, 0.5, 1.0])))
        ctrl.submit_policy_action(act)

        for _ in range(20):
            s_prev = state.copy()
            ctrl.step_substep(state)
            v_swept = scene.check_swept_substep(s_prev, state)
            v_1000 = scene.check_reference_1000hz(s_prev, state, subdivisions=10)
            total_substeps_checked += 1

            if v_1000.violated and not v_swept.violated:
                missed_vs_1000hz += 1
            elif v_swept.violated and not v_1000.violated:
                conservative_overdetections += 1
            elif v_swept.violated and v_1000.violated:
                both_collided += 1

    assert total_substeps_checked == 5000
    assert both_collided > 500
    assert missed_vs_1000hz == 0, f"Swept 100Hz missed {missed_vs_1000hz} collisions detected by 1,000Hz!"

    # Criterion 9: Single-process policy steps/s throughput (1 policy step = 10 x 100Hz physics + FSM + swept check)
    bench_state = layout.get_bay("bay_19").goal_vehicle_state(vp)
    ctrl.reset(bench_state)
    n_policy_steps = 800
    t0 = time.perf_counter()
    for k in range(n_policy_steps):
        # Oscillate small safe motions inside/near target bay so physics + FSM + swept hull run every substep
        av = 0.35 if (k // 20) % 2 == 0 else -0.35
        ad = 0.50 if (k // 10) % 2 == 0 else -0.50
        s_run = bench_state.copy()
        ctrl.reset(s_run)
        s_prev = s_run.copy()

        def _check_stop(st: VehicleState, _tr, _idx: int) -> bool:
            nonlocal s_prev
            verdict = scene.check_swept_substep(s_prev, st)
            s_prev = st.copy()
            return verdict.violated

        ctrl.step_policy(s_run, (av, ad), early_stop_fn=_check_stop)
    elapsed = time.perf_counter() - t0
    policy_steps_per_sec = n_policy_steps / max(elapsed, 1e-9)
    assert policy_steps_per_sec >= 200.0, (
        f"Throughput {policy_steps_per_sec:.1f} policy steps/s below 200 target"
    )


def test_mirror_symmetry_and_forbidden_boundary_segment_consistency() -> None:
    """Section 5.3 mirror_y symmetry & Section 9.7 unified forbidden boundary segments consistency."""
    _, vp, _ = _load_params()
    layout = ParkingLotLayout.load()
    mirrored_layout = layout.mirror_y()

    scene_orig = TargetBayCollisionScene(layout, "angled_06", vp)
    scene_mirr = TargetBayCollisionScene(mirrored_layout, "angled_06", vp)

    # Goal state in original and mirrored lot must both be strictly inside target bay with identical clearance!
    g_orig = layout.get_bay("angled_06").goal_vehicle_state(vp)
    g_mirr = VehicleState(x=g_orig.x, y=-g_orig.y, theta=wrap_angle(-g_orig.theta), engaged_gear=-1)

    in_o, clr_o = scene_orig.target_bay_containment_clearance(g_orig)
    in_m, clr_m = scene_mirr.target_bay_containment_clearance(g_mirr)
    assert in_o is True and in_m is True
    assert clr_o >= 0.05
    assert clr_o == pytest.approx(clr_m, abs=1e-9)

    # Verify forbidden_boundary_segments does NOT block the target bay entrance!
    ent_a, ent_b = layout.get_bay("angled_06").entrance_segment()
    ent_mid = 0.5 * (ent_a + ent_b)
    segs = scene_orig.forbidden_boundary_segments
    assert len(segs) > 50
    # Midpoint of target bay entrance sits in the open interior between aisle and target bay (> 0.5m from side lines)
    from parking_v18.geometry.reference_numpy import point_to_segments_min_dist
    dist_ent_mid_to_forbidden = point_to_segments_min_dist(ent_mid, segs[:, 0], segs[:, 1])
    assert dist_ent_mid_to_forbidden > 0.80
