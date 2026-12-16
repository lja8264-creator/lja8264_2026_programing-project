"""Full-body Polygon & Swept Polygon collision and intrusion detection (v1.8 Section 7 & 25 Step 2)."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterable

import numpy as np
import shapely
from shapely.ops import nearest_points

from parking_v18.geometry.lot_map import ObstacleSpec, ParkingBay, ParkingLotLayout
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, body_polygon, wrap_angle


class ViolationType(str, Enum):
    NONE = "none"
    OBSTACLE_COLLISION = "obstacle_collision"
    OTHER_BAY_INTRUSION = "other_bay_intrusion"
    FORBIDDEN_ZONE_INTRUSION = "forbidden_zone_intrusion"
    OUT_OF_DRIVABLE = "out_of_drivable"


@dataclass(frozen=True)
class CollisionVerdict:
    violated: bool
    violation_type: ViolationType = ViolationType.NONE
    entity_id: str | None = None
    entity_subkind: str | None = None
    min_distance_m: float = math.inf
    contact_point_xy: tuple[float, float] | None = None


def rotational_arc_bulge_bound(
    arc_length_m: float,
    delta_theta_rad: float,
    max_corner_radius_m: float,
) -> float:
    """Strict geometric upper bound on max_t dist(P(t), Hull(P(t0) U P(t1))) along a circular arc."""
    abs_dtheta = abs(float(delta_theta_rad))
    if abs_dtheta <= 1e-12:
        return 0.0
    abs_ds = abs(float(arc_length_m))
    return 1.01 * (abs_ds * abs_dtheta + float(max_corner_radius_m) * (abs_dtheta * abs_dtheta)) / 8.0


def interpolate_sweep_poses(
    state_0: VehicleState,
    state_1: VehicleState,
    num_segments: int,
) -> tuple[list[VehicleState], float]:
    """Interpolate intermediate poses along the kinematic circular arc (or SE(2) segment) from state_0 to state_1.

    Returns (poses_list_of_length_num_segments_plus_1, total_arc_length_m).
    """
    if num_segments <= 0:
        raise ValueError(f"num_segments must be >= 1, got {num_segments}")

    dtheta = wrap_angle(state_1.theta - state_0.theta)
    dx = state_1.x - state_0.x
    dy = state_1.y - state_0.y
    chord_len = math.hypot(dx, dy)

    if num_segments == 1:
        if abs(dtheta) <= 1e-12 or chord_len <= 1e-12:
            arc_len = chord_len
        else:
            half = 0.5 * dtheta
            sin_half = math.sin(half)
            arc_len = chord_len * abs(half / sin_half) if abs(sin_half) > 1e-12 else chord_len
        return [state_0, state_1], arc_len

    poses: list[VehicleState] = [state_0]
    if abs(dtheta) <= 1e-12 or chord_len <= 1e-12:
        for k in range(1, num_segments):
            u = k / num_segments
            poses.append(
                VehicleState(
                    x=state_0.x + u * dx,
                    y=state_0.y + u * dy,
                    theta=wrap_angle(state_0.theta + u * dtheta),
                    v=state_1.v,
                    delta=state_1.delta,
                    engaged_gear=state_1.engaged_gear,
                )
            )
        poses.append(state_1)
        return poses, chord_len

    mid_heading = state_0.theta + 0.5 * dtheta
    proj = dx * math.cos(mid_heading) + dy * math.sin(mid_heading)
    half = 0.5 * dtheta
    sin_half = math.sin(half)

    if abs(abs(proj) - chord_len) <= 1e-5 * max(1.0, chord_len) and abs(sin_half) > 1e-12:
        signed_ds = proj * (half / sin_half)
        curvature = dtheta / signed_ds
        for k in range(1, num_segments):
            u = k / num_segments
            th = state_0.theta + u * dtheta
            poses.append(
                VehicleState(
                    x=state_0.x + (math.sin(th) - math.sin(state_0.theta)) / curvature,
                    y=state_0.y + (-math.cos(th) + math.cos(state_0.theta)) / curvature,
                    theta=wrap_angle(th),
                    v=state_1.v,
                    delta=state_1.delta,
                    engaged_gear=state_1.engaged_gear,
                )
            )
        poses.append(state_1)
        return poses, abs(signed_ds)

    for k in range(1, num_segments):
        u = k / num_segments
        poses.append(
            VehicleState(
                x=state_0.x + u * dx,
                y=state_0.y + u * dy,
                theta=wrap_angle(state_0.theta + u * dtheta),
                v=state_1.v,
                delta=state_1.delta,
                engaged_gear=state_1.engaged_gear,
            )
        )
    poses.append(state_1)
    return poses, chord_len


def _extract_boundary_segments(geom: shapely.Geometry) -> np.ndarray:
    """Extract all finite boundary line segments (S, 2, 2) from a Polygon or MultiPolygon."""
    segs: list[list[np.ndarray]] = []
    for part in shapely.get_parts(geom):
        if isinstance(part, shapely.Polygon) and not part.is_empty:
            for ring in (part.exterior, *part.interiors):
                coords = np.asarray(ring.coords, dtype=np.float64)
                for a, b in zip(coords[:-1], coords[1:]):
                    if float(np.linalg.norm(b - a)) > 1e-10:
                        segs.append([a, b])
    if not segs:
        return np.empty((0, 2, 2), dtype=np.float64)
    return np.asarray(segs, dtype=np.float64)


class TargetBayCollisionScene:
    """Precomputed collision & intrusion evaluator for a specific target bay and obstacle layout.

    Enforces v1.8 Section 7:
      - Full body Polygon (never center point)
      - Obstacles / walls / parked vehicles -> OBSTACLE_COLLISION
      - All non-target bays (including empty bays and shared paint-centerline contact) -> OTHER_BAY_INTRUSION
      - Map forbidden zones -> FORBIDDEN_ZONE_INTRUSION
      - Outside (aisles U target_bay) or touching its outer boundary -> OUT_OF_DRIVABLE
      - Swept 100Hz continuous collision check with conservative rotational arc bulge bound
    """

    def __init__(
        self,
        layout: ParkingLotLayout,
        target_bay_id: str,
        vehicle_params: VehicleParams,
        extra_obstacles: Iterable[ObstacleSpec] = (),
        epsilon_m: float = 1.0e-6,
        max_sweep_sub_angle_rad: float = 0.01,
    ) -> None:
        if epsilon_m < 0.0 or not math.isfinite(epsilon_m):
            raise ValueError(f"Invalid epsilon_m={epsilon_m}")
        self.layout = layout
        self.target_bay: ParkingBay = layout.get_bay(target_bay_id)
        self.target_bay_id = target_bay_id
        self.vehicle_params = vehicle_params
        self.epsilon_m = float(epsilon_m)
        self.max_sweep_sub_angle_rad = float(max_sweep_sub_angle_rad)
        self.max_corner_radius_m = math.hypot(
            max(vehicle_params.front_from_rear_axle_m, vehicle_params.rear_overhang_m),
            vehicle_params.half_width_m,
        )

        # 1) Target bay & non-target bays
        self.target_bay_poly = shapely.Polygon(self.target_bay.vertices)
        if not self.target_bay_poly.is_valid:
            self.target_bay_poly = shapely.make_valid(self.target_bay_poly)
        shapely.prepare(self.target_bay_poly)

        self.other_bays: list[tuple[str, shapely.Polygon]] = []
        for bay in layout.bays:
            if bay.id == target_bay_id:
                continue
            bp = shapely.Polygon(bay.vertices)
            if not bp.is_valid:
                bp = shapely.make_valid(bp)
            shapely.prepare(bp)
            self.other_bays.append((bay.id, bp))
        self.other_bays_union = (
            shapely.union_all([p for _, p in self.other_bays])
            if self.other_bays
            else shapely.Polygon()
        )
        shapely.prepare(self.other_bays_union)

        # 2) Physical obstacles (static map obstacles + dynamic/parked neighbor vehicles)
        all_obs_specs = [*layout.obstacles, *list(extra_obstacles)]
        self.obstacle_specs: tuple[ObstacleSpec, ...] = tuple(all_obs_specs)
        self.obstacles: list[tuple[str, str, shapely.Polygon]] = []
        for ob in self.obstacle_specs:
            op = shapely.Polygon(ob.vertices)
            if not op.is_valid:
                op = shapely.make_valid(op)
            shapely.prepare(op)
            self.obstacles.append((ob.id, ob.kind, op))
        self.obstacles_union = (
            shapely.union_all([p for _, _, p in self.obstacles])
            if self.obstacles
            else shapely.Polygon()
        )
        shapely.prepare(self.obstacles_union)

        # 3) Map forbidden zones
        self.forbidden_zones: list[tuple[str, shapely.Geometry]] = []
        for fz in layout.forbidden_zones:
            parts = [
                shapely.Polygon(ext, holes=[h for h in holes])
                for ext, holes in fz.rings
            ]
            fg = parts[0] if len(parts) == 1 else shapely.MultiPolygon(parts)
            if not fg.is_valid:
                fg = shapely.make_valid(fg)
            shapely.prepare(fg)
            self.forbidden_zones.append((fz.id, fg))
        self.forbidden_union = (
            shapely.union_all([g for _, g in self.forbidden_zones])
            if self.forbidden_zones
            else shapely.Polygon()
        )
        shapely.prepare(self.forbidden_union)

        # 4) Drivable region = aisles U target_bay (Section 9.7)
        aisle_polys = [shapely.Polygon(p) for p in layout.aisle_polygons]
        self.aisle_union = shapely.union_all(aisle_polys) if aisle_polys else shapely.Polygon()
        self.drivable_region = shapely.union_all([self.aisle_union, self.target_bay_poly])
        if self.drivable_region.is_empty or not self.drivable_region.is_valid:
            self.drivable_region = shapely.make_valid(self.drivable_region)
        shapely.prepare(self.drivable_region)
        self.drivable_boundary = self.drivable_region.boundary
        shapely.prepare(self.drivable_boundary)

        # 5) Map-allowed region (for Section 9.7 unified forbidden-boundary segments) and full allowed region
        exclusions_map = [g for g in (self.other_bays_union, self.forbidden_union) if not g.is_empty]
        self.map_allowed_region = (
            self.drivable_region.difference(shapely.union_all(exclusions_map))
            if exclusions_map
            else self.drivable_region
        )
        shapely.prepare(self.map_allowed_region)
        # Guaranteed identical boundary segment set for Section 9.7 map-forbidden sensors!
        self.forbidden_boundary_segments: np.ndarray = _extract_boundary_segments(self.map_allowed_region)

        exclusions_all = [g for g in (*exclusions_map, self.obstacles_union) if not g.is_empty]
        self.allowed_region = (
            self.drivable_region.difference(shapely.union_all(exclusions_all))
            if exclusions_all
            else self.drivable_region
        )
        shapely.prepare(self.allowed_region)

        # 6) Conservative 2mm inner safe envelope for O(1) fast-path acceptance (0 false negatives possible)
        self.fast_safe_margin_m = max(2.0e-3, 10.0 * self.epsilon_m)
        erode_radius = self.fast_safe_margin_m / math.cos(math.pi / 32.0)
        self.fast_safe_inner = self.allowed_region.buffer(-erode_radius, quad_segs=16)
        if not self.fast_safe_inner.is_empty:
            shapely.prepare(self.fast_safe_inner)

    @staticmethod
    def _contact_xy(hull_geom: shapely.Geometry, target_geom: shapely.Geometry) -> tuple[float, float]:
        p_hull, p_target = nearest_points(hull_geom, target_geom)
        return (0.5 * (float(p_hull.x) + float(p_target.x)), 0.5 * (float(p_hull.y) + float(p_target.y)))

    def check_shapely_convex_polygon(
        self,
        hull_poly: shapely.Polygon,
        extra_margin_m: float = 0.0,
    ) -> CollisionVerdict:
        threshold = self.epsilon_m + float(extra_margin_m)

        # Fast-path: strictly >= fast_safe_margin_m away from ALL obstacles, non-target bays,
        # forbidden zones, and outer drivable boundaries.
        if (
            threshold < self.fast_safe_margin_m
            and not self.fast_safe_inner.is_empty
            and shapely.covers(self.fast_safe_inner, hull_poly)
        ):
            return CollisionVerdict(
                violated=False,
                violation_type=ViolationType.NONE,
                min_distance_m=self.fast_safe_margin_m,
            )

        # Narrow-phase 1: Physical obstacles / walls / parked vehicles
        if not self.obstacles_union.is_empty and self.obstacles_union.distance(hull_poly) <= threshold:
            best_obs = None
            best_dist = math.inf
            for oid, okind, opoly in self.obstacles:
                d = float(opoly.distance(hull_poly))
                if d <= threshold and d < best_dist:
                    best_dist = d
                    best_obs = (oid, okind, opoly)
                    if d == 0.0:
                        break
            if best_obs is not None:
                oid, okind, opoly = best_obs
                return CollisionVerdict(
                    violated=True,
                    violation_type=ViolationType.OBSTACLE_COLLISION,
                    entity_id=oid,
                    entity_subkind=okind,
                    min_distance_m=best_dist,
                    contact_point_xy=self._contact_xy(hull_poly, opoly),
                )

        # Narrow-phase 2: Non-target parking bays (including empty bays & shared boundary contact)
        if not self.other_bays_union.is_empty and self.other_bays_union.distance(hull_poly) <= threshold:
            best_bay = None
            best_dist = math.inf
            for bid, bpoly in self.other_bays:
                d = float(bpoly.distance(hull_poly))
                if d <= threshold and d < best_dist:
                    best_dist = d
                    best_bay = (bid, bpoly)
                    if d == 0.0:
                        break
            if best_bay is not None:
                bid, bpoly = best_bay
                return CollisionVerdict(
                    violated=True,
                    violation_type=ViolationType.OTHER_BAY_INTRUSION,
                    entity_id=bid,
                    entity_subkind="parking_bay",
                    min_distance_m=best_dist,
                    contact_point_xy=self._contact_xy(hull_poly, bpoly),
                )

        # Narrow-phase 3: Map forbidden zones
        if not self.forbidden_union.is_empty and self.forbidden_union.distance(hull_poly) <= threshold:
            best_fz = None
            best_dist = math.inf
            for zid, zgeom in self.forbidden_zones:
                d = float(zgeom.distance(hull_poly))
                if d <= threshold and d < best_dist:
                    best_dist = d
                    best_fz = (zid, zgeom)
                    if d == 0.0:
                        break
            if best_fz is not None:
                zid, zgeom = best_fz
                return CollisionVerdict(
                    violated=True,
                    violation_type=ViolationType.FORBIDDEN_ZONE_INTRUSION,
                    entity_id=zid,
                    entity_subkind="forbidden_zone",
                    min_distance_m=best_dist,
                    contact_point_xy=self._contact_xy(hull_poly, zgeom),
                )

        # Narrow-phase 4: Outside drivable region or touching drivable boundary within threshold
        if not shapely.covers(self.drivable_region, hull_poly):
            bdist = float(self.drivable_boundary.distance(hull_poly))
            return CollisionVerdict(
                violated=True,
                violation_type=ViolationType.OUT_OF_DRIVABLE,
                entity_id="drivable_boundary",
                entity_subkind="drivable_boundary",
                min_distance_m=0.0,
                contact_point_xy=self._contact_xy(hull_poly, self.drivable_boundary)
                if not self.drivable_boundary.is_empty
                else None,
            )

        bdist = float(self.drivable_boundary.distance(hull_poly))
        if bdist <= threshold:
            return CollisionVerdict(
                violated=True,
                violation_type=ViolationType.OUT_OF_DRIVABLE,
                entity_id="drivable_boundary",
                entity_subkind="drivable_boundary",
                min_distance_m=bdist,
                contact_point_xy=self._contact_xy(hull_poly, self.drivable_boundary),
            )

        # Safe inside the narrow band (threshold < dist <= fast_safe_margin_m)
        min_clear = bdist
        if not self.obstacles_union.is_empty:
            min_clear = min(min_clear, float(self.obstacles_union.distance(hull_poly)))
        if not self.other_bays_union.is_empty:
            min_clear = min(min_clear, float(self.other_bays_union.distance(hull_poly)))
        if not self.forbidden_union.is_empty:
            min_clear = min(min_clear, float(self.forbidden_union.distance(hull_poly)))

        return CollisionVerdict(
            violated=False,
            violation_type=ViolationType.NONE,
            min_distance_m=min_clear,
        )

    def check_polygon(self, poly_xy: np.ndarray, extra_margin_m: float = 0.0) -> CollisionVerdict:
        arr = np.asarray(poly_xy, dtype=np.float64)
        return self.check_shapely_convex_polygon(shapely.Polygon(arr), extra_margin_m=extra_margin_m)

    def check_state(self, state: VehicleState) -> CollisionVerdict:
        """Check static 4-corner full vehicle body polygon at a single instant."""
        poly_xy = body_polygon(state, self.vehicle_params)
        return self.check_shapely_convex_polygon(shapely.Polygon(poly_xy), extra_margin_m=0.0)

    def check_swept_substep(
        self,
        state_0: VehicleState,
        state_1: VehicleState,
    ) -> CollisionVerdict:
        """Conservative continuous collision & intrusion check over a 100Hz substep [state_0 -> state_1]."""
        dx = state_1.x - state_0.x
        dy = state_1.y - state_0.y
        dtheta = wrap_angle(state_1.theta - state_0.theta)
        if abs(dx) == 0.0 and abs(dy) == 0.0 and abs(dtheta) == 0.0:
            return self.check_state(state_1)

        num_segs = max(1, int(math.ceil(abs(dtheta) / self.max_sweep_sub_angle_rad)))
        poses, total_arc_m = interpolate_sweep_poses(state_0, state_1, num_segments=num_segs)
        seg_arc_m = total_arc_m / num_segs
        seg_dtheta = dtheta / num_segs
        bulge_m = rotational_arc_bulge_bound(seg_arc_m, seg_dtheta, self.max_corner_radius_m)

        min_safe_dist = math.inf
        poly_a = body_polygon(poses[0], self.vehicle_params)
        for seg_idx in range(num_segs):
            poly_b = body_polygon(poses[seg_idx + 1], self.vehicle_params)
            hull = shapely.multipoints(np.vstack((poly_a, poly_b))).convex_hull
            verdict = self.check_shapely_convex_polygon(hull, extra_margin_m=bulge_m)
            if verdict.violated:
                return verdict
            min_safe_dist = min(min_safe_dist, verdict.min_distance_m)
            poly_a = poly_b

        return CollisionVerdict(
            violated=False,
            violation_type=ViolationType.NONE,
            min_distance_m=min_safe_dist,
        )

    def check_reference_1000hz(
        self,
        state_0: VehicleState,
        state_1: VehicleState,
        subdivisions: int = 10,
    ) -> CollisionVerdict:
        """Discrete 1,000Hz (10x fine subdivision of a 100Hz substep) reference check (Step 2)."""
        poses, _ = interpolate_sweep_poses(state_0, state_1, num_segments=subdivisions)
        min_dist = math.inf
        for pose in poses:
            v = self.check_state(pose)
            if v.violated:
                return v
            min_dist = min(min_dist, v.min_distance_m)
        return CollisionVerdict(violated=False, violation_type=ViolationType.NONE, min_distance_m=min_dist)

    def exact_clearance_m(self, state: VehicleState) -> float:
        """Exact Euclidean body-to-nearest-hazard/boundary distance (0.0 if violating)."""
        bpoly = shapely.Polygon(body_polygon(state, self.vehicle_params))
        if not shapely.covers(self.allowed_region, bpoly):
            return 0.0
        dist = float(self.allowed_region.boundary.distance(bpoly))
        return 0.0 if dist <= self.epsilon_m else dist

    def target_bay_containment_clearance(self, state: VehicleState) -> tuple[bool, float]:
        """Return (is_fully_inside_target_bay, boundary_clearance_m) for v1.8 Section 11 success check."""
        bpoly = shapely.Polygon(body_polygon(state, self.vehicle_params))
        if not shapely.covers(self.target_bay_poly, bpoly):
            return (False, 0.0)
        return (True, float(self.target_bay_poly.boundary.distance(bpoly)))
