"""Independent pure-NumPy analytical collision & intrusion reference (zero Shapely usage for Step 2 cross-check)."""
from __future__ import annotations

import math

import numpy as np

from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, body_polygon


def _orient2d(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    return float((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


def _on_segment(a: np.ndarray, b: np.ndarray, p: np.ndarray, tol: float = 1e-12) -> bool:
    if abs(_orient2d(a, b, p)) > tol:
        return False
    return (
        min(a[0], b[0]) - tol <= p[0] <= max(a[0], b[0]) + tol
        and min(a[1], b[1]) - tol <= p[1] <= max(a[1], b[1]) + tol
    )


def segments_intersect(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> bool:
    """Exact closed segment-segment intersection in pure NumPy."""
    o1 = _orient2d(a0, a1, b0)
    o2 = _orient2d(a0, a1, b1)
    o3 = _orient2d(b0, b1, a0)
    o4 = _orient2d(b0, b1, a1)

    if ((o1 > 0.0 and o2 < 0.0) or (o1 < 0.0 and o2 > 0.0)) and (
        (o3 > 0.0 and o4 < 0.0) or (o3 < 0.0 and o4 > 0.0)
    ):
        return True
    if _on_segment(a0, a1, b0):
        return True
    if _on_segment(a0, a1, b1):
        return True
    if _on_segment(b0, b1, a0):
        return True
    if _on_segment(b0, b1, a1):
        return True
    return False


def point_to_segments_min_dist(pt: np.ndarray, seg_a: np.ndarray, seg_b: np.ndarray) -> float:
    """Vectorized exact Euclidean distance from a 2D point to N closed line segments [seg_a, seg_b]."""
    ab = seg_b - seg_a
    ap = pt[None, :] - seg_a
    len_sq = np.sum(ab * ab, axis=1)
    safe_len_sq = np.where(len_sq > 1e-24, len_sq, 1.0)
    t = np.clip(np.sum(ap * ab, axis=1) / safe_len_sq, 0.0, 1.0)
    t = np.where(len_sq > 1e-24, t, 0.0)
    proj = seg_a + t[:, None] * ab
    diff = pt[None, :] - proj
    return float(np.sqrt(np.min(np.sum(diff * diff, axis=1))))


def point_in_ring_inclusive(pt: np.ndarray, ring: np.ndarray) -> bool:
    """Winding-number point-in-polygon check (True if inside or on boundary)."""
    n = len(ring)
    seg_a = ring
    seg_b = np.roll(ring, -1, axis=0)
    if point_to_segments_min_dist(pt, seg_a, seg_b) <= 1e-12:
        return True

    wn = 0
    px, py = float(pt[0]), float(pt[1])
    for i in range(n):
        x0, y0 = float(ring[i, 0]), float(ring[i, 1])
        x1, y1 = float(ring[(i + 1) % n, 0]), float(ring[(i + 1) % n, 1])
        if y0 <= py:
            if y1 > py and ((x1 - x0) * (py - y0) - (px - x0) * (y1 - y0)) > 0.0:
                wn += 1
        else:
            if y1 <= py and ((x1 - x0) * (py - y0) - (px - x0) * (y1 - y0)) < 0.0:
                wn -= 1
    return wn != 0


def point_in_ring_with_holes(pt: np.ndarray, exterior: np.ndarray, holes: tuple[np.ndarray, ...]) -> bool:
    if not point_in_ring_inclusive(pt, exterior):
        return False
    for hole in holes:
        seg_a = hole
        seg_b = np.roll(hole, -1, axis=0)
        # On hole boundary counts as touching boundary (handled by boundary distance); strictly inside hole is outside!
        if point_to_segments_min_dist(pt, seg_a, seg_b) > 1e-12 and point_in_ring_inclusive(pt, hole):
            return False
    return True


def polygon_to_polygon_with_holes_distance(
    poly_q: np.ndarray,
    exterior: np.ndarray,
    holes: tuple[np.ndarray, ...] = (),
) -> float:
    """Exact Euclidean distance between closed polygon poly_q and closed polygon (exterior \\ holes)."""
    q_a = poly_q
    q_b = np.roll(poly_q, -1, axis=0)

    rings = (exterior, *holes)
    # 1) Any vertex of Q inside (exterior \ holes)?
    for v in poly_q:
        if point_in_ring_with_holes(v, exterior, holes):
            return 0.0

    # 2) Any vertex of exterior or holes inside Q?
    for r in rings:
        for v in r:
            if point_in_ring_inclusive(v, poly_q):
                return 0.0

    # 3) Any edge-edge intersection, and minimum vertex-to-segment distance
    min_d = math.inf
    for r in rings:
        r_a = r
        r_b = np.roll(r, -1, axis=0)
        for i in range(len(poly_q)):
            for j in range(len(r)):
                if segments_intersect(q_a[i], q_b[i], r_a[j], r_b[j]):
                    return 0.0
            min_d = min(min_d, point_to_segments_min_dist(poly_q[i], r_a, r_b))
        for j in range(len(r)):
            min_d = min(min_d, point_to_segments_min_dist(r[j], q_a, q_b))
    return min_d


def polygon_strictly_covered_by_region(
    poly_q: np.ndarray,
    parts: tuple[tuple[np.ndarray, tuple[np.ndarray, ...]], ...],
    epsilon_m: float,
) -> tuple[bool, float]:
    """Check whether convex polygon poly_q is strictly inside one of the disjoint region parts with margin > epsilon_m."""
    q_a = poly_q
    q_b = np.roll(poly_q, -1, axis=0)

    for exterior, holes in parts:
        # All vertices of Q must lie inside this part
        if not all(point_in_ring_with_holes(v, exterior, holes) for v in poly_q):
            continue

        # No hole may be enclosed inside Q
        hole_inside_q = False
        for h in holes:
            if any(point_in_ring_inclusive(hv, poly_q) for hv in h):
                hole_inside_q = True
                break
        if hole_inside_q:
            return (False, 0.0)

        # Compute min distance from Q to all boundary rings of this part and verify zero edge crossings
        min_bdist = math.inf
        crossed = False
        for r in (exterior, *holes):
            r_a = r
            r_b = np.roll(r, -1, axis=0)
            for i in range(len(poly_q)):
                for j in range(len(r)):
                    if segments_intersect(q_a[i], q_b[i], r_a[j], r_b[j]):
                        crossed = True
                        break
                if crossed:
                    break
                min_bdist = min(min_bdist, point_to_segments_min_dist(poly_q[i], r_a, r_b))
            if crossed:
                break
            for j in range(len(r)):
                min_bdist = min(min_bdist, point_to_segments_min_dist(r[j], q_a, q_b))

        if crossed:
            return (False, 0.0)
        return (min_bdist > epsilon_m, min_bdist)

    return (False, 0.0)


class PureNumpyReferenceChecker:
    """Zero-Shapely pure-NumPy reference checker for Step 2 10,000-pose cross-validation."""

    def __init__(
        self,
        vehicle_params: VehicleParams,
        drivable_parts: tuple[tuple[np.ndarray, tuple[np.ndarray, ...]], ...],
        other_bay_polygons: tuple[np.ndarray, ...],
        forbidden_parts: tuple[tuple[np.ndarray, tuple[np.ndarray, ...]], ...],
        obstacle_polygons: tuple[np.ndarray, ...],
        epsilon_m: float = 1.0e-6,
    ) -> None:
        self.vehicle_params = vehicle_params
        self.drivable_parts = drivable_parts
        self.other_bay_polygons = other_bay_polygons
        self.forbidden_parts = forbidden_parts
        self.obstacle_polygons = obstacle_polygons
        self.epsilon_m = float(epsilon_m)

    @staticmethod
    def _aabb_min_dist(q_min: np.ndarray, q_max: np.ndarray, p_min: np.ndarray, p_max: np.ndarray) -> float:
        dx = max(0.0, float(p_min[0] - q_max[0]), float(q_min[0] - p_max[0]))
        dy = max(0.0, float(p_min[1] - q_max[1]), float(q_min[1] - p_max[1]))
        return math.hypot(dx, dy)

    def check_state_with_signed_margin(self, state: VehicleState, band_m: float = 1.0e-2) -> tuple[bool, float]:
        """Return (violated, min_unsigned_boundary_distance_m_capped_at_band)."""
        q = body_polygon(state, self.vehicle_params)
        q_min = q.min(axis=0)
        q_max = q.max(axis=0)
        cutoff = max(self.epsilon_m * 100.0, band_m)

        min_dist = math.inf

        # 1) Obstacles
        for ob in self.obstacle_polygons:
            aabb_d = self._aabb_min_dist(q_min, q_max, ob.min(axis=0), ob.max(axis=0))
            if aabb_d <= cutoff:
                d = polygon_to_polygon_with_holes_distance(q, ob)
                min_dist = min(min_dist, d)
                if d <= self.epsilon_m:
                    return (True, d)
            else:
                min_dist = min(min_dist, aabb_d)

        # 2) Non-target bays
        for bp in self.other_bay_polygons:
            aabb_d = self._aabb_min_dist(q_min, q_max, bp.min(axis=0), bp.max(axis=0))
            if aabb_d <= cutoff:
                d = polygon_to_polygon_with_holes_distance(q, bp)
                min_dist = min(min_dist, d)
                if d <= self.epsilon_m:
                    return (True, d)
            else:
                min_dist = min(min_dist, aabb_d)

        # 3) Forbidden zones
        for ext, holes in self.forbidden_parts:
            aabb_d = self._aabb_min_dist(q_min, q_max, ext.min(axis=0), ext.max(axis=0))
            if aabb_d <= cutoff:
                d = polygon_to_polygon_with_holes_distance(q, ext, holes)
                min_dist = min(min_dist, d)
                if d <= self.epsilon_m:
                    return (True, d)
            else:
                min_dist = min(min_dist, aabb_d)

        # 4) Drivable envelope
        covered, bdist = polygon_strictly_covered_by_region(q, self.drivable_parts, self.epsilon_m)
        min_dist = min(min_dist, bdist)
        if not covered:
            return (True, bdist)

        return (False, min_dist)
