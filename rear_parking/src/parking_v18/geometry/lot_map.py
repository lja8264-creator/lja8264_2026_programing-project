"""Parking lot map data structures, bay geometry, and left-right mirror transform (v1.8 Sections 5.3, 7.1, 11)."""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from parking_v18.config import DEFAULT_CONFIG_PATH
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, body_polygon, wrap_angle


def _ensure_ccw_2d(points: np.ndarray | list[list[float]]) -> np.ndarray:
    arr = np.asarray(points, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 2:
        raise ValueError(f"Expected (N, 2) polygon vertices, got shape {arr.shape}")
    if len(arr) >= 2 and np.allclose(arr[0], arr[-1], atol=1e-12):
        arr = arr[:-1]
    if len(arr) < 3:
        raise ValueError(f"Polygon requires >= 3 vertices, got {len(arr)}")
    signed_area2 = float(
        np.sum(arr[:, 0] * np.roll(arr[:, 1], -1) - arr[:, 1] * np.roll(arr[:, 0], -1))
    )
    if abs(signed_area2) <= 1e-12:
        raise ValueError("Degenerate zero-area polygon")
    return arr if signed_area2 > 0.0 else arr[::-1].copy()


@dataclass(frozen=True)
class ObstacleSpec:
    """Physical obstacle, wall, or parked neighbor vehicle polygon."""

    id: str
    kind: str  # "obstacle" | "wall" | "parked_vehicle"
    vertices: np.ndarray

    def __post_init__(self) -> None:
        if self.kind not in ("obstacle", "wall", "parked_vehicle"):
            raise ValueError(f"Unknown obstacle kind: {self.kind!r}")
        object.__setattr__(self, "vertices", _ensure_ccw_2d(self.vertices))

    def mirror_y(self) -> "ObstacleSpec":
        mirrored = self.vertices.copy()
        mirrored[:, 1] *= -1.0
        return ObstacleSpec(id=self.id, kind=self.kind, vertices=mirrored[::-1])


@dataclass(frozen=True)
class ForbiddenZone:
    """Map-level no-entry zone (supports single Polygon or MultiPolygon rings)."""

    id: str
    rings: tuple[tuple[np.ndarray, tuple[np.ndarray, ...]], ...]

    @classmethod
    def from_geojson_geometry(cls, zone_id: str, geometry: dict[str, Any]) -> "ForbiddenZone":
        gtype = geometry["type"]
        coords = geometry["coordinates"]
        parsed_rings: list[tuple[np.ndarray, tuple[np.ndarray, ...]]] = []
        if gtype == "Polygon":
            ext = _ensure_ccw_2d(coords[0])
            holes = tuple(_ensure_ccw_2d(h) for h in coords[1:])
            parsed_rings.append((ext, holes))
        elif gtype == "MultiPolygon":
            for poly_coords in coords:
                ext = _ensure_ccw_2d(poly_coords[0])
                holes = tuple(_ensure_ccw_2d(h) for h in poly_coords[1:])
                parsed_rings.append((ext, holes))
        else:
            raise ValueError(f"Unsupported forbidden zone geometry type: {gtype!r}")
        return cls(id=zone_id, rings=tuple(parsed_rings))

    @classmethod
    def from_polygon(cls, zone_id: str, vertices: np.ndarray | list[list[float]]) -> "ForbiddenZone":
        return cls(id=zone_id, rings=((_ensure_ccw_2d(vertices), ()),))

    def mirror_y(self) -> "ForbiddenZone":
        mirrored_rings: list[tuple[np.ndarray, tuple[np.ndarray, ...]]] = []
        for ext, holes in self.rings:
            m_ext = ext.copy()
            m_ext[:, 1] *= -1.0
            m_holes = []
            for h in holes:
                mh = h.copy()
                mh[:, 1] *= -1.0
                m_holes.append(mh[::-1].copy())
            mirrored_rings.append((m_ext[::-1].copy(), tuple(m_holes)))
        return ForbiddenZone(id=self.id, rings=tuple(mirrored_rings))


@dataclass(frozen=True)
class ParkingBay:
    """Parking bay polygon defined along paint-line centerlines (v1.8 Section 7.1 & 11)."""

    id: str
    center_x: float
    center_y: float
    yaw: float
    width_m: float
    depth_m: float
    vertices: np.ndarray
    parking_style: str = "perpendicular"  # "perpendicular" | "angled" | "parallel"
    entrance_edge: int | None = None
    aisle_heading: float | None = None
    catalog_state: str = "selectable"
    catalog_reason: str = ""
    boundary_line_width_m: float = 0.09

    def __post_init__(self) -> None:
        object.__setattr__(self, "vertices", _ensure_ccw_2d(self.vertices))

    @property
    def is_selectable_rear_target(self) -> bool:
        return self.catalog_state == "selectable" and self.parking_style in ("perpendicular", "angled")

    def goal_rear_axle_pose(self, vehicle_params: VehicleParams) -> tuple[float, float, float]:
        """Compute target rear-axle pose (x, y, theta) centering the full vehicle body in the bay."""
        center_offset_m = 0.5 * (vehicle_params.front_from_rear_axle_m - vehicle_params.rear_overhang_m)
        gx = self.center_x - math.cos(self.yaw) * center_offset_m
        gy = self.center_y - math.sin(self.yaw) * center_offset_m
        return (gx, gy, wrap_angle(self.yaw))

    def goal_vehicle_state(self, vehicle_params: VehicleParams) -> VehicleState:
        gx, gy, gtheta = self.goal_rear_axle_pose(vehicle_params)
        return VehicleState(x=gx, y=gy, theta=gtheta, v=0.0, delta=0.0, engaged_gear=-1)

    def entrance_segment(self) -> tuple[np.ndarray, np.ndarray]:
        if self.entrance_edge is not None and 0 <= self.entrance_edge < len(self.vertices):
            i0 = int(self.entrance_edge)
            i1 = (i0 + 1) % len(self.vertices)
            return self.vertices[i0].copy(), self.vertices[i1].copy()
        # Fallback: edge whose midpoint is furthest in +yaw (front/entrance) direction
        heading_vec = np.array([math.cos(self.yaw), math.sin(self.yaw)], dtype=np.float64)
        center = np.array([self.center_x, self.center_y], dtype=np.float64)
        best_idx = 0
        best_proj = -math.inf
        for idx in range(len(self.vertices)):
            mid = 0.5 * (self.vertices[idx] + self.vertices[(idx + 1) % len(self.vertices)])
            proj = float(np.dot(mid - center, heading_vec))
            if proj > best_proj:
                best_proj = proj
                best_idx = idx
        return self.vertices[best_idx].copy(), self.vertices[(best_idx + 1) % len(self.vertices)].copy()

    def spawn_parked_vehicle(
        self,
        vehicle_params: VehicleParams,
        obstacle_id: str | None = None,
        longitudinal_offset_m: float = 0.0,
        lateral_offset_m: float = 0.0,
        yaw_offset_rad: float = 0.0,
    ) -> ObstacleSpec:
        """Create a parked vehicle obstacle inside this bay."""
        gx, gy, gtheta = self.goal_rear_axle_pose(vehicle_params)
        c, s = math.cos(gtheta), math.sin(gtheta)
        px = gx + c * longitudinal_offset_m - s * lateral_offset_m
        py = gy + s * longitudinal_offset_m + c * lateral_offset_m
        st = VehicleState(x=px, y=py, theta=wrap_angle(gtheta + yaw_offset_rad), engaged_gear=-1)
        oid = obstacle_id or f"parked_{self.id}"
        return ObstacleSpec(id=oid, kind="parked_vehicle", vertices=body_polygon(st, vehicle_params))

    def mirror_y(self) -> "ParkingBay":
        m_verts = self.vertices.copy()
        m_verts[:, 1] *= -1.0
        m_verts = m_verts[::-1].copy()
        new_entrance: int | None = None
        if self.entrance_edge is not None:
            n = len(self.vertices)
            # Reversing vertices [v0, v1, ..., v_{n-1}] -> [v_{n-1}, ..., v0] maps edge (i, i+1) to (n-2-i) mod n
            new_entrance = (n - 2 - int(self.entrance_edge)) % n
        m_aisle_heading = wrap_angle(-self.aisle_heading) if self.aisle_heading is not None else None
        return ParkingBay(
            id=self.id,
            center_x=self.center_x,
            center_y=-self.center_y,
            yaw=wrap_angle(-self.yaw),
            width_m=self.width_m,
            depth_m=self.depth_m,
            vertices=m_verts,
            parking_style=self.parking_style,
            entrance_edge=new_entrance,
            aisle_heading=m_aisle_heading,
            catalog_state=self.catalog_state,
            catalog_reason=self.catalog_reason,
            boundary_line_width_m=self.boundary_line_width_m,
        )


@dataclass(frozen=True)
class ParkingLotLayout:
    """Complete 2D parking lot geometry (bays, aisles, forbidden regions, static obstacles)."""

    bays: tuple[ParkingBay, ...]
    aisle_polygons: tuple[np.ndarray, ...]
    forbidden_zones: tuple[ForbiddenZone, ...] = ()
    obstacles: tuple[ObstacleSpec, ...] = ()
    meta: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        cleaned_aisles = tuple(_ensure_ccw_2d(p) for p in self.aisle_polygons)
        object.__setattr__(self, "aisle_polygons", cleaned_aisles)

    @property
    def bay_map(self) -> dict[str, ParkingBay]:
        return {b.id: b for b in self.bays}

    def get_bay(self, bay_id: str) -> ParkingBay:
        for b in self.bays:
            if b.id == bay_id:
                return b
        raise KeyError(f"Unknown bay_id: {bay_id!r}")

    def selectable_rear_bays(self) -> list[ParkingBay]:
        return [b for b in self.bays if b.is_selectable_rear_target]

    def mirror_y(self) -> "ParkingLotLayout":
        """Reflect entire parking lot across the X-axis: (x, y, theta) -> (x, -y, -theta) (Section 5.3)."""
        m_bays = tuple(b.mirror_y() for b in self.bays)
        m_aisles = []
        for poly in self.aisle_polygons:
            mp = poly.copy()
            mp[:, 1] *= -1.0
            m_aisles.append(mp[::-1].copy())
        m_forb = tuple(fz.mirror_y() for fz in self.forbidden_zones)
        m_obs = tuple(ob.mirror_y() for ob in self.obstacles)
        m_meta = dict(self.meta, mirrored_y=not bool(self.meta.get("mirrored_y", False)))
        return ParkingLotLayout(
            bays=m_bays,
            aisle_polygons=tuple(m_aisles),
            forbidden_zones=m_forb,
            obstacles=m_obs,
            meta=m_meta,
        )

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "ParkingLotLayout":
        bays: list[ParkingBay] = []
        for raw_b in data["bays"]:
            raw_verts = np.asarray(raw_b["polygon"], dtype=np.float64)
            ccw_verts = _ensure_ccw_2d(raw_verts)
            ee = raw_b.get("entrance_edge")
            if ee is not None:
                # Preserve exact entrance segment vertices even if vertex winding was flipped to CCW
                p0 = raw_verts[int(ee)]
                p1 = raw_verts[(int(ee) + 1) % len(raw_verts)]
                matched_edge = None
                for idx in range(len(ccw_verts)):
                    q0 = ccw_verts[idx]
                    q1 = ccw_verts[(idx + 1) % len(ccw_verts)]
                    if (np.allclose(p0, q0, atol=1e-9) and np.allclose(p1, q1, atol=1e-9)) or (
                        np.allclose(p0, q1, atol=1e-9) and np.allclose(p1, q0, atol=1e-9)
                    ):
                        matched_edge = idx
                        break
                ee = matched_edge
            bays.append(
                ParkingBay(
                    id=str(raw_b["id"]),
                    center_x=float(raw_b["x"]),
                    center_y=float(raw_b["y"]),
                    yaw=float(raw_b["yaw"]),
                    width_m=float(raw_b["width"]),
                    depth_m=float(raw_b["depth"]),
                    vertices=ccw_verts,
                    parking_style=str(raw_b.get("parking_style") or "perpendicular"),
                    entrance_edge=ee,
                    aisle_heading=(
                        float(raw_b["aisle_heading"]) if raw_b.get("aisle_heading") is not None else None
                    ),
                    catalog_state=str(raw_b.get("catalog_state", "selectable")),
                    catalog_reason=str(raw_b.get("catalog_reason", "")),
                    boundary_line_width_m=float(raw_b.get("boundary_line_width", 0.09)),
                )
            )

        aisles = tuple(_ensure_ccw_2d(p) for p in data["aisle_polygons"])
        forb_zones = tuple(
            ForbiddenZone.from_geojson_geometry(str(item["id"]), item["geometry"])
            for item in data.get("forbidden_regions", [])
        )
        obs_list: list[ObstacleSpec] = []
        for idx, ob in enumerate(data.get("obstacles", [])):
            oid = str(ob.get("id", f"obs_{idx}"))
            okind = str(ob.get("kind", "obstacle"))
            if "polygon" in ob:
                verts = _ensure_ccw_2d(ob["polygon"])
            else:
                cx, cy, oyaw = float(ob["x"]), float(ob["y"]), float(ob.get("yaw", 0.0))
                hd, hw = 0.5 * float(ob["depth"]), 0.5 * float(ob["width"])
                c, s = math.cos(oyaw), math.sin(oyaw)
                local = np.array([[hd, hw], [-hd, hw], [-hd, -hw], [hd, -hw]], dtype=np.float64)
                verts = local @ np.array([[c, s], [-s, c]], dtype=np.float64) + np.array([cx, cy])
            obs_list.append(ObstacleSpec(id=oid, kind=okind, vertices=verts))

        return cls(
            bays=tuple(bays),
            aisle_polygons=aisles,
            forbidden_zones=forb_zones,
            obstacles=tuple(obs_list),
            meta=dict(data.get("meta", {})),
        )

    @classmethod
    def load(cls, path_or_cfg: str | Path | dict[str, Any] | None = None) -> "ParkingLotLayout":
        if isinstance(path_or_cfg, dict) and "bays" in path_or_cfg:
            return cls.from_dict(path_or_cfg)
        if isinstance(path_or_cfg, dict) and "geometry" in path_or_cfg:
            rel = path_or_cfg["geometry"].get("layout_path", "morai_lot_main.json")
            target = DEFAULT_CONFIG_PATH.parent / rel
        elif path_or_cfg is None:
            target = DEFAULT_CONFIG_PATH.parent / "morai_lot_main.json"
        else:
            target = Path(path_or_cfg)
        return cls.from_dict(json.loads(target.read_text(encoding="utf-8")))


def make_three_bay_test_lot(
    bay_width_m: float = 2.50,
    bay_depth_m: float = 5.00,
    aisle_width_m: float = 6.00,
    aisle_half_length_m: float = 10.00,
    extra_obstacles: tuple[ObstacleSpec, ...] = (),
    forbidden_zones: tuple[ForbiddenZone, ...] = (),
) -> ParkingLotLayout:
    """Create an exact analytical 3-bay perpendicular test lot sharing paint centerlines.

    Bays lie along y in [-bay_depth_m, 0.0] opening into aisle y in [0.0, aisle_width_m] (yaw = +pi/2):
      - bay_left:   x in [-1.5*W, -0.5*W]
      - bay_center: x in [-0.5*W, +0.5*W]  (shares x = -0.5*W with bay_left and x = +0.5*W with bay_right!)
      - bay_right:  x in [+0.5*W, +1.5*W]
    """
    hw = 0.5 * bay_width_m
    bays = []
    specs = [
        ("bay_left", -bay_width_m),
        ("bay_center", 0.0),
        ("bay_right", bay_width_m),
    ]
    for bid, cx in specs:
        verts = np.array(
            [
                [cx - hw, 0.0],
                [cx - hw, -bay_depth_m],
                [cx + hw, -bay_depth_m],
                [cx + hw, 0.0],
            ],
            dtype=np.float64,
        )
        bays.append(
            ParkingBay(
                id=bid,
                center_x=cx,
                center_y=-0.5 * bay_depth_m,
                yaw=0.5 * math.pi,
                width_m=bay_width_m,
                depth_m=bay_depth_m,
                vertices=verts,
                parking_style="perpendicular",
                entrance_edge=3,
            )
        )
    aisle = np.array(
        [
            [-aisle_half_length_m, 0.0],
            [aisle_half_length_m, 0.0],
            [aisle_half_length_m, aisle_width_m],
            [-aisle_half_length_m, aisle_width_m],
        ],
        dtype=np.float64,
    )
    return ParkingLotLayout(
        bays=tuple(bays),
        aisle_polygons=(aisle,),
        forbidden_zones=forbidden_zones,
        obstacles=extra_obstacles,
        meta={"synthetic_test_lot": True},
    )
