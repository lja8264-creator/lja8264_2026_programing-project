"""2D pygame visualization covering all 16 v1.8 Section 26.2 inspection items."""
from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Any

import numpy as np
import shapely

from parking_v18.controllers.gear_fsm import LowLevelController
from parking_v18.geometry.collision import CollisionVerdict, TargetBayCollisionScene
from parking_v18.perception.observation import SensorRayDebug
from parking_v18.vehicle.kinematics import VehicleParams, VehicleState, body_polygon


class Parking2DRenderer:
    """Offscreen (`rgb_array`) and interactive (`human`) 2D visualizer (disabled during training)."""

    def __init__(
        self,
        width_px: int = 1080,
        height_px: int = 760,
        render_mode: str = "rgb_array",
        view_radius_m: float = 13.0,
    ) -> None:
        if render_mode not in ("rgb_array", "human"):
            raise ValueError(f"Unsupported render_mode={render_mode!r}")
        self.width_px = int(width_px)
        self.height_px = int(height_px)
        self.map_width_px = int(width_px - 320)
        self.render_mode = render_mode
        self.view_radius_m = float(view_radius_m)
        self._pygame = None
        self._surface = None
        self._font = None
        self._font_bold = None
        self.cam_center_override: tuple[float, float] | None = None

    def _ensure_pygame(self) -> None:
        if self._pygame is not None:
            return
        if self.render_mode == "rgb_array" and "SDL_VIDEODRIVER" not in os.environ:
            os.environ["SDL_VIDEODRIVER"] = "dummy"
        import pygame

        pygame.init()
        pygame.font.init()
        self._pygame = pygame
        if self.render_mode == "human":
            self._surface = pygame.display.set_mode((self.width_px, self.height_px))
            pygame.display.set_caption("parking_v18 — 2D Autonomous Reverse Parking")
        else:
            self._surface = pygame.Surface((self.width_px, self.height_px))
        self._font = pygame.font.SysFont("DejaVu Sans Mono", 14)
        self._font_bold = pygame.font.SysFont("DejaVu Sans Mono", 16, bold=True)

    def _world_to_px(
        self,
        xy: np.ndarray | tuple[float, float],
        cam_center: tuple[float, float],
        scale_px_per_m: float,
    ) -> tuple[int, int]:
        px = int(round(0.5 * self.map_width_px + (float(xy[0]) - cam_center[0]) * scale_px_per_m))
        py = int(round(0.5 * self.height_px - (float(xy[1]) - cam_center[1]) * scale_px_per_m))
        return (px, py)

    def render(
        self,
        scene: TargetBayCollisionScene,
        state: VehicleState,
        vehicle_params: VehicleParams,
        controller: LowLevelController,
        ray_debug: SensorRayDebug | None,
        trajectory_xy: list[tuple[float, float]],
        est_success_hold_time_s: float,
        safety_intervened: bool,
        continuous_safety_time_s: float,
        last_verdict: CollisionVerdict | None,
        outcome: str,
        show_center_rays: bool = True,
        show_forbidden_rays: bool = True,
        show_contour_rays: bool = True,
        top_banner: tuple[str, tuple[int, int, int]] | None = None,
        extra_hud_lines: list[tuple[str, tuple[int, int, int], bool]] | None = None,
    ) -> np.ndarray:
        self._ensure_pygame()
        pg = self._pygame
        surf = self._surface
        assert surf is not None

        surf.fill((22, 25, 32))

        gx, gy, gth = scene.target_bay.goal_rear_axle_pose(vehicle_params)
        cam_center = self.cam_center_override or (0.5 * (state.x + gx), 0.5 * (state.y + gy))
        scale = min(self.map_width_px, self.height_px) / (2.0 * self.view_radius_m)

        # 1) Drivable region (aisles U target_bay) & outer wall-less drivable boundaries
        for part in shapely.get_parts(scene.drivable_region):
            if isinstance(part, shapely.Polygon) and not part.is_empty:
                ext_pts = [self._world_to_px(p, cam_center, scale) for p in np.asarray(part.exterior.coords[:-1])]
                if len(ext_pts) >= 3:
                    pg.draw.polygon(surf, (44, 50, 62), ext_pts)
                    pg.draw.polygon(surf, (130, 145, 175), ext_pts, 2)
                for hole in part.interiors:
                    h_pts = [self._world_to_px(p, cam_center, scale) for p in np.asarray(hole.coords[:-1])]
                    if len(h_pts) >= 3:
                        pg.draw.polygon(surf, (22, 25, 32), h_pts)
                        pg.draw.polygon(surf, (190, 90, 90), h_pts, 2)

        # 2) Map forbidden zones
        for _zid, zgeom in scene.forbidden_zones:
            for part in shapely.get_parts(zgeom):
                if isinstance(part, shapely.Polygon) and not part.is_empty:
                    pts = [self._world_to_px(p, cam_center, scale) for p in np.asarray(part.exterior.coords[:-1])]
                    if len(pts) >= 3:
                        pg.draw.polygon(surf, (88, 34, 46), pts)
                        pg.draw.polygon(surf, (210, 70, 90), pts, 2)

        # 3) Non-target forbidden parking bays (52 bays)
        for _bid, bpoly in scene.other_bays:
            pts = [self._world_to_px(p, cam_center, scale) for p in np.asarray(bpoly.exterior.coords[:-1])]
            if len(pts) >= 3:
                pg.draw.polygon(surf, (72, 42, 38), pts)
                pg.draw.polygon(surf, (205, 105, 80), pts, 1)

        # 4) Target parking bay + entrance highlight + goal pose marker
        t_pts = [self._world_to_px(p, cam_center, scale) for p in scene.target_bay.vertices]
        pg.draw.polygon(surf, (32, 88, 56), t_pts)
        pg.draw.polygon(surf, (70, 235, 130), t_pts, 2)
        ent_a, ent_b = scene.target_bay.entrance_segment()
        pg.draw.line(
            surf,
            (130, 255, 200),
            self._world_to_px(ent_a, cam_center, scale),
            self._world_to_px(ent_b, cam_center, scale),
            3,
        )
        g_px = self._world_to_px((gx, gy), cam_center, scale)
        g_tip = self._world_to_px((gx + 0.9 * math.cos(gth), gy + 0.9 * math.sin(gth)), cam_center, scale)
        pg.draw.circle(surf, (90, 250, 150), g_px, 5)
        pg.draw.line(surf, (90, 250, 150), g_px, g_tip, 2)

        # 5) Physical obstacles / walls / parked neighbor vehicles
        for ob in scene.obstacle_specs:
            pts = [self._world_to_px(p, cam_center, scale) for p in ob.vertices]
            fill = (135, 135, 145) if ob.kind == "wall" else ((75, 110, 165) if ob.kind == "parked_vehicle" else (195, 130, 50))
            edge = (220, 220, 230) if ob.kind == "wall" else ((140, 185, 245) if ob.kind == "parked_vehicle" else (250, 185, 85))
            pg.draw.polygon(surf, fill, pts)
            pg.draw.polygon(surf, edge, pts, 2)

        # 6) Sensor rays: center (48), map-forbidden (48), contour (8), and unobserved/partially observed rays
        if ray_debug is not None:
            if show_forbidden_rays:
                for i in range(0, 48, 2):
                    o = ray_debug.center_origins_xy[i]
                    e = o + ray_debug.center_dirs_xy[i] * ray_debug.center_forb_dist_m[i]
                    pg.draw.line(
                        surf,
                        (180, 95, 210),
                        self._world_to_px(o, cam_center, scale),
                        self._world_to_px(e, cam_center, scale),
                        1,
                    )
            if show_center_rays:
                for i in range(48):
                    o = ray_debug.center_origins_xy[i]
                    e = o + ray_debug.center_dirs_xy[i] * ray_debug.center_obs_dist_m[i]
                    is_val = ray_debug.center_obs_valid[i] > 0.5
                    # Unobserved / partially observed rays explicitly rendered in distinct amber-gray!
                    color = (80, 210, 240) if is_val else (155, 140, 75)
                    pg.draw.line(
                        surf,
                        color,
                        self._world_to_px(o, cam_center, scale),
                        self._world_to_px(e, cam_center, scale),
                        1 if is_val else 2,
                    )
            if show_contour_rays:
                for i in range(8):
                    o = ray_debug.contour_origins_xy[i]
                    d_min = min(ray_debug.contour_obs_dist_m[i], ray_debug.contour_forb_dist_m[i])
                    e = o + ray_debug.contour_dirs_xy[i] * d_min
                    is_val = ray_debug.contour_obs_valid[i] > 0.5
                    c_col = (255, 220, 80) if is_val else (160, 120, 160)
                    pg.draw.line(
                        surf,
                        c_col,
                        self._world_to_px(o, cam_center, scale),
                        self._world_to_px(e, cam_center, scale),
                        2,
                    )

        # 7) Vehicle movement trajectory breadcrumb
        if len(trajectory_xy) >= 2:
            t_line = [self._world_to_px(pt, cam_center, scale) for pt in trajectory_xy]
            pg.draw.lines(surf, (110, 200, 255), False, t_line, 2)

        # 8) Full vehicle body Polygon + rear-axle position & heading + front wheel steering bar
        veh_verts = body_polygon(state, vehicle_params)
        veh_px = [self._world_to_px(p, cam_center, scale) for p in veh_verts]
        body_fill = (210, 65, 65) if (last_verdict and last_verdict.violated) else (55, 160, 230)
        pg.draw.polygon(surf, body_fill, veh_px)
        pg.draw.polygon(surf, (240, 250, 255), veh_px, 2)

        axle_px = self._world_to_px((state.x, state.y), cam_center, scale)
        head_px = self._world_to_px(
            (state.x + 1.8 * math.cos(state.theta), state.y + 1.8 * math.sin(state.theta)),
            cam_center,
            scale,
        )
        pg.draw.circle(surf, (255, 255, 255), axle_px, 4)
        pg.draw.line(surf, (255, 255, 255), axle_px, head_px, 2)

        # Front wheel steering angle bar
        fx = state.x + vehicle_params.wheelbase_m * math.cos(state.theta)
        fy = state.y + vehicle_params.wheelbase_m * math.sin(state.theta)
        wheel_ang = state.theta + state.delta
        w0 = self._world_to_px((fx - 0.45 * math.cos(wheel_ang), fy - 0.45 * math.sin(wheel_ang)), cam_center, scale)
        w1 = self._world_to_px((fx + 0.45 * math.cos(wheel_ang), fy + 0.45 * math.sin(wheel_ang)), cam_center, scale)
        pg.draw.line(surf, (255, 230, 90), w0, w1, 4)

        # 9) Collision / intrusion contact marker
        if last_verdict is not None and last_verdict.violated and last_verdict.contact_point_xy is not None:
            c_px = self._world_to_px(last_verdict.contact_point_xy, cam_center, scale)
            pg.draw.circle(surf, (255, 45, 45), c_px, 9, 3)
            pg.draw.line(surf, (255, 45, 45), (c_px[0] - 8, c_px[1] - 8), (c_px[0] + 8, c_px[1] + 8), 3)
            pg.draw.line(surf, (255, 45, 45), (c_px[0] - 8, c_px[1] + 8), (c_px[0] + 8, c_px[1] - 8), 3)

        # 10) Right-side HUD Panel (telemetry, gear/FSM, policy vs applied command, hold timer, Safety Monitor, outcome)
        hud_rect = pg.Rect(self.map_width_px, 0, self.width_px - self.map_width_px, self.height_px)
        pg.draw.rect(surf, (30, 34, 44), hud_rect)
        pg.draw.line(surf, (80, 90, 110), (self.map_width_px, 0), (self.map_width_px, self.height_px), 2)

        pol_av, pol_ad = controller._latest_submitted_command.env_action
        app_v, app_steer = controller.last_applied_command
        gear_str = "D (+1)" if state.engaged_gear == 1 else "R (-1)"
        req_g = controller.requested_gear
        req_str = "D (+1)" if req_g == 1 else ("R (-1)" if req_g == -1 else "STOP (0)")

        lines = [
            ("PARKING v1.8 TELEMETRY", (130, 220, 255), True),
            (f"Target Bay : {scene.target_bay_id} ({scene.target_bay.parking_style})", (225, 230, 240), False),
            (f"Time       : {controller.elapsed_time_s:6.2f} s", (225, 230, 240), False),
            (f"Outcome    : {outcome.upper()}", (95, 245, 145) if outcome == "success" else ((255, 95, 95) if outcome not in ("running", "none") else (225, 230, 240)), True),
            ("", (0, 0, 0), False),
            ("[VEHICLE & GEAR FSM]", (160, 200, 255), True),
            (f"Pose (x,y) : ({state.x:6.2f}, {state.y:6.2f}) m", (220, 225, 235), False),
            (f"Heading    : {math.degrees(state.theta):6.1f} deg", (220, 225, 235), False),
            (f"Actual v   : {state.v:+6.3f} m/s", (220, 225, 235), False),
            (f"Actual st  : {math.degrees(state.delta):+6.1f} deg", (220, 225, 235), False),
            (f"Engaged    : {gear_str}", (255, 230, 120), False),
            (f"Requested  : {req_str}", (220, 225, 235), False),
            (f"FSM State  : {controller.fsm_state.name}", (255, 210, 130), False),
            (f"CompletedH : {controller.completed_hold}", (120, 245, 175) if controller.completed_hold else (180, 185, 195), False),
            ("", (0, 0, 0), False),
            ("[POLICY vs APPLIED CMD]", (160, 200, 255), True),
            (f"Policy a   : ({pol_av:+5.2f}, {pol_ad:+5.2f})", (220, 225, 235), False),
            (f"Applied v  : {app_v:+6.3f} m/s", (220, 225, 235), False),
            (f"Applied st : {math.degrees(app_steer):+6.1f} deg", (220, 225, 235), False),
            ("", (0, 0, 0), False),
            ("[HOLD & SAFETY MONITOR]", (160, 200, 255), True),
            (f"Est Hold   : {est_success_hold_time_s:5.2f} / 0.50 s", (110, 245, 160), False),
            (
                f"Safety Mon : {'E-BRAKE ACTIVE' if (safety_intervened or controller.emergency_brake) else 'CLEAR'}",
                (255, 85, 85) if (safety_intervened or controller.emergency_brake) else (120, 230, 150),
                True,
            ),
            (f"Safety Dur : {continuous_safety_time_s:5.2f} s", (220, 225, 235), False),
        ]
        if last_verdict is not None and last_verdict.violated:
            lines.extend(
                [
                    ("", (0, 0, 0), False),
                    ("[VIOLATION DETAIL]", (255, 110, 110), True),
                    (f"Type : {last_verdict.violation_type.value}", (255, 150, 150), False),
                    (f"ID   : {last_verdict.entity_id}", (255, 150, 150), False),
                ]
            )

        if top_banner is not None:
            b_txt, b_col = top_banner
            b_surf = self._font_bold.render(b_txt, True, b_col)
            pad_rect = pg.Rect(12, 12, b_surf.get_width() + 20, b_surf.get_height() + 12)
            pg.draw.rect(surf, (18, 22, 30), pad_rect, border_radius=6)
            pg.draw.rect(surf, b_col, pad_rect, width=2, border_radius=6)
            surf.blit(b_surf, (22, 18))

        if extra_hud_lines:
            lines.append(("", (0, 0, 0), False))
            lines.extend(extra_hud_lines)

        y_cursor = 14
        line_step = 19 if extra_hud_lines else 23
        for txt, col, bold in lines:
            if txt and y_cursor < self.height_px - 18:
                fnt = self._font_bold if bold else self._font
                rendered = fnt.render(txt, True, col)
                surf.blit(rendered, (self.map_width_px + 14, y_cursor))
            y_cursor += line_step

        if self.render_mode == "human":
            pg.display.flip()

        # pygame surfarray is (W, H, 3); transpose to standard (H, W, 3) uint8 RGB image!
        arr_whc = pg.surfarray.array3d(surf)
        return np.transpose(arr_whc, (1, 0, 2)).copy()

    def save_png(self, rgb_array: np.ndarray, path: str | Path) -> Path:
        self._ensure_pygame()
        pg = self._pygame
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        surf = pg.surfarray.make_surface(np.transpose(rgb_array, (1, 0, 2)))
        pg.image.save(surf, str(out))
        return out

    def close(self) -> None:
        if self._pygame is not None:
            self._pygame.quit()
            self._pygame = None
            self._surface = None
