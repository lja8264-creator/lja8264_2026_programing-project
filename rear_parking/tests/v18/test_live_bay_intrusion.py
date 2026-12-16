"""Replay two measured angled_03 stops with a synthetic obstacle control."""
from dataclasses import replace
import math
from pathlib import Path
import sys

import pytest
import shapely

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import run_morai_v18_sac as live


@pytest.mark.parametrize("x,y,yaw,steer", [
    (-1.8219, -2.3779, 2.92, -35.52),
    (-1.8217, -2.3793, 2.97, -34.87),
])
def test_monitor_only_relaxes_painted_boundary(x, y, yaw, steer):
    cfg = live.load_v18_config()
    layout = live.ParkingLotLayout.load(cfg)
    vp = live.VehicleParams.from_config(cfg)
    scene = live.TargetBayCollisionScene(layout, "angled_03", vp, epsilon_m=1e-6)
    strict = scene.map_allowed_region
    region = live.bay_intrusion_region(scene, "angled_03")
    assert scene.map_allowed_region is strict
    assert region.difference(strict.buffer(.30)).area < 1e-8
    assert region.intersection(scene.forbidden_union).area < 1e-8
    assert region.intersection(scene.other_bays_union).area > 0
    est = live.OperationalEstimate(x, y, math.radians(yaw), 0., math.radians(steer),
        *scene.target_bay.goal_rear_axle_pose(vp), scene.target_bay.vertices,
        pos_uncertainty_xy_m=(.01,.01), heading_uncertainty_rad=.005)
    monitor = live.PredictiveSafetyMonitor(vp, live.SafetyMonitorConfig(
        enabled=True, safety_margin_m=.015, reaction_delay_s=.04, recover_when_on_boundary=True))
    def brake(state, area):
        return monitor.should_emergency_brake(state, -.9, math.radians(-34.9), -1, area)
    assert brake(est, strict)
    assert not brake(est, region)
    obstacle = shapely.box(x-1.3,y-.3,x-.91,y+.3)
    blocked = replace(est, perceived_obstacle_polygons=(live.np.asarray(obstacle.exterior.coords),))
    assert brake(blocked, region)
