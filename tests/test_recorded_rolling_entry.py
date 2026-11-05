"""Actual stationary occupancy; shifted start is explicitly a replay hypothesis."""
import json
import math
from pathlib import Path
import numpy as np
import pytest
from morai_common.safety import VehicleEnvelope
from morai_navigation.guard_speed_preview import GuardPreviewSettings,guard_speed_preview
from morai_navigation.pursuit_geometry import PurePursuitSettings
from morai_navigation.lattice_inspection import InspectionConfig,inspect_candidates
from morai_navigation.lattice_road import LatticeRoad
from morai_navigation.rolling_route_core import RollingRouteSelector
from morai_navigation.turn_connector import TurnSettings

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('backoff',[0.,8.])
def test_recorded_close_scene_preserves_collision_stop_and_replays_earlier_right_entry(backoff):
    scene=json.loads((ROOT/'tests/fixtures/rolling_close_lane_scene.json').read_text())
    cfg=InspectionConfig(**scene['config'])
    rows=json.loads((ROOT/'src/morai_navigation/maps/katri/link_set.json').read_text())
    road=LatticeRoad(rows,scene['links'],cache_static_geometry=True)
    core=RollingRouteSelector(scene['reference'],road,cfg,turn_settings=TurnSettings(enabled=False),
        prefix_braking=(.85,1.),obstacle_follow_gap_m=2.)
    settings=GuardPreviewSettings(planning_deceleration_mps2=1.,near_samples_m=(.5,3.),
        controller_rollout=True,controller_rollout_full_horizon=True)
    pursuit=PurePursuitSettings(wheelbase=cfg.wheelbase,max_steer_rad=math.radians(cfg.max_steer_deg),
        curvature_lookahead=True,minimum_lookahead=1.5,acceleration_mps2=2.,
        steering_rate_per_second=2.,lookahead_base_m=2.,lookahead_time_s=.55,
        maximum_lookahead_m=12.,minimum_lookahead_time_s=1.2,turn_preview_angle=.35)
    envelope=VehicleEnvelope(**{k:getattr(cfg,k) for k in
        ('front','rear','half_width','wheelbase','max_steer_deg','steering_command_limit','continuous_polygon_sweep')})
    core.progress_guard=lambda path,pose,objects,target:guard_speed_preview(
        path['xy'],path['yaw'],pose,objects,envelope,target,.5,settings,
        pursuit_settings=pursuit,commanded_curvature=0.)['speed_limit_mps']
    pose=np.array(scene['pose']);pose[:2]-=backoff*np.array([math.cos(pose[2]),math.sin(pose[2])])
    for index in range(3):
        result=inspect_candidates(pose,scene['objects'],cfg,np.array(scene['reference']),reference_source='GLOBAL_PATH')
        out=core.update(result,pose,scene['objects'],1.+index*.2,index+1)
        if out['path'] is not None:break
    if backoff==0.:
        assert out['path'] is None and out['speed_mps']==0.
        assert result['rolling_planner']['rejection_counts']
    else:
        assert out['path'] is not None and out['path']['offset']<0. and out['speed_mps']>0.
        assert core.validate(out['path'],pose,scene['objects'])==(True,'VALIDATED')
