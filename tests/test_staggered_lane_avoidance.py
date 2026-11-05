"""Do not drive a braking remainder into a second, staggered blocker."""
import json
import math
from pathlib import Path
from dataclasses import replace
import numpy as np
import pytest

from morai_common.collision import trajectory_collides
from morai_common.safety import VehicleEnvelope
from morai_navigation.guard_speed_preview import GuardPreviewSettings, guard_speed_preview
from morai_navigation.pursuit_geometry import PurePursuitSettings
from morai_navigation.lattice_inspection import InspectionConfig, inspect_candidates
from morai_navigation.lattice_core import projection
from morai_navigation.lattice_road import LatticeRoad
from morai_navigation.rolling_route_core import RollingRouteSelector
from morai_navigation.turn_connector import TurnSettings
from morai_navigation.follower_core import Follower
from test_rolling_route_core import scene, obstacle, update
from types import SimpleNamespace
from morai_navigation.lattice_route_planner import LatticeRoutePlanner

ROOT = Path(__file__).resolve().parents[1]


def test_slow_selection_uses_reachable_motion_for_both_progress_projections():
    core, pose = scene(); update(core, pose, [])
    pose[:] = [29.5, -3.25, 0., 0.]
    adapter = SimpleNamespace(rolling_planner_enabled=True, selector=core, cfg=core.cfg)
    LatticeRoutePlanner.inspection_config(adapter, pose, 4.)
    assert adapter.progress == pytest.approx(29.5)
    result = inspect_candidates(pose, [], core.cfg, core.reference,
        progress=adapter.progress, reference_source='GLOBAL_PATH')
    output = core.update(result, pose, [], 4., 2)
    assert output['path'] is not None and core.progress == pytest.approx(29.5)
    assert core.projection_window(pose, 100.) <= 100.


def test_first_pass_prefers_the_lane_without_a_second_staggered_blocker():
    core, pose = scene()
    result, output = update(core, pose, [obstacle(25.), obstacle(55., -3.25, ident=2), obstacle(135., ident=3)])
    assert output['path']['offset'] > 0.
    assert result['rolling_planner']['selected_corridor_free_m'] > 90.


def test_a_distant_next_encounter_cannot_hold_the_car_in_the_occupied_adjacent_lane():
    core, pose = scene()
    pose[:] = [40., -3.25, 0., 3.]
    core.active = core.curve(pose, 40., 28., -3.25, 16.)
    core.phase = 'AVOID'; core.pass_station = 35.
    result, output = update(core, pose, [obstacle(90.)])
    assert result['global_path_safety']['blocked']
    assert output['state'] == 'RETURN_GLOBAL'
    assert not output['path']['rolling_partial']
    assert core.pass_station == 35.


def test_retaining_one_encounter_never_moves_its_pass_gate_to_a_distant_car():
    core, pose = scene()
    pose[:] = [20., -3.25, 0., 2.]
    core.active = core.curve(pose, 20., 28., -3.25, 16.)
    core.phase = 'AVOID'; core.pass_station = 35.
    _, output = update(core, pose, [obstacle(90.)])
    assert output['path']['retained']
    assert core.pass_station == 35.


def test_a_revalidated_braking_prefix_stays_partial_and_cannot_hide_a_complete_join():
    core, pose = scene()
    pose[:] = [40., -3.25, 0., 0.]
    partial = core.curve(pose, 40., 12., -3.25, 16.)
    partial.update(braking_prefix=True, progressive_prefix=True, rolling_partial=True)
    assert core.assess(partial, pose, [], 40.)['rolling_partial']
    core.active = partial; core.phase = 'PROGRESS'; core.pass_station = 35.
    _, output = update(core, pose, [obstacle(90.)])
    assert output['state'] == 'RETURN_GLOBAL'
    assert not output['path']['rolling_partial']
    assert output['path']['rolling_reach'] > 24.


def test_an_occluded_first_car_does_not_disappear_from_the_return_proof():
    core, pose = scene();first = obstacle(25.)
    update(core, pose, [first])
    assert core.avoidance_blockers
    pose[:] = [20., -3.6, 0., 1.]; core.progress = 20.; core.active = None
    _, output = update(core, pose, [obstacle(90., ident=2)])
    assert output['path'] is not None
    assert not trajectory_collides(output['path']['xy'], output['path']['yaw'], [first],
        replace(core.cfg, margin=core.cfg.margin+.75), pose[3])


def recorded_scene(backoff):
    sample = json.loads((ROOT/'tests/fixtures/staggered_lane_blockers.json').read_text())
    cfg = InspectionConfig(**sample['config'])
    rows = json.loads((ROOT/'src/morai_navigation/maps/katri/link_set.json').read_text())
    core = RollingRouteSelector(sample['reference'], LatticeRoad(rows, sample['links'], cache_static_geometry=True),
        cfg, turn_settings=TurnSettings(enabled=False), prefix_braking=(.85, 1.), obstacle_follow_gap_m=2.)
    settings = GuardPreviewSettings(planning_deceleration_mps2=1., near_samples_m=(.5, 3.),
        controller_rollout=True, controller_rollout_full_horizon=True)
    pursuit = PurePursuitSettings(curvature_lookahead=True, minimum_lookahead=1.5, acceleration_mps2=2.,
        steering_rate_per_second=2., lookahead_time_s=.55, maximum_lookahead_m=12.,
        minimum_lookahead_time_s=1.2, turn_preview_angle=.35)
    envelope = VehicleEnvelope(**{key:getattr(cfg,key) for key in (
        'front','rear','half_width','wheelbase','max_steer_deg','steering_command_limit','continuous_polygon_sweep')})
    core.progress_guard = lambda path, pose, objects, target: guard_speed_preview(
        path['xy'], path['yaw'], pose, objects, envelope, target, .5, settings,
        pursuit_settings=pursuit, commanded_curvature=0.)['speed_limit_mps']
    pose = np.array(sample['pose'])
    pose[:2] -= backoff * np.array([math.cos(pose[2]), math.sin(pose[2])])
    return core, pose, sample['objects']


@pytest.mark.parametrize('backoff,expected_transition', [(8., 16.), (12., 24.)])
def test_recorded_staggered_geometry_finds_a_complete_join_before_the_dead_end(backoff, expected_transition):
    # The occupancy is recorded. The earlier pose is explicitly a replay
    # hypothesis, not proof of what the sensors saw during the earlier drive.
    core, pose, objects = recorded_scene(backoff)
    if backoff == 12.:
        station = projection(core.reference, pose)[0]
        nominal = core.assess(core.curve(pose, station, 28., 0., 16.), pose, objects, station)
        assert nominal is None or nominal['rolling_partial']
    _, output = update(core, pose, objects)
    path = output['path']
    assert output['state'] == 'RETURN_GLOBAL' and not path['rolling_partial']
    assert path['transition_m'] == expected_transition and output['speed_mps'] > 0.
    assert core.cfg.max_curvature == .13 and core.cfg.margin == .25
    assert not trajectory_collides(path['xy'], path['yaw'], objects,
        replace(core.cfg, margin=core.cfg.margin+.75), pose[3])


def test_current_recorded_dead_end_and_new_occupied_body_still_cannot_be_driven_through():
    core, pose, objects = recorded_scene(0.)
    _, output = update(core, pose, objects)
    assert output['path'] is None and output['speed_mps'] == 0.
    core, pose, objects = recorded_scene(8.)
    objects.append(dict(id=999, center=np.r_[pose[:2], 1.], size=[4., 20., 2.], yaw=pose[2]))
    _, output = update(core, pose, objects)
    assert output['path'] is None and output['speed_mps'] == 0.


def test_moving_join_can_finish_before_an_invalid_distant_geometry_tail():
    core, pose, objects = recorded_scene(12.); pose[3] = 4.5
    _, output = update(core, pose, objects)
    path = output['path']
    assert output['state'] == 'RETURN_GLOBAL' and path['rolling_maneuver_complete']
    assert path['shape_prefix'] and not path['collision_limited']
    assert path['rolling_partial'] and path['window_limited']
    assert output['speed_mps'] > 0.
    # A collision crop and an unfinished shift never receive that distinction.
    collision = dict(path, collision_limited=True)
    assert not core.maneuver_complete(collision, core.progress)
    unfinished = dict(path, transition_end_station=path['end_station']+10.)
    assert not core.maneuver_complete(unfinished, core.progress)


def test_recorded_map_closed_loop_clears_the_two_staggered_cars():
    # Recorded occupancy with an explicitly hypothesized earlier moving pose.
    core, pose, objects = recorded_scene(12.); pose[3] = 4.5
    steering = 0.
    for step in range(180):
        if step % 4 == 0:
            _, output = update(core, pose, objects)
            assert output['path'] is not None, (step, pose, output)
            path = output['path']
            follower = Follower(np.c_[path['xy'], np.zeros(len(path['xy'])), np.ones(len(path['xy']))],
                50., sign=1., terminal=output['terminal'], curvature_lookahead=True,
                turn_preview_angle=.35, minimum_lookahead=1.5, steering_rate_per_second=2.,
                lookahead_time_s=.55, maximum_lookahead_m=12., minimum_lookahead_time_s=1.2)
            follower.steer = steering
        speed, steering, stopped = follower.command(pose, 1, .05)
        assert not stopped, follower.reason
        target = min(speed/3.6, output['speed_mps'])
        pose[3] += np.clip(target-pose[3], -.05, .05)
        pose[:2] += pose[3]*np.array([math.cos(pose[2]), math.sin(pose[2])])*.05
        pose[2] += pose[3]/2.7*math.tan(steering*math.radians(36.25))*.05
        assert not trajectory_collides(pose[None, :2], pose[None, 2], objects, core.cfg, pose[3])
        if pose[1] > 1400.:break
    assert pose[1] > 1400. and pose[3] > 0.
