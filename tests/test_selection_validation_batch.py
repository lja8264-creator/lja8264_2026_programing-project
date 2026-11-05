"""Repeated work is shared within one scene; new scenes remain authoritative."""
from contextlib import contextmanager
from dataclasses import replace
import numpy as np
import pytest

from morai_navigation.lattice_inspection import InspectionConfig, inspect_candidates
from morai_navigation.rolling_route_core import RollingRouteSelector
from morai_navigation.turn_connector import TurnSettings
from morai_common.collision import trajectory_collides


class Road:
    def contains(self, points, yaw):
        return bool(np.all(np.abs(points[..., 1]) < 7.))


def scene(objects=()):
    reference = np.c_[np.arange(0., 180.25, .25), np.zeros(721)]
    core = RollingRouteSelector(reference, Road(), InspectionConfig(),
        turn_settings=TurnSettings(enabled=False), obstacle_follow_gap_m=2.)
    pose = np.zeros(4)
    return core, pose, core.global_window(0., 28.), list(objects)


def obstacle(x=25., y=0.):
    return dict(id=1, center=np.array([x, y, 1.]), size=np.array([4., 1.8, 2.]),
                yaw=0., velocity=np.zeros(2))


def test_repeated_identical_paths_and_current_body_are_checked_once():
    core, pose, path, objects = scene()
    with core.validation_batch(pose, objects) as frozen:
        assert core.validate(path, pose, frozen) == (True, 'VALIDATED')
        assert core.validate(dict(path), pose, frozen) == (True, 'VALIDATED')
        other = dict(path, xy=path['xy'][:40], yaw=path['yaw'][:40])
        assert core.validate(other, pose, frozen) == (True, 'VALIDATED')
    work = core.last_validation_batch
    assert work['path_requests'] == 3 and work['path_checks'] == 2
    assert work['path_cache_hits'] == 1
    assert work['current_collision_checks'] == work['current_road_checks'] == 1
    assert core._validation_batch is None


def test_source_mutation_cannot_change_a_frozen_scene_but_next_scene_sees_it():
    item = obstacle(y=6.)
    core, pose, path, objects = scene([item])
    with core.validation_batch(pose, objects) as frozen:
        assert core.validate(path, pose, frozen)[0]
        item['center'][:] = [0., 0., 1.]
        assert core.validate(path, pose, frozen)[0]
        with pytest.raises(ValueError):frozen[0]['center'][0] = 8.
        with pytest.raises(TypeError):frozen[0]['yaw'] = 1.
        assert core.validate(path, pose, objects)[1] == 'CURRENT_BODY_OCCUPIED'
    with core.validation_batch(pose, objects) as frozen:
        assert core.validate(path, pose, frozen)[1] == 'CURRENT_BODY_OCCUPIED'
    # Final adapter/executor checks run outside the batch, against fresh input.
    assert core.validate(path, pose, objects)[1] == 'CURRENT_BODY_OCCUPIED'


def test_edited_geometry_or_pose_does_not_reuse_permission():
    core, pose, path, objects = scene()
    with core.validation_batch(pose, objects) as frozen:
        assert core.validate(path, pose, frozen)[0]
        path['xy'][:, 1] += 1.
        assert not core.validate(path, pose, frozen)[0]
        path['xy'][:, 1] -= 1.
        shifted = pose.copy(); shifted[1] = 1.
        assert core.validate(path, shifted, frozen)[1] == 'ENTRY_MISMATCH'


@pytest.mark.parametrize('change', ['road', 'policy', 'path_flag'])
def test_changed_road_policy_or_sweep_flag_forces_new_checks(change):
    core, pose, path, objects = scene([obstacle(y=2.7)])
    with core.validation_batch(pose, objects) as frozen:
        assert core.validate(path, pose, frozen)[0]
        if change == 'road':
            class Closed:
                def contains(self, points, yaw):return False
            core.road = Closed()
            expected = 'OUTSIDE_MAPPED_ROAD'
        elif change == 'policy':
            core.cfg = replace(core.cfg, margin=1.)
            expected = 'FULL_BODY_COLLISION'
        else:
            path['swept_rejoin'] = True
            expected = 'REJOIN_TRACKING_MARGIN'
        assert core.validate(path, pose, frozen)[1] == expected


def test_static_target_speed_shares_geometry_but_margin_never_does():
    core, pose, path, objects = scene([obstacle(y=2.7)])
    with core.validation_batch(pose, objects) as frozen:
        assert not core.trajectory_collision(path['xy'], path['yaw'], frozen, core.cfg, 0.)
        assert not core.trajectory_collision(path['xy'], path['yaw'], frozen,
            replace(core.cfg, cruise_mps=1.), 4.)
        assert core.trajectory_collision(path['xy'], path['yaw'], frozen,
            replace(core.cfg, margin=1.), 4.)
    assert core.last_validation_batch['trajectory_checks'] == 2
    assert core.last_validation_batch['trajectory_cache_hits'] == 1


@pytest.mark.parametrize('motion', ['velocity', 'velocity_uncertainty', 'turn_rate'])
def test_motion_checks_keep_actual_speed_target_speed_and_uncertainty(motion):
    item = obstacle(x=10., y=-8.)
    item[motion] = np.array([0., 2.]) if motion == 'velocity' else .1
    core, pose, path, objects = scene([item])
    with core.validation_batch(pose, objects) as frozen:
        for speed in (0., 2.):
            for target in (1., 8.):
                for fixed in (False, True):
                    cfg = replace(core.cfg, cruise_mps=target, fixed_cruise_speed=fixed)
                    expected = trajectory_collides(path['xy'], path['yaw'], objects, cfg, speed)
                    assert core.trajectory_collision(path['xy'], path['yaw'], frozen, cfg, speed) == expected
                    assert core.trajectory_collision(path['xy'], path['yaw'], frozen, cfg, speed) == expected
    assert core.last_validation_batch['trajectory_checks'] == 8
    assert core.last_validation_batch['trajectory_cache_hits'] == 8


@pytest.mark.parametrize('objects', [[], [obstacle(y=5.)], [obstacle()],
                                    [dict(obstacle(y=-8.), velocity=np.array([0., 2.]))]])
def test_cached_selection_matches_uncached_state_path_and_speed(objects):
    core, pose, _, _ = scene()
    baseline, _, _, _ = scene()
    @contextmanager
    def uncached(pose, objects):
        try:yield objects
        finally:baseline.last_validation_batch = {}
    baseline.validation_batch = uncached
    def select(owner):
        result = inspect_candidates(pose, objects, owner.cfg, owner.reference,
                                    reference_source='GLOBAL_PATH')
        return owner.update(result, pose, objects, 1., 1)
    actual, expected = select(core), select(baseline)
    assert actual['state'] == expected['state']
    assert actual['speed_mps'] == expected['speed_mps']
    assert (actual['path'] is None) == (expected['path'] is None)
    if actual['path'] is not None:
        np.testing.assert_array_equal(actual['path']['xy'], expected['path']['xy'])
        np.testing.assert_array_equal(actual['path']['yaw'], expected['path']['yaw'])


def test_cleared_forward_corridor_resumes_in_one_cycle_without_side_search():
    core, pose, _, _ = scene()
    def select(objects, now):
        result = inspect_candidates(pose, objects, core.cfg, core.reference,
                                    reference_source='GLOBAL_PATH')
        output = core.update(result, pose, objects, now, int(now * 10))
        return result, output
    _, stopped = select([dict(obstacle(x=0.), size=np.array([4., 40., 2.]))], 1.)
    assert stopped['path'] is None
    result, resumed = select([], 1.1)
    assert resumed['state'] == 'FOLLOW_GLOBAL' and resumed['speed_mps'] > 0.
    assert result['rolling_planner']['candidate_count'] == 0
    assert len(result['paths']) == 7
    assert sum(p['state'] == 'BLUE' for p in result['paths']) == 1
