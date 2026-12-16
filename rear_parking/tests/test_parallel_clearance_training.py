import copy
import numpy as np
import pytest
from parking_rl.env import ParkingEnv
from parking_rl.generalization_env import GeneralizationParkingEnv
from parking_rl.geometry import rectangle
from parking_rl.model import footprint
from parking_rl.parallel_clearance_training import configure


def configured(config):
    c = copy.deepcopy(config)
    c['simulation'].update(maneuver_drivable=True, drivable_margin_m=.12,
                           bounds=[-20, 20, -20, 20], horizon=30.)
    c['layout']['aisle_polygons'] = [rectangle(0, 0, 0, 10., 10., 20.).tolist()]
    c['layout']['bays'] = [dict(id=name, parking_style=style, x=0., y=0., yaw=0.,
        depth=5.2, width=2.6, polygon=rectangle(0, 0, 0, 2.6, 2.6, 2.6).tolist())
        for name, style in [('ordinary', 'rviz_rear'), ('parallel', 'parallel'), ('angled', 'rviz_rear')]]
    c['layout']['obstacles'] = []
    c['generalization_training'] = dict(position_jitter_m=.1, yaw_jitter_deg=1.)
    c['direct_ppo'] = dict(training_starts=[], target_ids=['ordinary', 'parallel', 'angled'])
    c['boundary_clearance_training'] = dict(schema='parking_boundary_clearance_v1',
        target_ids=['angled'], soft_margin_m=.12, penalty_rate=-.25)
    return c


def start(c, index=1, gap=.05):
    return dict(stage=1, bay_index=index, state=dict(x=0.,
        y=10. - c['vehicle']['width']/2 - gap, yaw=0., speed=0., steer=0., gear=1))


def test_only_parallel_clearance_scope_changes_not_mixed_sampling_or_ppo(config):
    c = configured(config); original = copy.deepcopy(c); result = configure(c)
    assert c == original
    assert result['boundary_clearance_training']['target_ids'] == ['angled', 'parallel']
    result['boundary_clearance_training']['target_ids'] = original['boundary_clearance_training']['target_ids']
    assert result == original


@pytest.mark.parametrize('index', [0, 2])
def test_ordinary_and_angled_same_actions_produce_identical_rollouts(config, index):
    c = configured(config); a = GeneralizationParkingEnv(c); b = GeneralizationParkingEnv(configure(c))
    try:
        left = a.reset(seed=123, options=start(c, index, gap=.2))
        right = b.reset(seed=123, options=start(c, index, gap=.2))
        np.testing.assert_array_equal(left[0], right[0]); assert left[1] == right[1]
        for action in ([0., .2], [0., .4], [.02, .2], [0., 0.], [0., -.1], [0., 0.]):
            x = a.step(np.array(action, np.float32)); y = b.step(np.array(action, np.float32))
            np.testing.assert_array_equal(x[0], y[0]); assert x[1:] == y[1:]
            if x[2] or x[3]: break
    finally:
        a.close(); b.close()


def test_parallel_clearance_band_permits_training_but_charges_same_cost(config):
    c = configured(config); e = GeneralizationParkingEnv(configure(c)); legacy = ParkingEnv(configure(c))
    strict = GeneralizationParkingEnv(c)
    try:
        with pytest.raises(ValueError, match='invalid/colliding/outside'):
            strict.reset(options=start(c))
        e.reset(seed=3, options=start(c))
        assert e.drivable.covers(footprint(e.state, e.c), margin=0.)
        assert not e.drivable.covers(footprint(e.state, e.c))
        for _ in range(4):
            _, _, term, trunc, info = e.step(np.array([0., .3], np.float32))
            assert not term and not trunc and info['reward_terms']['boundary_clearance'] < 0
        with pytest.raises(ValueError, match='invalid/colliding/outside'):
            legacy.reset(options=start(c))
    finally:
        e.close(); legacy.close(); strict.close()


def test_parallel_physical_boundary_is_still_hard(config):
    c = configured(config); e = GeneralizationParkingEnv(configure(c)); o = start(c)
    o['state'].update(x=10. - c['vehicle']['front'] - .005, y=0., speed=.5)
    try:
        e.reset(seed=3, options=o)
        _, _, term, trunc, info = e.step(np.array([0., 1.], np.float32))
        assert term and not trunc and info['reason'] == 'out_of_bounds'
        assert footprint(e.state, e.c)[:, 0].max() <= 10.
    finally:
        e.close()


def test_parallel_collision_and_other_bay_remain_forbidden(config):
    c = configured(config); c['simulation']['exclude_other_bays'] = True
    c['layout']['bays'] = [c['layout']['bays'][1], dict(id='neighbor', x=5., y=0., yaw=0.,
        width=2., depth=2., polygon=[[4., -1.], [6., -1.], [6., 1.], [4., 1.]])]
    c['boundary_clearance_training']['target_ids'] = ['parallel']
    c['direct_ppo']['target_ids'] = ['parallel']
    e = GeneralizationParkingEnv(configure(c)); o = start(c, 0); o['state'].update(y=0., speed=.5)
    try:
        e.reset(seed=3, options=o)
        for _ in range(30):
            _, _, term, trunc, info = e.step(np.array([0., 1.], np.float32))
            assert e.drivable.shapely.Polygon(footprint(e.state, e.c)).disjoint(
                e.drivable.shapely.Polygon(c['layout']['bays'][1]['polygon']))
            if term or trunc: break
        assert term and info['reason'] == 'out_of_bounds'
    finally:
        e.close()


def test_parallel_obstacle_collision_still_fails(config):
    c = configured(config); c['layout']['obstacles'] = [dict(x=3.9, y=0., yaw=0., width=1.9, depth=.3)]
    e = GeneralizationParkingEnv(configure(c)); o = start(c); o['state'].update(y=0., speed=.5)
    try:
        e.reset(seed=3, options=o)
        for _ in range(30):
            _, _, term, trunc, info = e.step(np.array([0., 1.], np.float32))
            if term or trunc: break
        assert term and not trunc and info['reason'] == 'collision'
    finally:
        e.close()


def test_no_unrequested_default_reward_or_targets(config):
    c = configured(config); c.pop('boundary_clearance_training')
    with pytest.raises(ValueError, match='explicit clearance rule'): configure(c)
    c = configured(config); c['direct_ppo']['target_ids'] = ['ordinary']
    with pytest.raises(ValueError, match='No selected parallel'): configure(c)
