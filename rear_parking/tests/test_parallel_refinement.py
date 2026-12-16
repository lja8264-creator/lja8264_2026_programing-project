import copy
import numpy as np
import pytest
from parking_rl.generalization_env import GeneralizationParkingEnv
from parking_rl.env import ParkingEnv
from parking_rl.hybrid_expert import restore_state
from parking_rl.parallel_refinement import exact_snapshot, validate_labels, compare, execute, terminal_command
from parking_rl.geometry import rectangle, rotation


def test_exact_recovery_snapshot_includes_idle_cost_and_rng(config):
    c = copy.deepcopy(config); c['generalization_training'] = dict(position_jitter_m=.1, yaw_jitter_deg=2.)
    c['direct_ppo'] = dict(training_starts=[])
    a = GeneralizationParkingEnv(c); b = GeneralizationParkingEnv(c)
    try:
        base = ParkingEnv(c)
        try:
            base.reset(seed=3, options=dict(stage=1, bay_index=0))
            initial = dict(stage=1, bay_index=0, state=base.state.to_dict())
        finally: base.close()
        a.reset(seed=3, options=initial)
        a.step(np.zeros(2, np.float32)); snapshot = exact_snapshot(a)
        assert 'idle_seconds' in snapshot['values'] and '_np_random' in snapshot['values']
        b.reset(seed=8, options=dict(stage=1, bay_index=0, state=a.initial_state))
        restore_state(b, snapshot)
        np.testing.assert_array_equal(a.observation(), b.observation())
        assert a.idle_seconds == b.idle_seconds
        assert a.np_random.bit_generator.state == b.np_random.bit_generator.state
        x = a.step(np.zeros(2, np.float32)); y = b.step(np.zeros(2, np.float32))
        np.testing.assert_array_equal(x[0], y[0]); assert x[1:] == y[1:]
    finally: a.close(); b.close()


def labels(config):
    c = copy.deepcopy(config)
    c['layout']['bays'] = [dict(id=name, parking_style='parallel') for name in ('p1', 'p2')]
    episodes = []
    for split, x in [('train', 1.), ('dev', 2.)]:
        for index, target in enumerate(('p1', 'p2')):
            episodes.append(dict(split=split, target_id=target, accepted=True, reason='success',
                line_crossings=0, planner_only_success=False, scope='whole_maneuver',
                options=dict(bay_index=index, state=dict(x=x, y=0., yaw=0., gear=-1))))
    return c, dict(episodes=episodes)


def test_parallel_label_gate_requires_completed_full_train_and_dev(config):
    c, data = labels(config); assert validate_labels(c, data) == dict(train=['p1', 'p2'], dev=['p1', 'p2'])
    data['episodes'][0]['scope'] = 'partial'
    with pytest.raises(ValueError, match='whole-maneuver'): validate_labels(c, data)


@pytest.mark.parametrize('key,value', [('accepted', False), ('reason', 'policy_stall'),
    ('line_crossings', 1), ('planner_only_success', True), ('target_id', 'ordinary')])
def test_failed_partial_or_ordinary_claims_cannot_enter_supervision(config, key, value):
    c, data = labels(config); data['episodes'][0][key] = value
    with pytest.raises(ValueError, match='completed parallel'): validate_labels(c, data)


def report(full=0., entry=0., finish=.05, ordinary=.3, collision=0.):
    return dict(task_groups={k: dict(clean_success_rate=v) for k, v in
        [('parallel_full', full), ('parallel_entry', entry), ('parallel_finish', finish)]},
        targets=dict(angled_01=dict(clean_success_rate=ordinary), bay_26=dict(clean_success_rate=full)),
        aggregate=dict(collision_rate=collision))


def test_comparison_needs_full_success_and_protects_ordinary_and_safety():
    baseline = report()
    assert not compare(baseline, report())['passed']
    assert compare(baseline, report(full=.01))['passed']
    assert not compare(baseline, report(full=.01, ordinary=.29))['passed']
    assert not compare(baseline, report(full=.01, finish=.04))['passed']
    assert not compare(baseline, report(full=.01, collision=.01))['passed']


def test_near_goal_expert_does_not_stop_with_a_bumper_outside_the_bay(config):
    c = copy.deepcopy(config)
    c['layout']['bays'] = [dict(id='parallel_test', parking_style='parallel', x=0., y=0., yaw=0.,
        depth=6.07, width=2.32, polygon=rectangle(0., 0., 0., 3.035, 3.035, 2.32).tolist())]
    c['layout']['paint_lines'] = []; c['layout']['obstacles'] = []
    c['layout']['aisle_polygons'] = [rectangle(0., 0., 0., 10., 10., 20.).tolist()]
    c['simulation'].update(maneuver_drivable=True, drivable_margin_m=.12, bounds=[-20, 20, -20, 20])
    c['boundary_clearance_training'] = dict(schema='parking_boundary_clearance_v1', target_ids=['parallel_test'],
        soft_margin_m=.12, penalty_rate=-.25)
    c['generalization_training'] = dict(position_jitter_m=.1, yaw_jitter_deg=2.)
    c['direct_ppo'] = dict(training_starts=[])
    goal_x = -(c['vehicle']['front'] - c['vehicle']['rear'])/2
    e = GeneralizationParkingEnv(c)
    try:
        e.reset(seed=3, options=dict(stage=1, bay_index=0, state=dict(x=goal_x+.2, y=.12,
            yaw=.048, gear=-1, speed=0., steer=0.)))
        assert e.errors()[0] < c['simulation']['success_position']
        assert e.errors()[1] < c['simulation']['success_angle']
        assert not e.parking_geometry()
        command = terminal_command(e)
        assert command is not None and abs(command[0]) > .5
        # The actual guarded simulator still determines whether it succeeds.
        assert not e.done and not e.success_geometry()
    finally: e.close()
