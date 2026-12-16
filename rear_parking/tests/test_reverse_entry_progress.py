import numpy as np
import pytest

from parking_rl.reverse_entry_progress import BayEntryProgress, ReverseEntryProgress

RULE=dict(boundary_margin_m=.35,boundary_cost_per_m=4.,min_forward_m=.06,min_correction_deg=1.5,
          credit_clearance_m=.08,reward_per_m=3.,max_bonus=4.)


def test_entry_area_only_rewards_new_clean_fraction_of_target():
    body = np.array([[0.,0.],[4.,0.],[4.,2.],[0.,2.]])
    # Start a quarter inside; rotation keeps the same geometry for an angled bay.
    angle = .58
    turn = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    def at(x):
        return (body + [x,0.]) @ turn.T
    progress = BayEntryProgress(at(0.), at(3.), 20.)
    assert progress.update(at(2.), True) == pytest.approx(5.)
    for x in (2.,4.,8.,2.):
        assert progress.update(at(x), True) == pytest.approx(0.)
    assert progress.update(at(1.), False) == 0.
    assert progress.update(at(1.), True) == pytest.approx(0.)
    assert progress.update(at(0.), True) == pytest.approx(5.)

def pose(x,yaw):
    return np.array([x,0.,yaw])

def tracker():
    return ReverseEntryProgress(RULE,dict(x=0.,y=0.,yaw=0.,depth=4.),np.array([-.5,0.,0.]),pose(4.,.3))

def test_only_new_reverse_progress_after_forward_correction_earns_credit():
    t=tracker()
    def step(x0,a0,x1,a1,g,c=.4):
        return t.update(pose(x0,a0),pose(x1,a1),g,.4,c,True)[0]
    assert step(4,.3,3.9,.3,-1)==0
    assert step(3.9,.3,4.1,.2,1)==0
    assert step(4.1,.2,3.8,.2,-1)==pytest.approx(.3)
    assert step(3.8,.2,4.1,.1,1)==0
    assert step(4.1,.1,3.8,.1,-1)==0
    assert step(3.8,.1,3.4,.1,-1,.03)==0
    assert step(3.4,.1,3.2,.1,-1)==pytest.approx(.6)

def test_no_heading_gain_or_invalid_motion_and_bounded_bonus():
    t=tracker()
    assert t.update(pose(4.,.3),pose(4.2,.31),1,.6,.5,True)==(0,0)
    assert t.update(pose(4.2,.31),pose(3.8,.31),-1,.5,.25,True)==pytest.approx((0,-.4))
    t.update(pose(3.8,.31),pose(4.,.1),1,.5,.5,True)
    assert t.update(pose(4.,.1),pose(3.5,.1),-1,.5,.45,False)==(0,0)
    assert t.update(pose(3.5,.1),pose(3.3,.1),-1,.5,.45,True)==(0,0)
    t.update(pose(3.3,.3),pose(4.,.1),1,.5,.5,True)
    t.earned=3.95
    assert t.update(pose(4.,.1),pose(3.,.1),-1,.5,.45,True)[0]==pytest.approx(.05)


def test_aligned_reverse_has_small_separate_credit_without_rewarding_backtracking():
    t=tracker()
    t.rule=dict(t.rule,max_approach_bonus=1.,approach_reward_per_m=.6)
    assert t.update(pose(4.,0.),pose(3.5,0.),-1,.4,.4,True)[0]==0
    assert t.approach_bonus==pytest.approx(.3)
    t.update(pose(3.5,0.),pose(4.,0.),1,.4,.4,True)
    t.update(pose(4.,0.),pose(3.5,0.),-1,.4,.4,True)
    assert t.approach_bonus==0


def test_parallel_pose_gated_entry_blocks_misaligned_shove_and_outside_wiggling():
    bay = np.array([[0.,0.],[4.,0.],[4.,2.],[0.,2.]])
    def at(x):
        return bay + [x, 0.]
    max_rad = np.radians(30.)
    progress = BayEntryProgress(bay, at(6.), 20., target_yaw=0., max_entry_angle_rad=max_rad, initial_yaw=np.radians(60.))
    # Aligning yaw outside the bay earns zero reward (no outside wiggling hack).
    assert progress.update(at(6.), True, yaw=0.) == 0.
    # Shoving body halfway into the bay while misaligned (>30 deg) earns zero reward.
    assert progress.update(at(2.), True, yaw=np.radians(45.)) == 0.
    # Entering halfway at 15 deg error earns 0.5 * 0.5 * 20 = 5.0.
    assert progress.update(at(2.), True, yaw=np.radians(15.)) == pytest.approx(5.)
    # Finishing fully inside and aligned earns the remaining 15.0 (total 20.0).
    assert progress.update(at(0.), True, yaw=0.) == pytest.approx(15.)


def test_approach_bonus_respects_optional_max_angle_gate():
    rule = dict(RULE, max_approach_bonus=2., approach_reward_per_m=1., approach_max_angle_deg=20.)
    t = ReverseEntryProgress(rule, dict(x=0., y=0., yaw=0., depth=4.), np.array([-.5, 0., 0.]), pose(4., np.radians(40.)))
    # Misaligned direct reverse (40 deg > 20 deg) earns zero approach bonus.
    assert t.update(pose(4., np.radians(40.)), pose(3.5, np.radians(40.)), -1, .4, .4, True)[0] == 0.
    assert t.approach_bonus == 0.
    # Aligned direct reverse (10 deg <= 20 deg) earns 1.0/m * 0.5m = 0.5 approach bonus.
    assert t.update(pose(3.5, np.radians(10.)), pose(3.0, np.radians(10.)), -1, .4, .4, True)[0] == 0.
    assert t.approach_bonus == pytest.approx(.5)
    with pytest.raises(ValueError):
        ReverseEntryProgress(dict(RULE, approach_max_angle_deg=0.), dict(x=0., y=0., yaw=0., depth=4.), np.array([-.5, 0., 0.]), pose(4., 0.))


def test_multimap_rear_entry_angle_gate_is_opt_in_and_separate_from_parallel():
    import copy
    from pathlib import Path
    from parking_rl.env import load_config
    from parking_rl.multimap_env import MultiMapParkingEnv

    cfg_path = Path('/home/a/morai_ws/rear_parking/runs/unfreeze_entry_20261128/continuous_project/config.yaml')
    if not cfg_path.exists():
        pytest.skip('continuous project config not present')
    base = load_config(cfg_path)
    base['multimap_training'].pop('rear_entry_max_angle_deg', None)
    base['multimap_training']['parallel_entry_max_angle_deg'] = 30.0
    env_default = MultiMapParkingEnv(base)
    assert env_default.rear_entry_max_angle_rad is None
    assert env_default.parallel_entry_max_angle_rad == pytest.approx(np.radians(30.0))
    seen_default_rear = False
    for s in range(40):
        env_default.reset(seed=s)
        if env_default.bay_entry is not None and env_default.bay.get('parking_style') != 'parallel':
            assert env_default.bay_entry.max_entry_angle_rad is None
            seen_default_rear = True
            break
    assert seen_default_rear

    gated = copy.deepcopy(base)
    gated['multimap_training']['rear_entry_max_angle_deg'] = 35.0
    env_gated = MultiMapParkingEnv(gated)
    assert env_gated.rear_entry_max_angle_rad == pytest.approx(np.radians(35.0))
    assert env_gated.parallel_entry_max_angle_rad == pytest.approx(np.radians(30.0))
    # Verify BayEntryProgress created during non-explicit resets receives the matching angle gate.
    seen_rear = seen_par = False
    for s in range(40):
        env_gated.reset(seed=s)
        if env_gated.bay_entry is None:
            continue
        if env_gated.bay.get('parking_style') == 'parallel':
            assert env_gated.bay_entry.max_entry_angle_rad == pytest.approx(np.radians(30.0))
            seen_par = True
        else:
            assert env_gated.bay_entry.max_entry_angle_rad == pytest.approx(np.radians(35.0))
            seen_rear = True
        if seen_rear and seen_par:
            break
    assert seen_rear and seen_par

    bad = copy.deepcopy(base)
    bad['multimap_training']['rear_entry_max_angle_deg'] = 95.0
    with pytest.raises(ValueError):
        MultiMapParkingEnv(bad)


def test_exclude_parallel_bonus_and_native_stage_probability():
    import copy
    from pathlib import Path
    from parking_rl.env import load_config
    from parking_rl.multimap_env import MultiMapParkingEnv

    cfg_path = Path('/home/a/morai_ws/rear_parking/runs/unfreeze_entry_20261128/continuous_project/config.yaml')
    if not cfg_path.exists():
        pytest.skip('continuous project config not present')
    cfg = load_config(cfg_path)
    cfg['multimap_training']['native_stage_probability'] = 0.25
    cfg['multimap_training']['reverse_entry_progress']['exclude_parallel_bonus'] = True
    cfg['multimap_training']['reverse_entry_progress']['reward_per_m'] = 2.0
    cfg['multimap_training']['reverse_entry_progress']['max_bonus'] = 4.0
    cfg['multimap_training']['reverse_entry_progress']['approach_reward_per_m'] = 1.0
    cfg['multimap_training']['reverse_entry_progress']['max_approach_bonus'] = 2.0
    env = MultiMapParkingEnv(cfg)
    assert env.native_stage_probability == pytest.approx(0.25)

    seen_par_tracker = False
    seen_rear_tracker = False
    seen_native = False
    native_kinds = {'parallel_full_outside', 'parallel_entry', 'parallel_finish', 'near_bay_before', 'near_bay_alongside', 'near_bay_past', 'full_aisle_outside', 'partial_entry', 'ordinary_near_entry_partial'}
    for s in range(120):
        env.reset(seed=s)
        if env.episode_curriculum_stage >= 2 and env.start_kind in native_kinds:
            seen_native = True
        if env.reverse_entry is not None:
            if env.bay.get('parking_style') == 'parallel':
                assert env.reverse_entry.rule['reward_per_m'] == 0.
                assert env.reverse_entry.rule['max_bonus'] == 0.
                assert env.reverse_entry.rule['approach_reward_per_m'] == 0.
                assert env.reverse_entry.rule['max_approach_bonus'] == 0.
                assert env.reverse_entry.rule['boundary_cost_per_m'] > 0.
                seen_par_tracker = True
            else:
                assert env.reverse_entry.rule['reward_per_m'] == 2.0
                assert env.reverse_entry.rule['max_bonus'] == 4.0
                seen_rear_tracker = True
        if seen_par_tracker and seen_rear_tracker and seen_native:
            break
    assert seen_par_tracker and seen_rear_tracker and seen_native

    bad = copy.deepcopy(cfg)
    bad['multimap_training']['native_stage_probability'] = 0.8
    with pytest.raises(ValueError):
        MultiMapParkingEnv(bad)


def test_inside_bay_realignment_requires_minimum_misalignment_and_skips_boundary_cost():
    rule = dict(RULE, reward_per_m=2., max_bonus=4., inside_realign_min_angle_deg=8.)
    bay = dict(x=0., y=0., yaw=0., depth=4.)  # opening at x=2.0, normal=+x
    goal = np.array([-1.0, 0., 0.])
    # Start inside the bay (x=1.0 < 2.0) misaligned by 14 deg.
    t = ReverseEntryProgress(rule, bay, goal, pose(1.0, np.radians(14.)))
    # Pulling forward while misaligned (>= 8 deg) reduces yaw error to 4 deg -> arms, zero boundary cost inside.
    b, c = t.update(pose(1.0, np.radians(14.)), pose(1.5, np.radians(4.)), 1, .4, .1, True)
    assert (b, c) == (0., 0.)
    assert t.armed is True
    # Reversing back to old best (x=1.0) earns 0 (no backtracking hack).
    assert t.update(pose(1.5, np.radians(4.)), pose(1.0, np.radians(4.)), -1, .4, .4, True) == (0., 0.)
    # Reversing deeper past old best (1.0 -> 0.5, 0.5m new goal progress) earns 2.0 * 0.5 = 1.0.
    assert t.update(pose(1.0, np.radians(4.)), pose(0.5, np.radians(4.)), -1, .4, .4, True) == pytest.approx((1.0, 0.))

    # Already aligned inside the bay (4 deg < 8 deg) MUST NOT arm when pulling forward.
    t_aligned = ReverseEntryProgress(rule, bay, goal, pose(1.0, np.radians(4.)))
    t_aligned.update(pose(1.0, np.radians(4.)), pose(1.5, np.radians(1.)), 1, .4, .4, True)
    assert t_aligned.armed is False
    assert t_aligned.update(pose(1.5, np.radians(1.)), pose(0.5, np.radians(1.)), -1, .4, .4, True) == (0., 0.)
    assert t_aligned.approach_bonus == 0.


def test_misaligned_entry_position_block_config_validation():
    import copy
    from pathlib import Path
    from parking_rl.env import load_config
    from parking_rl.multimap_env import MultiMapParkingEnv

    cfg_path = Path('/home/a/morai_ws/rear_parking/runs/unfreeze_entry_20261128/continuous_project/config.yaml')
    if not cfg_path.exists():
        pytest.skip('continuous project config not present')
    cfg = load_config(cfg_path)
    cfg['multimap_training']['misaligned_entry_block_rear_deg'] = 45.0
    cfg['multimap_training']['misaligned_entry_block_parallel_deg'] = 70.0
    env = MultiMapParkingEnv(cfg)
    assert env.misaligned_entry_block_rear_rad == pytest.approx(np.radians(45.0))
    assert env.misaligned_entry_block_parallel_rad == pytest.approx(np.radians(70.0))

    bad = copy.deepcopy(cfg)
    bad['multimap_training']['misaligned_entry_block_rear_deg'] = 0.0
    with pytest.raises(ValueError):
        MultiMapParkingEnv(bad)


def pose_xy(x, y, yaw):
    return np.array([x, y, yaw], dtype=float)


def test_inside_narrow_boundary_cost_preserves_normal_entry_and_legacy_default():
    bay = dict(x=0., y=0., yaw=0., depth=4.)  # opening at x=2.0
    goal = np.array([-1.0, 0., 0.])
    # Legacy default (no inside_boundary_* keys): zero cost inside even when clearance drops to 0.05m.
    t_legacy = ReverseEntryProgress(dict(RULE, inside_realign_min_angle_deg=8.), bay, goal, pose_xy(1.2, 0., 0.))
    assert t_legacy.update(pose_xy(1.2, 0., 0.), pose_xy(0.8, 0., 0.), -1, .25, .05, True) == (0., 0.)

    # Opt-in narrow inside boundary margin (0.11m, cost 2.5/m):
    rule = dict(RULE, boundary_cost_per_m=8., inside_boundary_margin_m=.11, inside_boundary_cost_per_m=2.5)
    t = ReverseEntryProgress(rule, bay, goal, pose_xy(2.5, 0., 0.))
    # Outside (x=2.5 >= 2.0): uses outside margin 0.35m and cost 8.0/m -> loss 0.10m * -8.0 = -0.80.
    assert t.update(pose_xy(2.5, 0., 0.), pose_xy(2.1, 0., 0.), -1, .30, .20, True) == pytest.approx((0., -.80))
    # Inside normal entry (clearance 0.28 -> 0.16, both > 0.11m): zero inside boundary cost.
    assert t.update(pose_xy(1.5, 0., 0.), pose_xy(1.1, 0., 0.), -1, .28, .16, True) == (0., 0.)
    # Inside hugging paint line (clearance 0.15 -> 0.06, loss below 0.11m is 0.05m): -2.5 * 0.05 = -0.125.
    assert t.update(pose_xy(1.1, 0., 0.), pose_xy(0.8, 0., 0.), -1, .15, .06, True) == pytest.approx((0., -.125))

    for bad_kw in ({'inside_boundary_margin_m': 1.5}, {'inside_boundary_cost_per_m': -1.}, {'inside_boundary_margin_m': True}):
        with pytest.raises(ValueError):
            ReverseEntryProgress(dict(RULE, **bad_kw), bay, goal, pose_xy(1.0, 0., 0.))


def test_realignment_recognizes_clearance_and_center_recovery_while_rejecting_piston_moves():
    bay = dict(x=0., y=0., yaw=0., depth=4.)  # opening at x=2.0
    goal = np.array([-1.0, 0., 0.])
    rule = dict(
        RULE,
        min_forward_m=.45,
        min_correction_deg=6.,
        reward_per_m=2.,
        max_bonus=4.,
        inside_realign_min_angle_deg=8.,
        inside_realign_max_clearance_m=.14,
        inside_realign_min_center_error_m=.18,
        min_clearance_gain_m=.08,
        min_center_gain_m=.10,
    )

    # 1) Same-steer / piston forward pull without angle, center, or clearance improvement does NOT arm.
    t_piston = ReverseEntryProgress(rule, bay, goal, pose_xy(1.0, .35, np.radians(14.)))
    t_piston.update(pose_xy(1.0, .35, np.radians(14.)), pose_xy(1.6, .35, np.radians(13.)), 1, .20, .20, True)
    assert t_piston.armed is False

    # 2) Inside bay with small angle (4 deg < 8 deg) BUT off-center (y=0.35m >= 0.18m):
    #    forward S-curve reduces center error 0.35m -> 0.15m (+0.20m >= 0.10m) over >=0.45m -> arms!
    t_center = ReverseEntryProgress(rule, bay, goal, pose_xy(1.0, .35, np.radians(4.)))
    t_center.update(pose_xy(1.0, .35, np.radians(4.)), pose_xy(1.6, .15, np.radians(2.)), 1, .20, .26, True)
    assert t_center.armed is True
    # Reversing deeper than previous best_goal (initial goal dist = hypot(2.0, 0.35) = 2.030m -> pose at x=-0.2, y=0.10 -> goal dist = hypot(0.8, 0.1) = 0.806m)
    bonus, _ = t_center.update(pose_xy(1.6, .15, np.radians(2.)), pose_xy(-.2, .10, np.radians(1.)), -1, .26, .28, True)
    assert bonus > 1.5

    # 3) Inside bay near side line (clearance=0.07m <= 0.14m, angle=3 deg):
    #    forward escape recovers clearance 0.07m -> 0.20m (+0.13m >= 0.08m) without worsening center -> arms!
    t_clr = ReverseEntryProgress(rule, bay, goal, pose_xy(1.0, .28, np.radians(3.)))
    t_clr.update(pose_xy(1.0, .28, np.radians(3.)), pose_xy(1.6, .20, np.radians(2.)), 1, .07, .20, True)
    assert t_clr.armed is True

    # 4) Already aligned, centered, and safe (angle=3 deg, center=0.03m, clr=0.22m) pulling straight out into wide aisle (clr=0.22 -> 0.80m) MUST NOT arm.
    t_safe = ReverseEntryProgress(rule, bay, goal, pose_xy(1.0, .03, np.radians(3.)))
    t_safe.update(pose_xy(1.0, .03, np.radians(3.)), pose_xy(2.2, .03, np.radians(3.)), 1, .22, .80, True)
    assert t_safe.armed is False


def test_opt_in_rear_recovery_starts_preserve_default_and_sync_steer():
    import copy
    from pathlib import Path
    from parking_rl.env import load_config
    from parking_rl.multimap_env import MultiMapParkingEnv

    cfg_path = Path('/home/a/morai_ws/rear_parking/runs/unfreeze_entry_20261128/continuous_project/config.yaml')
    if not cfg_path.exists():
        pytest.skip('continuous project config not present')
    base = load_config(cfg_path)
    base['multimap_training'].pop('rear_recovery', None)
    e1 = MultiMapParkingEnv(base)
    e2 = MultiMapParkingEnv(base)
    try:
        obs1, info1 = e1.reset(seed=77)
        obs2, info2 = e2.reset(seed=77)
        assert e1.rear_recovery is None
        np.testing.assert_array_equal(obs1, obs2)
        assert info1['start_kind'] == info2['start_kind']
    finally:
        e1.close(); e2.close()

    rec = copy.deepcopy(base)
    rec['multimap_training']['previous_stage_replay_probability'] = 0.0
    rec['multimap_training']['rear_recovery'] = {'probability': 0.5, 'unwind_share': 0.5}
    env = MultiMapParkingEnv(rec)
    try:
        seen_unwind = seen_line = False
        for s in range(120):
            env.reset(seed=500 + s)
            if env.start_kind == 'rear_unwind_recovery':
                assert env.bay.get('parking_style') != 'parallel'
                assert abs(env.state.steer) >= .44 * env.c['max_steer']
                assert env.last_action[0] == pytest.approx(env.state.steer / env.c['max_steer'])
                assert not env.aligned_start_touches_paint()
                seen_unwind = True
            elif env.start_kind == 'rear_line_recovery':
                assert env.bay.get('parking_style') != 'parallel'
                assert env.last_action[0] == pytest.approx(env.state.steer / env.c['max_steer'])
                assert not env.aligned_start_touches_paint()
                seen_line = True
            if seen_unwind and seen_line:
                break
        assert seen_unwind and seen_line
    finally:
        env.close()

    bad = copy.deepcopy(base)
    bad['multimap_training']['rear_recovery'] = {'probability': 0.9}
    with pytest.raises(ValueError):
        MultiMapParkingEnv(bad)


def test_opt_in_parallel_bridge_starts_preserve_default_and_target_parallel_only():
    import copy
    from pathlib import Path
    from parking_rl.env import load_config
    from parking_rl.multimap_env import MultiMapParkingEnv

    cfg_path = Path('/home/a/morai_ws/rear_parking/runs/unfreeze_entry_20261128/continuous_project/config.yaml')
    if not cfg_path.exists():
        pytest.skip('continuous project config not present')
    base = load_config(cfg_path)
    base['multimap_training'].pop('parallel_bridge', None)
    e1 = MultiMapParkingEnv(base)
    e2 = MultiMapParkingEnv(base)
    try:
        obs1, info1 = e1.reset(seed=91)
        obs2, info2 = e2.reset(seed=91)
        assert e1.parallel_bridge is None
        np.testing.assert_array_equal(obs1, obs2)
        assert info1['start_kind'] == info2['start_kind']
    finally:
        e1.close(); e2.close()

    br = copy.deepcopy(base)
    br['multimap_training']['previous_stage_replay_probability'] = 0.0
    br['multimap_training']['parallel_bridge'] = {
        'probability': 0.5,
        'inflection_share': 0.35,
        'stepover_share': 0.35,
    }
    br['training']['worker_index'] = 2
    env = MultiMapParkingEnv(br)
    try:
        seen = set()
        for s in range(180):
            env.reset(seed=900 + s)
            if env.start_kind.startswith('parallel_bridge_'):
                assert env.bay.get('parking_style') == 'parallel'
                assert env.last_action[0] == pytest.approx(env.state.steer / env.c['max_steer'])
                assert not env.aligned_start_touches_paint()
                assert not env.parking_geometry()
                seen.add(env.start_kind)
            if len(seen) == 3:
                break
        assert seen == {'parallel_bridge_inflection', 'parallel_bridge_stepover', 'parallel_bridge_entry'}
    finally:
        env.close()

    for bad_cfg in ({'probability': 0.8}, {'probability': 0.2, 'inflection_share': 0.7, 'stepover_share': 0.5}, 'bad'):
        bad = copy.deepcopy(base)
        bad['multimap_training']['parallel_bridge'] = bad_cfg
        with pytest.raises(ValueError):
            MultiMapParkingEnv(bad)
