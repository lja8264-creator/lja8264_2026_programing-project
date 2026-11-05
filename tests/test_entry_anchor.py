"""A delayed local proposal must reconnect, then pass all ordinary checks."""
import numpy as np
from morai_navigation.entry_anchor import anchor_local_entry
from test_rolling_route_core import scene, obstacle


def returning_curve():
    core, _ = scene()
    original = np.array([30., 3.25, 0., 4.])
    path = core.curve(original, 30., 52., 0., 28.)
    current = np.array([39.5, 3.25, 0., 4.])
    return core, path, current


def test_stale_entry_reconnects_to_fresh_pose_and_preserves_the_world_endpoint():
    core, path, current = returning_curve()
    previous = path['xy'].copy()
    assert core.validate(path, current, [])[1] == 'ENTRY_MISMATCH'
    proposal = anchor_local_entry(path, current, core.cfg.step)
    assert proposal.get('entry_anchored')
    np.testing.assert_allclose(proposal['xy'][0], current[:2], atol=1e-10)
    assert abs(proposal['yaw'][0] - current[2]) < .01
    np.testing.assert_array_equal(proposal['xy'][-1], previous[-1])
    np.testing.assert_array_equal(path['xy'], previous)
    assert proposal['end_station'] == path['end_station']
    assert core.validate(proposal, current, []) == (True, 'VALIDATED')


def test_reconnection_does_not_authorize_a_new_collision_or_an_unmapped_body():
    core, path, current = returning_curve()
    proposal = anchor_local_entry(path, current, core.cfg.step)
    blocker = obstacle(44.5, 3.25); blocker['size'] = [.5, .5, 2.]
    assert not core.validate(proposal, current, [blocker])[0]
    class Unmapped:
        def contains(self, points, yaw):return False
    core.road = Unmapped()
    assert core.validate(proposal, current, [])[1] == 'OUTSIDE_MAPPED_ROAD'


def test_global_special_or_distant_geometry_is_never_silently_replaced():
    core, path, current = returning_curve()
    for flag in ({'raw_global':True}, {'global_follow':True}, {'turn_connector':{}}, {'maneuver_connector':{}}):
        protected = dict(path, **flag)
        assert anchor_local_entry(protected, current, core.cfg.step) is protected
    far = current.copy(); far[1] += 2.
    assert anchor_local_entry(path, far, core.cfg.step) is path
    assert core.validate(path, far, [])[1] == 'ENTRY_MISMATCH'
