import json
import numpy as np
import pytest

from morai_merge.accident_lane import AccidentLane
from morai_merge.execution_context import read_scope
from morai_merge.merge_motion import MergeMotionValidator
from test_coordinator import coordinator, feed
from test_simulator_objects import supplemented, supplement


def tick_scene(node, x, actors, speed=0.):
    t = node.test_time + .4
    supplement(node, t, actors)
    feed(node, t, xy=(x, 3.5), speed=speed, coverage=False)
    node.tick()
    return node.output.msg, json.loads(node.control_status.msg.data)


@pytest.fixture
def passing(supplemented):
    n = supplemented
    # These maneuver tests begin with an already qualified accident.
    n.accident_observe_s = 0.
    n.dynamic_merge = n.accident_enabled = True
    n.on_route(n.route)
    n.advisor.sections = []
    assert isinstance(n.accident, AccidentLane)
    assert isinstance(n.validator, MergeMotionValidator)
    return n


def test_approach_yield_to_two_rear_vehicles_commit_one_curve_and_return(passing):
    n = passing
    crash = dict(id=3, x=76., y=5.45)  # Partly in the route lane; a 3 m entry can clear it.
    msg, status = tick_scene(n, 40., [crash], speed=4.)
    assert status['phase'] == 'APPROACH_ACCIDENT' and msg.target_speed_mps > 0.
    assert max(abs(p.pose.position.y-3.5) for p in msg.poses) < .02
    decision = n.accident.anchor
    assert n.accident.extent()[0]-decision-n.cfg.front == pytest.approx(3.)
    for progress in np.arange(43., decision, 3.):
        tick_scene(n, float(progress), [crash], speed=4.)
    for x in (decision-18., decision-8.):
        actors = [crash, dict(id=6, x=x, vx=9.)]
        msg, status = tick_scene(n, decision, actors)
        assert msg.blocked and status['phase'] == 'WAIT_FOR_GAP'
        if x == decision-18.:
            curve = n.accident.preview
        assert n.accident.preview is curve
    lead = dict(id=6, x=decision+22., vx=9.)
    second = dict(id=7, x=decision-16., vx=9.)
    msg, status = tick_scene(n, decision, [crash, lead, second])
    assert msg.blocked and n.accident.preview is curve
    msg, status = tick_scene(n, decision, [crash, lead, dict(second, x=decision+13.)])
    assert status['phase'] == 'LANE_CHANGE' and n.accident.path is curve
    assert msg.valid and not msg.blocked and msg.target_speed_mps > 0.
    assert abs(msg.poses[-1].pose.position.y) < .01
    scope = read_scope(n.execution_obstacles_pub.msg, n.test_time+.001, n.route_key, n.frame, 1)
    assert scope['accident_id'] == 0x40000003 and not scope.get('rear_yield')
    # A new rear vehicle can arrive during controller release latency.
    msg, status = tick_scene(n, decision, [crash, dict(id=8, x=decision-15., vx=10.)])
    assert msg.blocked and status['phase'] == 'WAIT_FOR_GAP' and n.accident.path is curve
    msg, status = tick_scene(n, decision, [crash, dict(id=8, x=decision+17., vx=10.)])
    assert not msg.blocked and status['phase'] == 'LANE_CHANGE' and n.accident.path is curve
    # Traverse the exact committed geometry and then the checked return.
    phases = []
    for _ in range(2):
        active = n.accident.path
        for i in range(4, len(active['xy']), 4):
            x, y = active['xy'][i]
            t = round(n.test_time+.25, 3)
            supplement(n, t, [crash])
            feed(n, t, xy=(x, y), yaw=active['yaw'][i], speed=4., coverage=False)
            n.tick()
            phases.append(n.accident.phase)
            assert not n.output.msg.blocked, json.loads(n.control_status.msg.data)
            if n.accident.path is not active:
                break
    assert 'PASS_ACCIDENT' in phases and 'RETURN_TO_GLOBAL_PATH' in phases
    assert phases[-1] == 'NORMAL_DRIVING'


def test_incomplete_coverage_and_stale_frames_do_not_release_wait(passing):
    n = passing
    crash = dict(id=3, x=76., y=5.2)  # Partly in the route lane; a 3 m entry can clear it.
    tick_scene(n, 40., [crash])
    for progress in np.arange(43., n.accident.anchor, 3.):
        tick_scene(n, float(progress), [crash], speed=4.)
    full = [crash] + [dict(id=20+i, x=115.+i, y=0.) for i in range(19)]
    msg, status = tick_scene(n, n.accident.anchor, full)
    assert msg.blocked and status['reason'] == 'TRAFFIC_OBSERVATION_INCOMPLETE'
    feed(n, n.test_time+1., xy=(n.accident.anchor, 3.5), speed=0.)
    n.tick()
    assert n.output.msg.blocked
    msg, status = tick_scene(n, n.accident.anchor, [crash])
    assert msg.valid and status['phase'] == 'LANE_CHANGE'


def test_normal_driving_and_route_reset(passing):
    n = passing
    msg, status = tick_scene(n, 40., [dict(id=9, x=63., vx=5.)])
    assert msg == n.base and status['accident_lane'] is None
    crash = dict(id=3, x=76., y=3.5)
    tick_scene(n, 40., [crash])
    assert n.accident.anchor is not None
    n.on_route(n.route)
    assert n.accident.anchor is None and n.accident.path is None and n.accident.blocker is None


def test_wait_then_real_executor_accepts_lane_curve_and_live_scene(passing):
    from morai_merge.executor import MergePathExecutor
    from morai_merge.execution_bundle import pack_bundle
    from morai_merge.live_sources import encode_sources
    from std_msgs.msg import String
    from test_merge_node import Capture

    n = passing
    crash = dict(id=3, x=76., y=5.2)  # Partly in the route lane; a 3 m entry can clear it.
    tick_scene(n, 40., [crash])
    start = n.accident.anchor
    for x in np.arange(43., start, 3.):
        tick_scene(n, float(x), [crash], speed=4.)
    e = MergePathExecutor()
    try:
        e.output, e.status_pub, e.get_clock = Capture(), Capture(), n.get_clock
        e.on_route(n.route)
        for rear_x, blocked in [(start-15., True), (start+18., False)]:
            msg, _ = tick_scene(n, start, [crash, dict(id=7, x=rear_x, vx=10.)])
            e.on_state(n.state)
            e.queue_execution_bundle(String(data=pack_bundle(msg, n.execution_obstacles_pub.msg)))
            truth = encode_sources(n.simulator_feed.frames, n.route_key, 1, n.frame,
                                   n.simulator_transform, n.simulator_route_ns)
            e.live_inputs.put('truth', String(data=truth))
            e.live_inputs.put('canonical', n.objects)
            e.tick()
            assert e.output.msg.blocked == blocked, json.loads(e.status_pub.msg.data)
        assert e.output.msg.valid and e.output.msg.target_speed_mps > 0.
        assert e.merge_candidate_tag == 'ACCIDENT_LANE_CHANGE'
        assert e.live_scene_active and e.merge_scene_scope['accident_id'] == 0x40000003
    finally:
        e.destroy_node()


def test_centered_blocker_uses_closest_staging_station_with_room_to_change(passing):
    n = passing
    crash = dict(id=3, x=76., y=3.5)
    msg, status = tick_scene(n, 40., [crash], speed=3.)
    assert status['phase'] == 'APPROACH_ACCIDENT' and msg.target_speed_mps > 0.
    staging_gap = n.accident.extent()[0]-n.accident.anchor-n.cfg.front
    assert staging_gap > n.accident.wait_gap and n.accident.staging_valid
    for x in np.arange(42., n.accident.anchor-.5, 2.):
        msg, status = tick_scene(n, float(x), [crash], speed=2.)
        assert status['phase'] == 'APPROACH_ACCIDENT' and msg.status == 'ACCIDENT_APPROACH'
        assert msg.target_speed_mps > 0. and all(abs(p.pose.position.y-3.5)<.02 for p in msg.poses)
    msg, status = tick_scene(n, n.accident.anchor-.3, [crash], speed=.15)
    assert msg.valid and msg.status == 'ACCIDENT_APPROACH' and n.accident.preview is None
    start = n.accident.anchor
    msg, status = tick_scene(n, start, [crash, dict(id=7, x=start-12., vx=9.)])
    assert status['phase'] == 'WAIT_FOR_GAP' and msg.blocked
    assert n.accident.distance == pytest.approx(staging_gap) and n.accident.preview is not None
    assert status['reason'] == 'MERGE_PREDICTED_BODY_COLLISION' and n.accident.change_started is None
    msg, status = tick_scene(n, start, [crash, dict(id=7, x=start+15., vx=9.)])
    assert msg.valid and not msg.blocked and status['phase'] == 'LANE_CHANGE'


def test_rear_feed_loss_only_blocks_lateral_entry(passing):
    from morai_merge.executor import MergePathExecutor
    from morai_merge.execution_bundle import pack_bundle
    from std_msgs.msg import String
    from test_merge_node import Capture

    n = passing
    crash = dict(id=3, x=76., y=3.5)
    tick_scene(n, 40., [crash])
    n.simulator_feed.frames.clear()
    e = MergePathExecutor()
    try:
        e.output, e.status_pub, e.get_clock = Capture(), Capture(), n.get_clock
        e.on_route(n.route)
        for x in (42., 45., 48.):
            feed(n, n.test_time+.15, xy=(x, 3.5), speed=2., coverage=False)
            n.tick()
            msg = n.output.msg
            assert msg.valid and msg.status == 'ACCIDENT_APPROACH'
            assert n.execution_obstacles_pub.msg is n.objects
            e.on_state(n.state)
            e.queue_execution_bundle(String(data=pack_bundle(msg, n.objects)))
            e.live_inputs.put('canonical', n.objects)
            e.tick()
            assert e.output.msg.valid and e.output.msg.target_speed_mps > 0.
        feed(n, n.test_time+.15, xy=(n.accident.anchor, 3.5), speed=0., coverage=False)
        n.tick()
        assert n.output.msg.blocked and n.accident.change_started is None
    finally:
        e.destroy_node()


def test_release_at_first_clear_update_with_departing_car_still_on_curve(passing):
    from morai_common.collision import collision_mask
    from morai_merge.execution_context import decode_execution

    n = passing
    crash = dict(id=3, x=76., y=5.2)  # Partly in the route lane; a 3 m entry can clear it.
    tick_scene(n, 40., [crash])
    start = n.accident.anchor
    for x in np.arange(43., start, 3.):
        tick_scene(n, float(x), [crash], speed=3.)
    msg, status = tick_scene(n, start, [crash, dict(id=7, x=start-12., vx=9.)])
    assert status['phase'] == 'WAIT_FOR_GAP'
    assert msg.blocked
    gate = status['accident_lane']['rear_admission']
    assert gate['overlap_ids'] == [0x40000007] and gate['prediction_horizon_s'] == n.rear_yield.horizon
    msg, status = tick_scene(n, start, [crash, dict(id=7, x=start+8., vx=9.)])
    assert status['accident_lane']['rear_admission']['passed_ids'] == [0x40000007]
    assert msg.valid and status['phase'] == 'LANE_CHANGE'
    scene, _ = decode_execution(n.execution_obstacles_pub.msg, n.test_time+.001, n.frame, n.route.map_id)
    vehicle = next(o for o in scene if o['id'] == 0x40000007)
    path = n.accident.path
    assert collision_mask(path['xy'], path['yaw'], [vehicle], n.cfg).any()


def test_delayed_straight_scan_needs_fresh_complete_independent_scene(passing):
    from morai_merge.live_sources import approach_occupancy, approach_decode_age
    from morai_merge.execution_context import decode_execution
    from morai_common.occupancy import stamp_seconds

    n = passing
    crash = dict(id=3, x=76., y=3.5)
    tick_scene(n, 40., [crash])
    scan = n.objects
    initial = stamp_seconds(scan.header.stamp)
    t = initial+.72
    supplement(n, t, [crash, dict(id=9, x=46., y=3.5)])
    source = dict(frames=n.simulator_feed.snapshot()[0], transform=n.simulator_transform,
                  route=list(n.route_key), map_id=n.route.map_id, frame=n.frame, bound_since_ns=n.simulator_route_ns)
    message, scene = approach_occupancy(scan, t, n.route, n.frame, source)
    assert message.header.stamp == scan.header.stamp
    decoded, _ = decode_execution(message, t, n.frame, n.route.map_id, approach_decode_age(message, t))
    assert {o['id'] for o in decoded} == {o['id'] for o in scene} == {0x40000003, 0x40000009}
    path, speed = n.accident.straight_approach(np.array([42., 3.5, 0., 2.]), scene, 42., n.accident.anchor-42.)
    assert path is None and speed == 0.
    with pytest.raises(ValueError, match='NO_FRESH_OBSTACLE_SOURCE'):
        approach_occupancy(scan, t, n.route, n.frame, None)
    with pytest.raises(ValueError, match='NO_FRESH_OBSTACLE_SOURCE'):
        approach_decode_age(message, t+.35)
    with pytest.raises(ValueError, match='ENUMERATION_INCOMPLETE'):
        approach_occupancy(scan, t, n.route, n.frame, dict(source, frames=source['frames'][-1:]))


def test_delayed_scan_and_live_truth_execute_only_the_straight_candidate(passing):
    from morai_merge.executor import MergePathExecutor
    from morai_merge.execution_bundle import pack_bundle
    from morai_merge.live_sources import encode_sources
    from std_msgs.msg import String
    from test_merge_node import Capture

    n = passing
    n.obstacle_age_stop_enabled = False
    crash = dict(id=3, x=76., y=3.5)
    tick_scene(n, 40., [crash])
    scan = n.objects
    now = n.test_time+.65
    supplement(n, now, [crash])
    feed(n, now, xy=(42., 3.5), speed=2., coverage=False)
    n.on_objects(scan)
    n.tick()
    msg = n.output.msg
    assert msg.valid and msg.status == 'ACCIDENT_APPROACH'
    assert msg.obstacle_stamp == scan.header.stamp
    assert 'approach_backup_ns=' in n.execution_obstacles_pub.msg.status
    e = MergePathExecutor()
    try:
        e.obstacle_age_stop_enabled = False
        e.output, e.status_pub, e.get_clock = Capture(), Capture(), n.get_clock
        e.on_route(n.route)
        e.on_state(n.state)
        e.queue_execution_bundle(String(data=pack_bundle(msg, n.execution_obstacles_pub.msg)))
        e.live_inputs.put('canonical', scan)
        e.live_inputs.put('truth', String(data=encode_sources(n.simulator_feed.frames, n.route_key,
                                                   n.route.map_id, n.frame, n.simulator_transform, n.simulator_route_ns)))
        e.tick()
        assert e.output.msg.valid and e.output.msg.target_speed_mps > 0., json.loads(e.status_pub.msg.data)
        assert e.output.msg.obstacle_stamp == scan.header.stamp
    finally:
        e.destroy_node()


def test_uncommitted_pass_hands_off_only_a_ready_lattice_return(passing):
    from morai_merge.connector import connector
    from morai_navigation.plan_contract import SMOOTH_RETURN_STATUS
    from morai_merge.executor import MergePathExecutor
    from morai_merge.execution_bundle import pack_bundle
    from std_msgs.msg import String
    from test_merge_node import Capture

    n = passing
    crash = dict(id=3, x=76., y=3.5)
    tick_scene(n, 40., [crash])
    start = n.accident.anchor
    for x in np.arange(43., start, 3.):
        tick_scene(n, float(x), [crash], speed=3.)
    tick_scene(n, start, [crash, dict(id=7, x=start-12., vx=9.)])
    assert n.accident.preview is not None and n.accident.path is None
    def sample(x, yaw=0., returning=False, rear=False):
        actors = [crash] + ([dict(id=7, x=x-7., y=3.5, vx=10.)] if rear else [])
        t = n.test_time + .25
        supplement(n, t, actors)
        feed(n, t, xy=(x, 0.), yaw=yaw, speed=0., coverage=False)
        if returning:
            path = connector(n.advisor.route, np.array([x, 0., yaw, 0.]), 65., horizon_m=35.)
            n.base.poses = n._path_poses(path, n.base.header)
            n.base.status = SMOOTH_RETURN_STATUS
            n.base.target_speed_mps = 2.
        n.tick()
        return n.output.msg

    for x in np.arange(start+2., 80., 2.):
        sample(float(x))
    assert sample(80.).blocked and n.accident.blocker is not None  # tail still passing
    for x in (82., 84., 86., 88., 90.):
        sample(x)
    assert sample(91., yaw=.5).blocked and n.accident.blocker is not None
    assert sample(91.).blocked and n.accident.phase == 'WAIT_FOR_LATTICE_RETURN', n.last_report.get('reason')
    assert n.accident.preview is None
    assert sample(91., returning=True, rear=True).blocked
    msg = sample(91., returning=True)
    assert msg == n.base and msg.status == SMOOTH_RETURN_STATUS and n.accident.blocker is None
    e = MergePathExecutor()
    try:
        e.output, e.status_pub, e.get_clock = Capture(), Capture(), n.get_clock
        e.on_route(n.route)
        e.on_state(n.state)
        e.queue_execution_bundle(String(data=pack_bundle(msg, n.execution_obstacles_pub.msg)))
        e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked, json.loads(e.status_pub.msg.data)
    finally:
        e.destroy_node()


def test_committed_pass_switches_to_lattice_return_on_first_clear_tick(passing):
    from morai_merge.connector import connector
    from morai_merge.execution_bundle import pack_bundle
    from morai_merge.executor import MergePathExecutor
    from morai_navigation.plan_contract import SMOOTH_RETURN_STATUS
    from std_msgs.msg import String
    from test_merge_node import Capture

    n = passing
    # Keep an explicit waiting interval to exercise the legacy handoff itself.
    n.accident.pass_clearance = 5.
    crash = dict(id=3, x=76., y=5.45)
    tick_scene(n, 40., [crash], speed=4.)
    for x in np.arange(43., n.accident.anchor, 3.):
        tick_scene(n, float(x), [crash], speed=4.)
    tick_scene(n, n.accident.anchor, [crash])
    outbound = n.accident.path
    assert outbound is not None
    for i in range(1, len(outbound['xy']), 2):
        x, y = outbound['xy'][i]
        yaw = outbound['yaw'][i]
        t = n.test_time + .15
        supplement(n, t, [crash])
        feed(n, t, xy=(x, y), yaw=yaw, speed=3., coverage=False)
        n.tick()
        clearance = n.accident.line.project([x, y]).station - n.cfg.rear - n.accident.extent()[1]
        if n.accident.phase == 'PASS_ACCIDENT' and 0. < clearance < n.accident.pass_clearance:
            break
    else:
        pytest.fail('Test vehicle did not reach the first available return position')
    previous = n.output.msg
    assert previous.status == 'ACCIDENT_LANE_CHANGE'
    for rear in (True, False):
        t = n.test_time + .2
        actors = [crash, dict(id=7, x=x-8., y=3.5, vx=10.)] if rear else [crash]
        supplement(n, t, actors)
        feed(n, t, xy=(x, y), yaw=yaw, speed=3., coverage=False)
        back = connector(n.advisor.route, np.array([x, y, yaw, 3.]), 65., horizon_m=35.)
        n.base.poses = n._path_poses(back, n.base.header)
        n.base.status = SMOOTH_RETURN_STATUS
        n.base.target_speed_mps = 4.
        n.tick()
        if rear:
            assert n.accident.path is outbound and n.output.msg.status != SMOOTH_RETURN_STATUS
    msg = n.output.msg
    assert msg == n.base and msg.target_speed_mps == 4. and n.accident.blocker is None
    e = MergePathExecutor()
    try:
        e.output, e.status_pub, e.get_clock = Capture(), Capture(), n.get_clock
        e.on_route(n.route)
        e.on_state(n.state)
        e._accept_merge_candidate(previous, n.state_rx)
        assert e.merge_candidate_tag == 'ACCIDENT_LANE_CHANGE'
        e.last_validated = (e.candidate, e.geometry, e.candidate_rx)
        e.queue_execution_bundle(String(data=pack_bundle(msg, n.execution_obstacles_pub.msg)))
        e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked, json.loads(e.status_pub.msg.data)
        assert e.output.msg.status == SMOOTH_RETURN_STATUS and e.output.msg.target_speed_mps > 3./3.6
        assert e.last_validated is None or e.last_validated[0].status == SMOOTH_RETURN_STATUS
    finally:
        e.destroy_node()


def test_closed_corridor_preserves_launch_room_and_replans_when_prop_clears(passing):
    n = passing
    crash = dict(id=3, x=76., y=3.5)
    prop = dict(id=14, kind=2, x=76., y=0.)
    tick_scene(n, 40., [crash, prop])
    lane = n.accident
    hold = lane.anchor
    assert not lane.staging_valid
    for x in np.arange(42., hold, 2.):
        tick_scene(n, float(x), [crash, prop], speed=2.)
    for _ in range(4):
        msg, _ = tick_scene(n, hold, [crash, prop])
        assert msg.blocked and lane.anchor == pytest.approx(hold) and lane.path is None
    # At the next stationary-scene recheck the planner can leave the hold
    # and resume a straight approach to the newly feasible launch point.
    while n.test_time + .4 < lane.next_staging_check:
        tick_scene(n, hold, [crash, prop])
    msg, _ = tick_scene(n, hold, [crash])
    assert lane.staging_valid and lane.anchor > hold
    assert msg.valid and msg.status == 'ACCIDENT_APPROACH' and msg.target_speed_mps > 0.


def test_accident_passer_speed_uses_same_id_and_bumper_distance(passing):
    node = passing
    crash = dict(id=3, x=76., y=5.45)
    tick_scene(node, 40., [crash])
    driver = node.accident
    x = driver.anchor
    for progress in np.arange(43., x, 3.):
        tick_scene(node, float(progress), [crash], speed=4.)
    for offset in (-18., -8.):
        tick_scene(node, x, [crash, dict(id=6, x=x+offset, vx=9.)])
    assert 0x40000006 in driver.rear_yield.wait_for
    # Verified front/rear edges on the target lane, with a nearer unrelated ID.
    front = node.cfg.front
    def track(ident, gap):
        rear = x+front+gap
        poly = np.array([[rear, -.8], [rear+4., -.8], [rear+4., .8], [rear,.8]])
        return dict(id=ident, polygon=poly, center=np.r_[poly.mean(axis=0), 0.],
                    size=np.array([4.,1.6,1.5]), velocity=np.array([2.,0.]),
                    motion_verified=True)
    ego = np.array([x, 3.5, 0., 1.])
    lead = track(0x40000006, 3.)
    other = track(0x40000007, 1.)
    assert driver.gap_clear(driver.preview, ego, [lead,other], [lead,other], True, 99999.)
    assert driver.passer_follow['lead_id'] == lead['id']
    assert driver.passer_follow['gap_m'] == pytest.approx(3., abs=.03)
    assert driver.passing_speed == pytest.approx(2., abs=.03)
    driver.update_passer(ego, [track(lead['id'], 2.), other], True)
    assert driver.passing_speed < 2.
    driver.update_passer(ego, [track(lead['id'], 4.), other], True)
    assert driver.passing_speed > 2.
    driver.commit_passer()
    driver.rear_yield.wait_for.add(other['id'])
    driver.gap_clear(driver.preview, ego, [lead,other], [lead,other], True, 100000.)
    assert driver.passer_follow['lead_id'] == lead['id']
    driver.update_passer(ego, [other], True)
    assert driver.passer_follow is None and not driver.passer_ids


def test_active_sim_curve_is_refreshed_without_generating_another_connector(passing, monkeypatch):
    from types import SimpleNamespace
    n = passing
    crash = dict(id=3, x=76., y=5.45)
    tick_scene(n, 40., [crash])
    stop = n.accident.anchor
    for s in np.arange(43., stop, 3.):
        tick_scene(n, float(s), [crash], speed=4.)
    tick_scene(n, stop, [crash])
    curve = n.accident.preview
    assert curve is not None
    calls = []
    n.sim_replay = SimpleNamespace(sock=SimpleNamespace(close=lambda: None), path=curve, override=None, departed=True, past_accident=False,
                                  hold_reason=None, end_reason=None,
                                  update=lambda driver, pose, obs, complete: calls.append((pose, complete)))
    def rebuilt(*args, **kwargs):
        pytest.fail('attempted to regenerate a committed simulator curve')
    monkeypatch.setattr(n.accident, 'update', rebuilt)
    msg, status = tick_scene(n, stop+.5, [crash], speed=1.)
    assert len(calls) == 1 and calls[0][1]
    assert msg.blocked and status['reason'] == 'SIM_REPLAY_TRACKING_CURVE'


def test_new_rear_track_after_departure_stops_committed_curve(passing):
    node = passing
    crash = dict(id=3, x=76., y=5.45)
    tick_scene(node, 40., [crash])
    start = node.accident.anchor
    for s in np.arange(43., start, 3.):
        tick_scene(node,float(s),[crash],speed=4.)
    tick_scene(node, start, [crash])
    path = node.accident.path
    assert path is not None
    index = 12
    x, y = path['xy'][index]
    t = node.test_time + .4
    supplement(node, t, [crash, dict(id=9, x=x-12., vx=11.)])
    feed(node, t, xy=(x, y), yaw=path['yaw'][index], speed=2., coverage=False)
    node.tick()
    assert node.accident.departed and node.accident.path is path
    assert node.output.msg.blocked
    assert node.accident.motion.risk['obstacle_id'] == 0x40000009
    assert 0. <= node.accident.motion.risk['first_risk_s'] < node.accident.motion.risk['completion_eta_s']


def test_accident_bundle_wakes_executor_only_on_admission_and_revocation(passing):
    from std_msgs.msg import String
    from morai_merge.execution_bundle import pack_bundle
    from morai_merge.executor import MergePathExecutor
    from unittest.mock import Mock
    node=passing
    crash=dict(id=3,x=76.,y=5.45)
    tick_scene(node,40.,[crash])
    for s in np.arange(43.,node.accident.anchor,3.):
        tick_scene(node,float(s),[crash],speed=4.)
    msg,_=tick_scene(node,node.accident.anchor,[crash])
    assert msg.valid
    executor=MergePathExecutor()
    try:
        guard=Mock()
        executor._execution_guard=guard
        bundle=String(data=pack_bundle(msg,node.execution_obstacles_pub.msg))
        executor.queue_execution_bundle(bundle)
        executor.queue_execution_bundle(bundle)
        guard.trigger.assert_called_once()
        msg, _=tick_scene(node,node.accident.anchor,[crash,dict(id=8,x=node.accident.anchor-9.,vx=9.)])
        assert msg.blocked
        executor.queue_execution_bundle(String(data=pack_bundle(msg,node.execution_obstacles_pub.msg)))
        assert guard.trigger.call_count==2
    finally:
        executor.destroy_node()


def test_near_stopped_before_staging_can_commit_only_after_complete_gap(passing):
    node=passing
    crash=dict(id=3,x=76.,y=5.45)
    tick_scene(node,40.,[crash])
    anchor=node.accident.anchor
    for x in np.arange(43.,anchor-1.,3.):
        tick_scene(node,float(x),[crash],speed=3.)
    msg,_=tick_scene(node,anchor-1.,[crash,dict(id=9,x=anchor-12.,vx=9.)])
    assert node.accident.path is None
    assert msg.status.startswith('ACCIDENT_APPROACH') or msg.blocked
    msg,_=tick_scene(node,anchor-1.,[crash,dict(id=9,x=anchor+20.,vx=9.)])
    assert msg.status=='ACCIDENT_LANE_CHANGE' and msg.valid


def test_passing_extension_at_lab1_seam_preserves_road_and_steering_checks():
    from pathlib import Path
    from morai_merge.accident_lane import adjacent_line, smooth_lane
    from morai_merge.connector import crop_committed
    from morai_merge.geometry import Line
    from morai_merge.map_sections import MergeMap
    from morai_navigation.lattice_inspection import InspectionConfig
    from morai_navigation.lattice_road import LatticeRoad
    from morai_navigation.local_route_core import LocalRouteSelector

    root=Path(__file__).resolve().parents[3]
    rows=json.loads((root/'src/morai_navigation/maps/katri/link_set.json').read_text())
    recorded=json.loads((Path(__file__).parent/'fixtures/lab1_ego_route.json').read_text())
    ids=recorded['link_ids']
    road_map=MergeMap(rows)
    line=Line(recorded['xy'])
    road=LatticeRoad(rows,ids,True,cache_static_geometry=True)
    base=LocalRouteSelector(line.points[:,:2],road,InspectionConfig(margin=.1))
    driver=AccidentLane(base,line,road_map,ids)
    at=line.project([138.,1384.])
    driver.target_id,driver.target=adjacent_line(road_map,ids,road,line.at(at.station),at.heading)
    path=driver.curve(driver.target,np.array([137.177,1371.169,np.deg2rad(88.37),0.]),35.)
    idx=int(np.argmin(np.linalg.norm(path['xy']-[144.,1403.7],axis=1)))
    pose=np.r_[path['xy'][idx],path['yaw'][idx],0.]
    extended=driver.extend_passing_lane(crop_committed(path,pose),pose,[])
    assert extended is not None and extended[0]['xy'][-1,1]>1411.
    assert base.validate(extended[0],pose,[])[0]
    ego=np.array([144.1,1408.6,np.deg2rad(91.),.2])
    s=line.project(ego[:2]).station
    raw=Line(line.slice(s-8.,min(line.length,s+100.),.25))
    back=driver.curve(smooth_lane(raw,return_to_route=True),ego,min(50.,line.length-s))
    assert base.validate(back,ego,[])[0]


def test_production_stop_observation_then_yield_and_confirm_on_distinct_frames(supplemented):
    n = supplemented
    assert n.accident_observe_s == 30.
    n.dynamic_merge = n.accident_enabled = True
    n.on_route(n.route)
    n.advisor.sections = []
    crash = dict(id=3, x=76., y=5.45)
    msg, status = tick_scene(n, 40., [crash], speed=4.)
    assert msg.status == 'ACCIDENT_APPROACH' and msg.target_speed_mps > 0.
    assert status['accident_lane']['fsm_state'] == 'STOP_OBSERVE'
    anchor = n.accident.anchor
    assert n.accident.extent()[0] - anchor - n.cfg.front == pytest.approx(3.)
    for i in range(1, 76):
        if i == 38:
            crash = dict(crash, id=12)
        rear = [dict(id=7, x=anchor-10., vx=9.)] if i >= 74 else []
        x = min(anchor, 40. + i * 2.)
        msg, status = tick_scene(n, x, [crash, *rear], speed=4. if x < anchor else 0.)
        assert n.accident.path is None
        if x == anchor:
            assert msg.blocked
        else:
            assert msg.valid and msg.status.startswith('ACCIDENT_APPROACH')
    assert status['accident_lane']['observed_stop_s'] == pytest.approx(30., abs=.002)
    assert status['accident_lane']['fsm_state'] == 'YIELD_WAIT'
    lead = dict(id=7, x=anchor+25., vx=9.)
    msg, status = tick_scene(n, anchor, [crash, lead])
    assert msg.blocked and status['reason'] == 'CONFIRMING_SAFE_GAP'
    n.tick()
    assert n.output.msg.blocked and n.accident.path is None
    msg, status = tick_scene(n, anchor, [crash, lead])
    assert msg.valid and msg.target_speed_mps > 0. and msg.status == 'ACCIDENT_LANE_CHANGE'
    assert status['accident_lane']['fsm_state'] == 'AVOID'
    msg, _ = tick_scene(n, anchor, [crash, dict(id=22, x=anchor-9., vx=10.)])
    assert msg.blocked
    for _ in range(2):
        tick_scene(n, anchor, [crash])
    outbound = n.accident.path
    assert outbound is not None and not n.output.msg.blocked
    for _ in range(2):
        current = n.accident.path
        for i in range(4, len(current['xy']), 4):
            x, y = current['xy'][i]
            t = n.test_time + .25
            supplement(n, t, [crash])
            feed(n, t, xy=(x, y), yaw=current['yaw'][i], speed=3., coverage=False)
            n.tick()
            assert not n.output.msg.blocked
            if n.accident.path is not current:
                if current is outbound:
                    assert n.accident.fsm_state == 'RETURN'
                    assert n.accident.line.project([x, y]).station - n.cfg.rear > n.accident.extent()[1]
                break
    assert n.accident.fsm_state == 'FOLLOW'


def test_concurrent_udp_frame_is_not_compared_with_an_older_clock(supplemented,monkeypatch):
    from dataclasses import replace
    n=supplemented
    n.dynamic_merge=n.accident_enabled=True
    n.on_route(n.route);n.advisor.sections=[]
    tick_scene(n,40.,[dict(id=3,x=76.,y=5.45)])
    snapshot=n.simulator_feed.snapshot
    def receive_during_snapshot():
        n.test_time+=.05
        latest=n.simulator_feed.frames[-1]
        n.simulator_feed.frames.append(replace(latest,
            source_ns=round(n.test_time*1e9),receipt_ns=round(n.test_time*1e9)))
        return snapshot()
    monkeypatch.setattr(n.simulator_feed,'snapshot',receive_during_snapshot)
    result=n.accident_plan({'state':'NO_MERGE_AHEAD'},n.base)
    assert result is not None
    assert 'SIMULATOR_OBJECTS_STALE' not in result[0].status
    assert n.accident.observation.visible


def test_return_starts_on_first_clear_frame_without_extra_five_metres(passing):
    n=passing
    crash=dict(id=3,x=76.,y=5.45)
    tick_scene(n,40.,[crash],speed=4.)
    for x in np.arange(43.,n.accident.anchor,3.):
        tick_scene(n,float(x),[crash],speed=4.)
    tick_scene(n,n.accident.anchor,[crash])
    outbound=n.accident.path
    assert outbound is not None and n.accident.pass_clearance==0.
    front=n.accident.extent()[1]
    for i in range(1,len(outbound['xy'])):
        x,y=outbound['xy'][i]
        yaw=outbound['yaw'][i]
        clearance=n.accident.line.project([x,y]).station-n.cfg.rear-front
        t=n.test_time+.1
        supplement(n,t,[crash])
        feed(n,t,xy=(x,y),yaw=yaw,speed=2.,coverage=False)
        n.tick()
        if clearance<=0.:
            assert n.accident.phase!='RETURN_TO_GLOBAL_PATH'
        if n.accident.phase=='RETURN_TO_GLOBAL_PATH':
            assert 0.<clearance<5.
            assert n.accident.path is not outbound
            assert n.output.msg.valid and not n.output.msg.blocked
            break
    else:
        pytest.fail('Clear return was not selected before the old five-metre gate')



def test_shorter_actual_accident_connector_clears_car_with_same_road_and_body_checks(supplemented):
    n = supplemented
    n.dynamic_merge = n.accident_enabled = True
    n.on_route(n.route)
    n.advisor.sections = []
    tick_scene(n, 40., [dict(id=3, x=76., y=3.5)], speed=4.)
    driver = n.accident
    rear, _ = driver.extent()
    station = rear - n.cfg.front - 4.9
    pose = np.r_[driver.line.at(station)[:2], driver.line.heading(station), 0.]
    original = driver.curve(driver.target, pose, 35.)
    scene = [driver.blocker]
    assert driver.base.validate(original, pose, scene) == (False, 'FULL_BODY_COLLISION')
    corrected, valid = driver.entry_curve(pose, 35., scene)
    assert valid and corrected['transition_m'] < original['transition_m']
    assert driver.base.validate(corrected, pose, scene)[0]
    result, speed = driver.checked(corrected, pose, scene, driver.maneuver_speed)
    assert result is corrected and speed > 0.


def test_missing_lead_requires_three_distinct_complete_frames_before_release(supplemented):
    n = supplemented
    n.dynamic_merge = n.accident_enabled = True
    n.on_route(n.route)
    n.advisor.sections = []
    tick_scene(n, 40., [dict(id=3, x=76., y=3.5)], speed=2.)
    for i in range(1, 4):
        msg, status = tick_scene(n, 40., [], speed=0.)
        if i < 3:
            assert status['accident_lane']['missing_frames'] == i
            assert n.accident.blocker is not None and msg.status.startswith('ACCIDENT_APPROACH')
            n.tick()
            assert n.accident.observation.misses == i
        else:
            assert n.accident.blocker is None and status['accident_lane'] is None


def test_closed_staging_does_not_repeat_geometry_search_during_observation(supplemented, monkeypatch):
    n = supplemented
    n.dynamic_merge = n.accident_enabled = True
    n.on_route(n.route)
    n.advisor.sections = []
    actors = [dict(id=3, x=76., y=3.5), dict(id=14, kind=2, x=76., y=0.)]
    tick_scene(n, 40., actors)
    lane = n.accident
    assert lane.anchor is not None and not lane.staging_valid
    original = lane.choose_staging_station
    calls = []

    def measured(*args):
        calls.append(args[-1])
        return original(*args)

    monkeypatch.setattr(lane, 'choose_staging_station', measured)
    rear, _ = lane.extent()
    assert rear - n.cfg.front - lane.anchor == pytest.approx(3.)
    for i in range(76):
        position = min(40. + 2. * i, lane.anchor)
        msg, _ = tick_scene(n, position, actors)
        if position < lane.anchor:
            assert msg.valid and not msg.blocked and msg.target_speed_mps > 0.
        else:
            assert msg.blocked and msg.target_speed_mps == 0.
        if not lane.observation.ready:
            assert not calls
    assert lane.observation.ready and len(calls) == 1


@pytest.mark.parametrize('observe_s',[0.,30.])
def test_time_aligned_rear_admission_resolves_spatial_overlap_and_revokes_on_new_risk(supplemented,observe_s):
    from morai_merge.simulator_objects import simulator_scene
    n = supplemented
    n.accident_observe_s = observe_s
    n.dynamic_merge = n.accident_enabled = True
    n.on_route(n.route)
    n.advisor.sections = []
    crash = dict(id=3, x=76., y=5.45)
    tick_scene(n, 40., [crash])
    driver = n.accident
    pose = np.r_[driver.line.at(driver.anchor)[:2], driver.line.heading(driver.anchor), 0.]
    path = driver.curve(driver.target, pose, 35.)
    driver.motion.future_cruise_mps = driver.maneuver_speed

    def check(offset, speed, complete=True, unknown=False):
        supplement(n, n.test_time + .1, [crash, dict(id=8 if offset < 0 else 7, x=pose[0]+offset, vx=speed)])
        frames, _, _, _ = n.simulator_feed.snapshot()
        objects, tracks = simulator_scene(frames[-1], n.test_time, n.simulator_transform, list(frames[:-1]))
        # The coordinator passes the fused stationary footprint, whose
        # verified simulator numerical velocity floor has been removed.
        objects = [driver.blocker if o['id'] == driver.blocker['id'] else o for o in objects]
        if unknown:
            tracks[-1]['motion_verified'] = False
        return driver.gap_clear(path, pose, objects, tracks, complete, n.test_time)

    # Rear-axle footprint is 1.3m shorter behind this 4m test vehicle.
    # Keep the same rear bumper position to exercise spatial rejection.
    assert check(2.7, 25.)
    audit = driver.rear_yield.audit
    assert not audit['spatial_admission_clear']
    assert audit['reason'] == 'REAR_TIME_ALIGNED_CLEAR'
    assert audit['time_aligned_check']['valid']
    assert audit['admission_basis'] == 'TIME_ALIGNED_BODY_TRAJECTORIES'
    from morai_merge.candidate_display import candidate_markers
    corridors = driver.rear_yield.corridors
    assert corridors and all('prediction_path' in c for c in corridors)
    markers = candidate_markers(n.state.header, [], [], .3, rear_corridors=corridors)
    purple = [m for m in markers.markers if m.ns == 'merge_rear_prediction']
    assert len(purple) == len(corridors)
    for marker, corridor in zip(purple, corridors):
        xy = np.array([[p.x,p.y] for p in marker.points])
        assert np.allclose(xy,corridor['prediction_path'])
        assert not np.allclose(xy[0],xy[-1])
        assert corridor['display_horizon_s']<=1.5
        assert corridor['display_horizon_s']<=corridor['validation_horizon_s']
        assert np.linalg.norm(xy[-1]-xy[0])<=15.+1e-9
    assert not check(-9., 10.)
    assert not driver.rear_yield.audit['time_aligned_check']['valid']
    assert not check(2.7, 25., complete=False)
    assert not check(2.7, 25., unknown=True)


def test_spatial_clearance_alone_cannot_approve_accident_lane(passing,monkeypatch):
    n = passing
    tick_scene(n,40.,[dict(id=3,x=76.,y=5.45)])
    driver = n.accident
    pose = np.r_[driver.line.at(driver.anchor)[:2],driver.line.heading(driver.anchor),0.]
    path = driver.curve(driver.target,pose,35.)
    def reject(*args):
        driver.path_reason = 'MERGE_PREDICTED_BODY_COLLISION'
        return None,0.
    monkeypatch.setattr(driver,'checked',reject)
    assert not driver.gap_clear(path,pose,[],[],True,n.test_time)
    audit = driver.rear_yield.audit
    assert audit['spatial_admission_clear']
    assert not audit['time_aligned_check']['valid']
    assert audit['reason'] == 'MERGE_PREDICTED_BODY_COLLISION'


def test_observed_accident_searches_shorter_lengths_with_original_validation(supplemented):
    n = supplemented
    n.dynamic_merge = n.accident_enabled = True
    n.on_route(n.route)
    n.advisor.sections = []
    tick_scene(n, 40., [dict(id=3, x=76., y=3.5)])
    driver = n.accident
    station = driver.stop_station()
    pose = np.r_[driver.line.at(station)[:2], driver.line.heading(station), 0.]
    driver.observation.elapsed = 30.
    driver.observation.visible = True
    path, valid = driver.entry_curve(pose, 35., [driver.blocker])
    trials = driver.curve_trials
    assert len(trials) > 2
    assert min(t['transition_m'] for t in trials) < trials[0]['transition_m'] * .85
    assert valid == driver.base.validate(path, pose, [driver.blocker])[0]
    assert any(t['reason'] == 'STEERING_LIMIT' for t in trials) or valid
    assert driver.extent()[0] - station - n.cfg.front == pytest.approx(3.)
