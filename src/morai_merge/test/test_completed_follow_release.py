"""A completed global handoff must stop requiring merge-only object history."""
import copy
import json

import pytest
from std_msgs.msg import String

from morai_merge.execution_bundle import pack_bundle
from morai_merge.merge_motion import MergeMotionValidator
from test_coordinator import coordinator, feed
from test_execution_bundle import pair
from test_merge_only_policy import merging
from test_simulator_objects import supplemented, supplement
from test_committed_reference import connected, install_reference, planner_step


@pytest.fixture
def completed_follow(coordinator):
    node = coordinator
    node.dynamic_merge = True
    node.reference_updates_enabled = True
    node.validator = MergeMotionValidator(node.validator)
    section = node.advisor.sections[0]
    feed(node, 1000.1, xy=(200., 0.), coverage=False)
    node.advisor.progress = node.advisor.route.project((200., 0.)).station
    node.follow_section = section
    node.follow_reference = node.advisor.route
    node.reference_line = node.advisor.route
    node.reference_active = {'id': 'completed-reference'}
    node.completed_reference_merges.add(section.key)
    key = [node.base.header.stamp.sec, node.base.header.stamp.nanosec]
    for consumer, state in [('planner', 'READY'), ('executor', 'APPLIED')]:
        node.on_reference_ack(String(data=json.dumps(dict(
            state=state, reference_id='completed-reference', route=node.route_key, plan_stamp=key))), consumer)
    return node


@pytest.mark.parametrize('status', ['FOLLOW_GLOBAL', 'FOLLOW_GLOBAL:BRAKING_PREFIX'])
def test_completed_follow_returns_same_global_plan_without_merge_scope(completed_follow, status):
    node = completed_follow
    node.base.status = status
    original = copy.deepcopy(node.base)
    node.tick()
    assert node.follow_section is None and node.follow_reference is None
    assert node.follow_report is None
    assert node.output.msg == original
    assert 'merge_scope=' not in node.execution_obstacles_pub.msg.status
    assert not node.validator.enabled and not node.validator.following
    assert json.loads(node.control_status.msg.data)['completed_follow_release']['reason'] == 'GLOBAL_HANDOFF_VALIDATED'


@pytest.mark.parametrize('fault', ['planner_ack', 'executor_ack', 'state', 'objects', 'blocked_plan',
                                  'zero_speed', 'before_end', 'active_merge', 'collision'])
def test_follow_is_not_released_without_a_valid_global_handoff(completed_follow, fault):
    node = completed_follow
    if fault.endswith('_ack'):
        consumer = fault.removesuffix('_ack')
        node.reference_acks = type(node.reference_acks)(
            [entry for entry in node.reference_acks if entry[0] != consumer], maxlen=24)
    elif fault == 'state':
        node.state.header.stamp.sec -= 2
    elif fault == 'objects':
        node.objects.header.stamp.sec -= 2
    elif fault == 'blocked_plan':
        node.base.blocked = True
    elif fault == 'zero_speed':
        node.base.target_speed_mps = 0.
    elif fault == 'before_end':
        node.state.pose.position.x = 100.
    elif fault == 'active_merge':
        node.committed = {'still_active': True}
    elif fault == 'collision':
        from geometry_msgs.msg import Point
        from vehicle_state_interface_msgs.msg import TrackedObstacle
        obstacle = TrackedObstacle()
        obstacle.id = 99
        obstacle.pose.position.x = 200.
        obstacle.pose.orientation.w = 1.
        obstacle.size.x = obstacle.size.y = 2.
        obstacle.size.z = 1.5
        obstacle.occupied_footprint = [Point(x=x, y=y) for x, y in
                                       [(199., -1.), (201., -1.), (201., 1.), (199., 1.)]]
        node.objects.objects.append(obstacle)
    assert not node.release_completed_follow(1000.1)
    assert node.follow_section is not None


def test_unscoped_ordinary_bundle_no_longer_requires_simulator_truth(pair):
    node, executor = pair
    executor.on_state(node.state)
    executor.queue_execution_bundle(String(data=pack_bundle(node.output.msg, node.execution_obstacles_pub.msg)))
    executor.tick()
    assert executor.output.msg.valid
    assert executor.merge_candidate_tag == 'MERGE_LOCAL'
    # The coordinator has authorized the ordinary path. The atomic bundle
    # removes the merge scope together with its path, not through a timeout.
    supplement(node, 1000.2)
    feed(node, 1000.2, coverage=False)
    executor.on_state(node.state)
    executor.live_truth = None
    executor.live_scene_active = True
    executor.live_source_error = 'LIVE_MERGE_MOTION_HISTORY_MISSING'
    executor.queue_execution_bundle(String(data=pack_bundle(node.base, node.objects)))
    executor.tick()
    assert executor.output.msg.valid and not executor.output.msg.blocked
    assert executor.merge_candidate_tag is None and executor.merge_scene_scope is None
    assert not executor.validator.enabled and not executor.live_scene_active


def test_acknowledged_reference_finishes_following_after_original_merge_end(connected):
    node, planner, executor = connected
    install_reference(node, planner, executor)
    curve = node.committed['path']
    for index, x in enumerate((60., 80., 100., 120., 140., 160., 180., 200.)):
        nearest = int(abs(curve['xy'][:, 0]-x).argmin())
        if x <= 100.:
            xy, yaw = curve['xy'][nearest], curve['yaw'][nearest]
        else:
            xy, yaw = (x, 0.), 0.
        planner_step(node, planner, executor, 1001.5+index*1.5, xy, yaw)
        node.tick()
        assert node.output.msg.valid, json.loads(node.control_status.msg.data)
    assert node.committed is None and node.follow_section is None
    assert node.output.msg.status == 'FOLLOW_GLOBAL'
    assert node.output.msg.poses == node.base.poses
    assert 'merge_scope=' not in node.execution_obstacles_pub.msg.status


def test_highway_completion_drops_merge_scope_during_pending_handoff(completed_follow):
    node = completed_follow
    node.road_highway = True
    node.base.blocked = True
    node.tick()
    assert node.follow_section is not None
    assert not node.validator.enabled
    assert 'merge_scope=' not in node.execution_obstacles_pub.msg.status
    node.merge_zone_active = True
    assert not node._highway_merge_finished()
