"""The global route decides which approaching lane actually needs to merge."""
import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from vehicle_state_interface_msgs.msg import RoutePlan

from morai_merge.geometry import Line, joined
from morai_merge.map_sections import MergeMap
from test_merge_core import scene
from test_coordinator import coordinator, feed
from test_merge_node import stamp


def test_global_route_on_continuing_lane_does_not_yield_to_joining_neighbour():
    model, _, _ = scene()
    rows = list(model.rows.values())
    route = joined([rows[1], rows[2]])
    assert model.sections(route, ['main', 'out']) == []
    assert any(item['reason'] == 'GLOBAL_ROUTE_CONTINUES_CURRENT_LANE' for item in model.rejections)


def test_global_geometry_overrules_stale_source_link_ids():
    model, _, _ = scene()
    rows = list(model.rows.values())
    assert model.sections(joined([rows[1], rows[2]]), ['ramp', 'out']) == []


@pytest.mark.parametrize('angle,side', [(0., 1.), (1.2, 1.), (-2.4, -1.)])
def test_required_global_route_merge_survives_rotation_translation_and_mirroring(angle, side):
    original, _, _ = scene(y=3.5 * side)
    rows = copy.deepcopy(list(original.rows.values()))
    rotation = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
    for row in rows:
        points = np.array(row['points'])
        points[:, :2] = points[:, :2] @ rotation.T + [500., -300.]
        row['points'] = points.tolist()
    model = MergeMap(rows)
    sections = model.sections(joined([rows[0], rows[2]]), ['ramp', 'out'])
    assert len(sections) == 1 and sections[0].target_link == 'main'
    assert sections[0].report()['global_route_evidence']['requires_lateral_merge']


def test_recorded_straight_route_shared_node_is_not_a_merge():
    root = Path(__file__).resolve().parents[3]
    rows = json.loads((root / 'src/morai_navigation/maps/katri/link_set.json').read_text())
    recorded = json.loads((Path(__file__).parent / 'fixtures/katri_straight_shared_node_route.json').read_text())
    model = MergeMap(rows)
    assert model.sections(Line(recorded['points']), recorded['links']) == []
    rejection = next(item for item in model.rejections if item['ramp_link'] == 'A219BS010428')
    assert rejection['reason'] == 'GLOBAL_ROUTE_CONTINUES_CURRENT_LANE'
    assert rejection['global_route_evidence']['route_lateral_change_m'] < .5


@pytest.mark.parametrize('source,expected', [('A219BS010303', True), ('A219BS010310', False)])
def test_curved_highway_global_route_distinguishes_joining_and_continuing_lanes(source, expected):
    root = Path(__file__).resolve().parents[3]
    rows = json.loads((root / 'src/morai_navigation/maps/katri/link_set.json').read_text())
    model = MergeMap(rows)
    route = joined([model.rows[source], model.rows['A219BS010314']])
    sections = model.sections(route, [source, 'A219BS010314'])
    assert bool(sections) is expected
    if expected:
        assert sections[0].target_link == 'A219BS010310'


def test_continuing_global_route_bypasses_merge_coordinator(coordinator):
    node = coordinator
    rows = list(node.map.rows.values())
    line = joined([rows[1], rows[2]])
    route = RoutePlan()
    route.header.frame_id = node.frame
    route.header.stamp = stamp(1000.)
    route.map_id = 1
    route.link_ids = ['main', 'out']
    for point in line.slice(0., line.length, step=.5):
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = map(float, point[:2])
        pose.pose.orientation.w = 1.
        route.poses.append(pose)
    node.on_route(route)
    assert node.advisor.sections == []
    node.dynamic_merge = True
    node.rear_policy_enabled = True
    feed(node, 1000.1, xy=(40., 0.), coverage=False)
    original = node.base
    node.tick()
    assert not node.merge_zone_active and node.rear_policy_audit is None
    assert node.committed is None
    assert node.output.msg.valid and node.output.msg.status == 'FOLLOW_GLOBAL'
    assert node.output.msg.poses == original.poses
