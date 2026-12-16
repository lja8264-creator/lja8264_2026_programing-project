import copy
import json
import time

import numpy as np
import pytest
from geometry_msgs.msg import Point
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import TrackedObstacles, TrackedObstacle
from visualization_msgs.msg import Marker, MarkerArray

from morai_lidar_perception.vehicle_shape import VehicleShapeEstimator, RoadReferences
from morai_lidar_perception.obstacle_display import ObstacleDisplay, body_markers


def rear_face(x=10.):
    return np.array([[x, y, z] for y in np.linspace(-.85, .85, 12) for z in (.1, .45, .8, 1.2)])


def test_rear_face_is_width_not_ninety_degree_vehicle_heading():
    estimator = VehicleShapeEstimator()
    estimator.roads.set_lines([[[0, 0, 0], [50, 0, 0]]])
    shape = estimator.estimate(rear_face(), 'car', (0, 1), 10., [1., 0, 1.5], 0.)
    assert shape is not None and abs(shape['yaw']) < .2
    assert shape['size'][0] == pytest.approx(4.6)
    assert shape['center'][0]-shape['size'][0]/2 == pytest.approx(10., abs=.04)
    assert shape['center'][0] > 12.
    assert shape['inferred'] and not shape['complete_body_verified']
    assert shape['grounded_on_map']


def test_visible_front_face_extends_away_from_sensor_on_other_side():
    estimator = VehicleShapeEstimator()
    estimator.roads.set_lines([[[0, 0, 0], [50, 0, 0]]])
    shape = estimator.estimate(rear_face(), 'car', (0, 1), 10., [20., 0, 1.5], 0.)
    assert shape['center'][0]+shape['size'][0]/2 == pytest.approx(10., abs=.04)
    assert shape['center'][0] < 8.


def test_previous_well_observed_length_is_retained_in_partial_view():
    estimator = VehicleShapeEstimator()
    estimator.roads.set_lines([[[0, 0, 0], [50, 0, 0]]])
    points = np.r_[rear_face(), [[x, -.85, z] for x in np.linspace(10., 15.1, 15) for z in (.1, 1.2)]]
    for stamp in (10., 10.1, 10.2):
        first = estimator.estimate(points, 'car', (0, 1), stamp, [1., -5., 1.5], 0.)
    later = estimator.estimate(rear_face(11.)[::4], 'car', (0, 1), 10.4, [1., -5., 1.5], 0.)
    assert first['size'][0] > 5.
    assert later['size'][0] > 5.
    assert later['shape_source'] == 'confirmed_footprint_history'
    assert later['center'][0] > first['center'][0]


def test_sparse_repeated_returns_never_become_a_confirmed_full_body():
    estimator = VehicleShapeEstimator()
    points = np.array([[25.+x, y, z] for x in (0., .8) for y in (-.7, 0., .7) for z in (.1, .5, .95)])
    for stamp in np.arange(10., 20., .1):
        shape = estimator.estimate(points, 'car', (0, 4), stamp, [0, 0, 1.5], 0., camera_partial=True)
    assert shape['shape_mode'] == 'partial' and shape['unique_support_count'] == 18
    assert shape['shape_source'] == 'measured_partial_extent'
    assert shape['size'][0] < 1. and shape['size'][1] < 1.5
    np.testing.assert_allclose(shape['center'], [25.4, 0., .525])
    assert not any(shape['dimension_observed'])
    assert estimator.history[0, 4]['trusted_size'] is None


def test_duplicate_points_and_same_timestamp_cannot_manufacture_shape_confidence():
    estimator = VehicleShapeEstimator()
    points = rear_face()[::4]
    shape = estimator.estimate(np.repeat(points, 20, axis=0), 'car', (0, 4), 10., [0, 0, 1.5], 0.)
    assert shape['shape_mode'] == 'partial'
    full = np.r_[rear_face(), [[x, -.85, z] for x in np.linspace(10., 14.2, 15) for z in (.1, 1.2)]]
    for _ in range(20):
        shape = estimator.estimate(full, 'car', (0, 5), 10., [0, 0, 1.5], 0.)
    assert shape['shape_mode'] != 'tracked_footprint'


def test_dense_occluded_fragment_does_not_become_full_body_from_point_count_alone():
    estimator = VehicleShapeEstimator()
    points = np.array([[25.+x, y, z] for x in np.linspace(0, .8, 5)
                       for y in np.linspace(-.7, .7, 8) for z in (.1, .5, .95)])
    shape = estimator.estimate(points, 'car', (0, 4), 10., [0, 0, 1.5], 0., camera_partial=True)
    assert shape['unique_support_count'] > 40
    assert shape['shape_mode'] == 'partial' and shape['size'][0] < 1.


def test_measured_compact_footprint_survives_partial_view_and_conflicting_road_heading():
    estimator = VehicleShapeEstimator()
    estimator.roads.set_lines([[[0, 0, 0], [50, 0, 0]]])
    full = np.r_[rear_face(), [[x, -.85, z] for x in np.linspace(10., 14.2, 15) for z in (.1, 1.2)]]
    for stamp in (10., 10.1, 10.2):
        good = estimator.estimate(full, 'car', (0, 1), stamp, [0, -5, 1.5], 0.)
    assert good['shape_mode'] == 'tracked_footprint'
    estimator.roads.set_lines([[[10, -50, 0], [10, 50, 0]]])
    partial = estimator.estimate(rear_face(11.)[::4], 'car', (0, 1), 10.3, [0, -5, 1.5], np.pi/2, camera_partial=True)
    assert partial['shape_mode'] == 'tracked_footprint'
    assert partial['heading_source'] == 'confirmed_shape_history'
    assert abs(partial['yaw']-good['yaw']) < .01
    assert partial['size'][0] == pytest.approx(4.25, abs=.1)
    assert partial['size'][0] < 4.6
    assert partial['size'][1] == pytest.approx(1.75, abs=.1)
    assert partial['dimension_observed'] == [True, True, False]


def test_occluded_image_cannot_confirm_partial_footprint_dimensions():
    estimator = VehicleShapeEstimator()
    full = np.r_[rear_face(), [[x, -.85, z] for x in np.linspace(10., 14.2, 15) for z in (.1, 1.2)]]
    for stamp in (10., 10.1, 10.2, 10.3):
        shape = estimator.estimate(full, 'car', (0, 1), stamp, [0, -5, 1.5], 0., camera_partial=True)
    assert shape['shape_mode'] != 'tracked_footprint'
    assert not any(shape['dimension_observed'])


def test_actual_eighteen_point_front_front_vehicle_does_not_shift_two_metres_into_prior_body():
    from pathlib import Path
    snapshot = Path(__file__).resolve().parents[3]/'experiments/camera_vehicle_detection/partial_shape_verification/before_scene.json'
    data = json.loads(snapshot.read_text())
    obj = next(o for o in data['rviz_objects'] if o['camera_track_id'] == 4)
    estimator = VehicleShapeEstimator()
    shape = estimator.estimate(obj['observed_points'], 'car', (0, 4), 10., [141., 1380., 1.5], obj['yaw'], camera_partial=True)
    assert shape['shape_mode'] == 'partial' and shape['unique_support_count'] <= 18
    assert np.linalg.norm(np.array(shape['center'])[:2]-np.array(obj['observed_center'])[:2]) < .2
    assert np.linalg.norm(np.array(obj['center'])[:2]-np.array(obj['observed_center'])[:2]) > 1.8


def test_partial_rviz_marker_never_claims_measured_fragment_is_full_small_vehicle():
    obj = body(10_000_000_000);obj.update(shape_mode='partial', unique_support_count=18)
    markers = body_markers(obj)
    assert not any(m.type == Marker.CUBE for m in markers)
    assert any('PARTIAL 18 pts' in m.text and 'unknown' in m.text for m in markers)
    assert any(m.ns == 'camera_vehicle_observed_returns' for m in markers)


def test_distant_teleported_video_id_does_not_inherit_size_history():
    estimator = VehicleShapeEstimator()
    estimator.estimate(rear_face(), 'car', (0, 1), 10., [0, 0, 0], 0.)
    shape = estimator.estimate(rear_face(100.), 'car', (0, 1), 10.1, [0, 0, 0], 0.)
    assert shape['shape_source'] == 'observations+class_prior'
    assert estimator.estimate(rear_face(), 'building', (0, 2), 10., [0, 0, 0], 0.) is None


def test_road_reference_uses_nearest_segment_and_does_not_guess_distant_road():
    road = RoadReferences();road.set_lines([[[0, 0, -.4], [100, 0, -.4]]])
    angles, ground = road.at(np.array([2., .5, .5]))
    assert angles == pytest.approx([0.]) and ground == pytest.approx(-.4)
    assert road.at(np.array([2., 20., .5])) == ([], None)


def body(stamp):
    return dict(stamp_ns=stamp, frame_id='mgeo_local', center=[12.3, 0, .75], size=[4.6, 1.85, 1.5],
        yaw=0., camera_track_id=2, source_id=7, canonical_track_id=None, label='car',
        observed_center=[10, 0, .6], observed_points=rear_face().tolist())


def test_marker_geometry_keeps_actual_returns_distinct_from_estimated_envelope():
    obj = body(10_000_000_000);before = copy.deepcopy(obj)
    markers = body_markers(obj)
    assert [m.ns for m in markers] == ['camera_vehicle_estimated_body', 'camera_vehicle_inferred_edges',
                                     'camera_vehicle_observed_returns', 'camera_vehicle_estimation_label']
    assert 'EST' in markers[-1].text and markers[0].color.a < .2
    assert len(markers[1].points) > 24  # dashed edges, not a measured solid hull
    assert len(markers[2].points) == len(obj['observed_points'])
    assert obj == before and all(m.header.frame_id == 'mgeo_local' for m in markers)


@pytest.fixture
def display():
    import rclpy
    rclpy.init();node = ObstacleDisplay()
    try:
        yield node
    finally:
        node.destroy_node();rclpy.shutdown()


def raw_marker(identifier, namespace, stamp, x=10.):
    marker = Marker();marker.ns = namespace;marker.id = identifier
    marker.header.frame_id = 'mgeo_local'
    marker.header.stamp.sec, marker.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    marker.type = Marker.CUBE;marker.action = Marker.ADD
    marker.pose.position.x = x;marker.pose.position.z = .6
    marker.pose.orientation.w = 1.;marker.scale.x = 2.;marker.scale.y = 1.;marker.scale.z = 1.
    return marker


def test_display_replaces_only_matched_body_and_preserves_wall_neighbor_and_predictions(display):
    stamp = display.get_clock().now().nanoseconds
    obj = body(stamp)
    original = [raw_marker(30, 'tracked_obstacles', stamp), raw_marker(40, 'tracked_obstacles', stamp, 14.),
                raw_marker(1, 'structure_outlines', stamp), raw_marker(33, 'obstacle_predictions', stamp)]
    display.on_raw(MarkerArray(markers=original))
    canonical = TrackedObstacles();canonical.valid = True
    track = TrackedObstacle();track.id = 3;track.source_id = 7
    track.last_observed_stamp.sec, track.last_observed_stamp.nanosec = divmod(stamp+200, 1_000_000_000)
    canonical.objects.append(track);display.on_canonical(canonical)
    display.on_fused(String(data=json.dumps(dict(valid=True, lidar_stamp_ns=stamp, rviz_objects=[obj]))))
    output, report = display.compose(stamp+100_000_000)
    keys = {(m.ns, m.id) for m in output.markers if m.action == Marker.ADD}
    assert ('tracked_obstacles', 30) not in keys
    assert {('tracked_obstacles', 40), ('structure_outlines', 1), ('obstacle_predictions', 33)} <= keys
    assert ('camera_vehicle_estimated_body', 2) in keys
    assert report['replaced_raw_markers'] == 1
    stale, report = display.compose(stamp+950_000_000)
    assert report['raw_fallback'] and report['estimated_vehicles'] == 0
    assert ('tracked_obstacles', 30) in {(m.ns, m.id) for m in stale.markers}
    assert not any(m.ns.startswith('camera_vehicle') for m in stale.markers)


def test_invalid_fusion_clears_completed_bodies_but_keeps_raw_objects(display):
    stamp = display.get_clock().now().nanoseconds
    display.on_raw(MarkerArray(markers=[raw_marker(30, 'tracked_obstacles', stamp)]))
    display.on_fused(String(data=json.dumps(dict(valid=True, lidar_stamp_ns=stamp, rviz_objects=[body(stamp)]))))
    display.on_fused(String(data=json.dumps(dict(valid=False, lidar_stamp_ns=stamp, rviz_objects=[]))))
    output, report = display.compose(stamp)
    assert report['raw_fallback'] and len(output.markers) == 2


def test_raw_deletes_do_not_leave_ghost_wall_or_body(display):
    stamp = display.get_clock().now().nanoseconds
    display.on_raw(MarkerArray(markers=[raw_marker(1, 'structure_outlines', stamp)]))
    remove = Marker();remove.ns = 'structure_outlines';remove.id = 1;remove.action = Marker.DELETE
    display.on_raw(MarkerArray(markers=[remove]))
    assert not display.raw
    stamp = display.get_clock().now().nanoseconds
    display.on_raw(MarkerArray(markers=[raw_marker(30, 'tracked_obstacles', stamp)]))
    display.on_fused(String(data=json.dumps(dict(valid=True, lidar_stamp_ns=stamp, rviz_objects=[body(stamp)]))))
    clear = Marker();clear.action = Marker.DELETEALL
    display.on_raw(MarkerArray(markers=[clear]))
    output, report = display.compose(stamp)
    assert len(output.markers) == 1 and report['estimated_vehicles'] == 0


def test_raw_scene_uses_matching_historical_fusion_instead_of_newest_scan(display):
    stamp = display.get_clock().now().nanoseconds-300_000_000
    old = body(stamp)
    newer = body(stamp+200_000_000);newer['center'][0] = 30.
    for obj in (old, newer):
        display.on_fused(String(data=json.dumps(dict(valid=True, lidar_stamp_ns=obj['stamp_ns'], rviz_objects=[obj]))))
    display.on_raw(MarkerArray(markers=[raw_marker(30, 'tracked_obstacles', stamp)]))
    output, report = display.compose(stamp+400_000_000)
    boxes = [m for m in output.markers if m.ns == 'camera_vehicle_estimated_body']
    assert len(boxes) == 1 and boxes[0].pose.position.x == pytest.approx(12.3)
    assert report['displayed_fusion_stamp_ns'] == stamp
    assert not any(m.ns == 'tracked_obstacles' and m.id == 30 for m in output.markers)
