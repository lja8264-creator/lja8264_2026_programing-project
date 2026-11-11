"""Measured-attitude projection and recorded tunnel-shadow regressions."""
import copy
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from camera5_detector import Camera5LaneDetector
from camera5_projection import Camera5Projection,AttitudeHistory
from core import Settings,center_path,camera_pose,same_lane_profile
from far_detector import FarLaneDetector
from test_center_follow import lane
from test_center_follow import isolated_ros

HERE=Path(__file__).parent
SENSOR=HERE/'config/camera5_sensor_1080p.json'


def quaternion(roll,pitch):
    r,p=np.deg2rad([roll,pitch])/2
    return [math.sin(r)*math.cos(p),math.cos(r)*math.sin(p),
        -math.sin(r)*math.sin(p),math.cos(r)*math.cos(p)]


@pytest.mark.parametrize('roll,pitch',[(0.,0.),(-2.88,-1.28),(4.,2.5)])
def test_attitude_projection_recovers_ground_metres(roll,pitch):
    p=Camera5Projection(SENSOR);p.set_attitude(*np.deg2rad([roll,pitch]),1000.);p.prepare(1080,1920)
    distances=np.array([4.,4.,12.,12.]);lateral=np.array([1.,-1.,-1.,1.])
    ground=p.camera.position[:2]+np.column_stack((distances,lateral))
    pixels,_=p.camera.project(ground,p.ground_plane)
    recovered=cv2.perspectiveTransform(pixels.astype(np.float32)[None],p.matrix)[0]
    expected=np.column_stack(((.5-lateral/8.)*1919,(15.-distances)/14.2*1079))
    np.testing.assert_allclose(recovered,expected,atol=.003)
    if abs(roll)+abs(pitch)>0:
        static=Camera5Projection(SENSOR);static.prepare(1080,1920)
        wrong=cv2.perspectiveTransform(pixels.astype(np.float32)[None],static.matrix)[0]
        assert np.max(np.abs(wrong-expected))>10.


def test_attitude_uses_capture_time_and_refuses_unbounded_hold():
    history=AttitudeHistory();history.add(1000.,quaternion(0,0),'map')
    history.add(1000.1,quaternion(4,2),'map')
    angles,stamp=history.at(1000.05)
    np.testing.assert_allclose(np.rad2deg(angles),[2.,1.],atol=1e-5)
    assert stamp==1000.05
    with pytest.raises(ValueError):history.at(1000.21)
    history.add(1000.2,quaternion(1,1),'different_map')
    with pytest.raises(ValueError):history.at(1000.)


def test_recorded_camera5_exit_keeps_both_paint_lines_across_shadow():
    frame=cv2.imread(str(HERE/'fixtures/camera5_tunnel_exit_1080p.png'))
    assert frame is not None
    source=frame.copy()
    baseline=FarLaneDetector(projection=Camera5Projection(SENSOR),smooth_masks=True)
    p=Camera5Projection(SENSOR);p.set_attitude(*np.deg2rad([-2.881379,-1.287476]),1000.)
    detector=Camera5LaneDetector(projection=p,smooth_masks=True)
    for _ in range(5):baseline.process(frame);detector.process(frame)
    assert baseline.last_center_status=='not found'
    assert detector.last_center_status=='detected'
    assert all(fit is not None for fit in detector.last_fits)
    lo=max(f[1]for f in detector.last_fits);hi=min(f[2]for f in detector.last_fits)
    rows=np.linspace(lo,hi,50)/1079
    widths=np.polyval(detector.last_fits[1][0]-detector.last_fits[0][0],rows)*8./1919
    assert np.all((widths>=1.8)&(widths<=4.8))
    np.testing.assert_array_equal(frame,source)


@pytest.mark.parametrize('paint',['blank','horizontal','arrows'])
def test_camera5_new_filter_does_not_invent_a_lane_pair(paint):
    p=Camera5Projection(SENSOR);frame=np.full((1080,1920,3),45,np.uint8)
    if paint=='horizontal':cv2.rectangle(frame,(0,700),(1919,725),(240,240,240),-1)
    elif paint=='arrows':
        for lateral in (-1.5,1.5):
            points=np.array([[p.camera.position[0]+distance,p.camera.position[1]+lateral+offset]
                for distance,offset in [(3.,-.08),(6.,-.08),(6.,-.5),(8.,0.),(6.,.5),(6.,.08),(3.,.08)]])
            pixels,_=p.camera.project(points);cv2.fillPoly(frame,[pixels.astype(np.int32)],(235,235,235))
    detector=Camera5LaneDetector(projection=p,smooth_masks=True)
    for _ in range(5):detector.process(frame)
    assert detector.last_center_status!='detected'


def test_attitude_metadata_and_original_pair_deadline_remain_validated():
    data=lane(stamp=1000.,width=1920,height=1080,far_m=15.)
    data['frame_id']='Camera-5';data['bev'].update(camera_id=5,sensor_file=str(SENSOR),
        ground_reference='vehicle_attitude_level_plane',ground_plane=[-.022,.05,0.],attitude_stamp_s=1000.)
    data['roi']=dict(mode='calibrated_bev',config_file='',polygon_pixels=[[1,2]])
    path=center_path(data,camera_pose(SENSOR,5),1000.4,Settings(camera_id=5))
    assert path['stamp']==1000.
    current=copy.deepcopy(data);current['bev'].update(ground_plane=[-.023,.051,0.],attitude_stamp_s=1000.3)
    current['roi']['polygon_pixels']=[[3,4]]
    assert same_lane_profile(data,current)
    current['bev']['far_m']=12.
    assert not same_lane_profile(data,current)
    with pytest.raises(ValueError,match='CAMERA_STALE'):
        center_path(data,camera_pose(SENSOR,5),1000.51,Settings(camera_id=5))
    data['bev']['attitude_stamp_s']=999.
    with pytest.raises(ValueError,match='GROUND_ATTITUDE'):
        center_path(data,camera_pose(SENSOR,5),1000.4,Settings(camera_id=5))


def test_display_retains_capture_projection_during_next_attitude_update(isolated_ros):
    from camera5_node import Camera5LaneNode
    from sensor_msgs.msg import Image
    from threading import Event
    from types import SimpleNamespace
    node=Camera5LaneNode();release=Event();p=Camera5Projection(SENSOR)
    p.set_attitude(*np.deg2rad([-2.88,-1.28]),1000.);p.prepare(1080,1920);before=p.matrix.copy()
    node.detector=SimpleNamespace(projection=p)
    class Subscriber:
        def get_subscription_count(self):return 1
    node.metric_pub=Subscriber();node.metric_masks_pub=Subscriber();node.windows_pub=Subscriber()
    def blocked(snapshot,header,needs):
        release.wait(2.);return snapshot.projection.matrix.copy()
    node.build_visualization=blocked
    try:
        node.schedule_visualization(Image().header);future=node.visual_future
        p.set_attitude(*np.deg2rad([4.,2.5]),1000.1);p.prepare(1080,1920)
        assert not np.array_equal(p.matrix,before)
        release.set();np.testing.assert_array_equal(future.result(timeout=2.),before)
    finally:release.set();node.destroy_node()
