"""Long-range profile preserves calibration and observed fit support."""
import os
from pathlib import Path

import cv2
import numpy as np
import pytest

from morai_camera.lane_core import LaneDetector
from morai_camera.lane_projection import LaneProjection
from far_detector import FarLaneDetector


ROOT=Path(__file__).resolve().parents[2]
SENSOR=ROOT/'src/morai_camera/config/camera1_sensor.json'
FIXTURE=Path(__file__).with_name('fixtures')/'far_tunnel_exit.png'


def process(detector,frame):
    for _ in range(5):detector.process(frame)
    return detector


def test_recorded_tunnel_exit_keeps_far_pair_across_brightness_change():
    frame=cv2.imread(str(FIXTURE));original=frame.copy()
    baseline=process(LaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6),smooth_masks=True),frame)
    far=process(FarLaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6),smooth_masks=True),frame)
    assert baseline.last_center_status=='not found'
    assert far.last_center_status=='detected'
    assert far.center[1]<frame.shape[0]*.1
    observed_far=15.-far.center[1]/(frame.shape[0]-1)*14.2
    assert 12.<observed_far<=15.
    assert np.array_equal(frame,original)
    assert np.array_equal(far.projection.matrix,baseline.projection.matrix)


@pytest.mark.parametrize('h,w,file',[(480,640,'camera1_sensor.json'),(1080,1920,'camera1_sensor_1080p.json')])
def test_physical_lane_paint_keeps_metric_width_at_15m(h,w,file):
    p=LaneProjection(SENSOR.with_name(file),.8,15.,5.6)
    frame=np.full((h,w,3),45,np.uint8)
    for y,col in [(1.75,(220,220,220)),(-1.75,(0,210,220))]:
        world=np.array([[p.camera.position[0]+d,p.camera.position[1]+y+offset]
            for d,offset in [(.8,-.05),(25.,-.05),(25.,.05),(.8,.05)]])
        pixels,_=p.camera.project(world)
        cv2.fillPoly(frame,[np.rint(pixels).astype(np.int32)],col)
    detector=process(FarLaneDetector(projection=p,smooth_masks=True),frame)
    assert detector.last_center_status=='detected'
    lo=max(f[1]for f in detector.last_fits);hi=min(f[2]for f in detector.last_fits)
    t=np.linspace(lo,hi,30)/(h-1)
    left,right=[np.polyval(f[0],t)for f in detector.last_fits]
    assert np.max(np.abs((right-left)*5.6/(w-1)-3.5))<.3


@pytest.mark.parametrize('h,w,file',[(480,640,'camera1_sensor.json'),(1080,1920,'camera1_sensor_1080p.json')])
@pytest.mark.parametrize('search_width,lane_width,offset',[(8.,3.5,1.6),(8.,4.5,0.),(10.,2.,0.)])
def test_wide_search_captures_outside_old_roi_without_changing_lane_metres(h,w,file,search_width,lane_width,offset):
    sensor=SENSOR.with_name(file)
    p=LaneProjection(sensor,.8,15.,search_width)
    frame=np.full((h,w,3),45,np.uint8)
    for y,col in [(offset+lane_width/2,(220,220,220)),(offset-lane_width/2,(0,210,220))]:
        world=np.array([[p.camera.position[0]+d,p.camera.position[1]+y+edge]
            for d,edge in [(.8,-.05),(25.,-.05),(25.,.05),(.8,.05)]])
        pixels,_=p.camera.project(world)
        cv2.fillPoly(frame,[np.rint(pixels).astype(np.int32)],col)
    d=process(FarLaneDetector(projection=p,smooth_masks=True),frame)
    assert d.last_center_status=='detected'
    lo=max(f[1]for f in d.last_fits);hi=min(f[2]for f in d.last_fits)
    t=np.linspace(lo,hi,30)/(h-1)
    left,right=[np.polyval(f[0],t)for f in d.last_fits]
    np.testing.assert_allclose((right-left)*search_width/(w-1),lane_width,atol=.2)
    midpoint=(.5-np.polyval(d.center[0],t)/(w-1))*search_width
    np.testing.assert_allclose(midpoint,offset,atol=.15)
    if offset:
        old=process(FarLaneDetector(projection=LaneProjection(sensor,.8,15.,5.6),smooth_masks=True),frame)
        assert old.last_center_status!='detected' # Border at +3.35m was clipped at +2.8m.


@pytest.mark.parametrize('brightness',[12,45,220])
def test_blank_road_does_not_produce_a_pair(brightness):
    frame=np.full((480,640,3),brightness,np.uint8)
    detector=process(FarLaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6)),frame)
    assert detector.last_center_status=='not found' and detector.center is None


def test_horizontal_marking_is_not_a_lane_pair():
    frame=np.full((480,640,3),45,np.uint8)
    cv2.rectangle(frame,(0,290),(639,315),(240,240,240),-1)
    detector=process(FarLaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6)),frame)
    assert detector.center is None


def test_empty_roi_does_not_leak_bright_outside_pixels():
    frame=np.full((120,320,3),255,np.uint8);roi=np.zeros((120,320),np.uint8)
    masks=FarLaneDetector.color_masks(frame,roi)
    assert all(not mask.any()for mask in masks)


def test_uncertain_far_width_keeps_only_contiguous_near_observations():
    # Coefficients/support captured in the HD tunnel when the full-range
    # pair was rejected. No pixels beyond either measured support are added.
    raw=[(np.array([-36.69500315849033,30.965671892059973,766.499485380819]),3,1079),
         (np.array([28.73274662852492,-404.88103594448137,1824.643898930256]),43,1027)]
    d=FarLaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6))
    for _ in range(3):fits=d.validate_fits(raw,1080,1920)
    assert all(f is not None for f in fits)
    assert all(43<f[1]<400 and f[2]==1027 for f in fits)
    rows=np.linspace(fits[0][1],1027,100)/1079
    width=np.polyval(fits[1][0]-fits[0][0],rows)
    assert np.ptp(width)<=1920*.16
    center,status=d.update_center(fits,1080,1920)
    assert status=='detected'and center[1]==fits[0][1]


def test_invalid_near_pair_cannot_be_replaced_with_valid_distant_pair():
    d=FarLaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6))
    # Near separation crosses below the existing minimum. Far support alone
    # is insufficient even though more than a quarter of the image is good.
    raw=[(np.array([0.,0.,500.]),0,1079),(np.array([0.,-400.,1200.]),0,1079)]
    for _ in range(4):fits=d.validate_fits(raw,1080,1920)
    assert fits==[None,None]and d.invalid_pair


def test_current_pair_and_midpoint_are_not_ema_of_old_ego_coordinates():
    d=FarLaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6))
    first=[(np.array([0.,0.,400.]),0,1079),(np.array([0.,0.,1600.]),0,1079)]
    for _ in range(3):fits=d.validate_fits(first,1080,1920)
    d.update_center(fits,1080,1920,100.)
    current=[(f[0]+[0,0,40],f[1],f[2])for f in first]
    fits=d.validate_fits(current,1080,1920)
    center,status=d.update_center(fits,1080,1920,100.2)
    assert status=='detected'
    for fit,raw in zip(fits,current):np.testing.assert_allclose(fit[0],raw[0])
    np.testing.assert_allclose(center[0],[0,0,1040.])


def test_ros_far_adapter_retains_specialization_after_stale_reset_and_profile_switch():
    import rclpy
    from far_node import FarLaneNode
    assert os.environ.get('ROS_DOMAIN_ID')in ('188','189')
    rclpy.init(args=['--ros-args','-p','bev_far_m:=15.0','-p','bev_width_m:=5.6',
        '-p',f'sensor_file:={SENSOR}','-p','auto_camera1_resolution:=true'])
    node=FarLaneNode()
    try:
        frame=cv2.imread(str(FIXTURE));msg=node.bridge.cv2_to_imgmsg(frame,encoding='bgr8')
        msg.header.frame_id='Camera-1';msg.header.stamp=node.get_clock().now().to_msg()
        node.on_image(msg)
        assert isinstance(node.detector,FarLaneDetector)
        assert node.projection.far==15.
        node.last_rx-=1.;node.check_stale()
        assert isinstance(node.detector,FarLaneDetector)
        node.select_camera1_resolution(1080,1920)
        assert isinstance(node.detector,FarLaneDetector)and node.projection.far==15.
        assert node.count_publishers('/vehicle/control_cmd')==0
    finally:node.destroy_node();rclpy.shutdown()
