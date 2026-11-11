"""Near/far BEV presentation must preserve physical shape and control data."""
import copy
from pathlib import Path

import cv2
import numpy as np
import pytest

from bev_display import comparison_view,curve_pixels,viewport,metric_panel
from far_detector import FarLaneDetector
from morai_camera.lane_projection import LaneProjection


ROOT=Path(__file__).resolve().parents[2]
SENSOR=ROOT/'src/morai_camera/config/camera1_sensor.json'


@pytest.mark.parametrize('near,far,scale',[(.8,5.,90.),(.8,15.,40.)])
def test_ground_square_keeps_equal_pixel_lengths_in_both_axes(near,far,scale):
    p=LaneProjection(SENSOR,.8,15.,5.6);p.prepare(480,640)
    transform,size=viewport(p,(480,640),near,far,scale)
    ground=np.array([[p.camera.position[0]+f,p.camera.position[1]+left]
                     for f,left in [(2.,1.),(2.,-1.),(4.,-1.),(4.,1.)]])
    pixels,_=p.camera.project(ground)
    mapped=cv2.perspectiveTransform(pixels.astype(np.float32)[None],transform@p.matrix)[0]
    sides=np.linalg.norm(np.roll(mapped,-1,axis=0)-mapped,axis=1)
    np.testing.assert_allclose(sides,2.*scale,atol=.002)
    assert size==(round(5.6*scale)+1,round((far-near)*scale)+1)


def test_near_view_is_the_original_physical_range_not_the_full_15m_squashed():
    p=LaneProjection(SENSOR,.8,15.,5.6);p.prepare(480,640)
    transform,size=viewport(p,(480,640),.8,5.,90.)
    point=p.camera.position[:2]+[5.,0.]
    pixels,_=p.camera.project(point[None])
    mapped=cv2.perspectiveTransform(pixels.astype(np.float32)[None],transform@p.matrix)[0,0]
    assert mapped[1]==pytest.approx(0.,abs=.002)
    assert mapped[0]==pytest.approx((size[0]-1)/2,abs=.002)


def test_rendering_does_not_change_calibration_fits_or_existing_bev():
    frame=cv2.imread(str(Path(__file__).with_name('fixtures')/'far_tunnel_exit.png'))
    detector=FarLaneDetector(projection=LaneProjection(SENSOR,.8,15.,5.6),smooth_masks=True)
    for _ in range(5):detector.process(frame)
    before=copy.deepcopy(detector.last_fits);center=copy.deepcopy(detector.center)
    matrix=detector.projection.matrix.copy();bev=detector.last_bev.copy();source=frame.copy()
    picture=comparison_view(detector);masks=comparison_view(detector,masks=True)
    debug=detector.last_debug.copy();windows=comparison_view(detector,windows=True)
    assert picture.shape==masks.shape==windows.shape and picture.shape[2]==3
    assert np.array_equal(debug,detector.last_debug)
    assert np.array_equal(matrix,detector.projection.matrix)
    assert np.array_equal(bev,detector.last_bev)and np.array_equal(frame,source)
    for original,current in zip(before,detector.last_fits):
        np.testing.assert_array_equal(original[0],current[0]);assert original[1:]==current[1:]
    np.testing.assert_array_equal(center[0],detector.center[0]);assert center[1:]==detector.center[1:]


def test_sliding_window_view_contains_search_outlines_instead_of_plain_masks():
    from types import SimpleNamespace
    p=LaneProjection(SENSOR,.8,15.,5.6);p.prepare(480,640)
    mask=np.zeros((480,640,3),np.uint8);search=mask.copy()
    cv2.rectangle(search,(150,100),(450,400),(0,200,0),1)
    debug=cv2.copyMakeBorder(np.hstack((mask,search)),40,0,0,0,cv2.BORDER_CONSTANT)
    d=SimpleNamespace(last_source=mask.copy(),last_debug=debug,projection=p,last_fits=[None,None],center=None)
    windows=metric_panel(d,.8,15.,40.,windows=True)
    masks=metric_panel(d,.8,15.,40.,masks=True)
    assert np.count_nonzero(np.all(windows==[0,200,0],axis=2))>300
    assert not np.any(np.all(masks==[0,200,0],axis=2))


def test_line_rendering_keeps_only_observed_support():
    fit=(np.array([0.,0.,320.]),180,300)
    points=curve_pixels(fit,480,640,np.eye(3))
    assert points[:,1].min()==180. and points[:,1].max()==300.


@pytest.mark.parametrize('near,far,scale',[(.1,5.,90.),(.8,20.,40.),(5.,2.,40.),(.8,15.,0.)])
def test_bad_view_ranges_are_rejected(near,far,scale):
    p=LaneProjection(SENSOR,.8,15.,5.6)
    with pytest.raises(ValueError):viewport(p,(480,640),near,far,scale)


def test_camera5_bonnet_is_hidden_without_warping_real_road_or_changing_fits():
    from types import SimpleNamespace
    from camera5_projection import Camera5Projection
    from bev_display import camera5_road_visibility
    p=Camera5Projection(Path(__file__).parent/'config/camera5_sensor_1080p.json');p.prepare(1080,1920)
    frame=np.full((1080,1920,3),(40,80,110),np.uint8)
    frame[890:]=(17,129,237)  # uniquely coloured body in the actual bonnet area
    d=SimpleNamespace(last_source=frame,projection=p,last_fits=[None,None],center=None)
    plain=metric_panel(d,.8,15.,40.)
    matrix=p.matrix.copy();source=frame.copy()
    d.display_source_visibility=camera5_road_visibility(frame.shape,p.camera)
    hidden=metric_panel(d,.8,15.,40.)
    transform,size=viewport(p,frame.shape[:2],.8,15.,40.)
    valid=cv2.warpPerspective(d.display_source_visibility,transform@p.matrix,size,flags=cv2.INTER_NEAREST)>0
    old=plain[36:,44:];new=hidden[36:,44:]
    assert np.any(np.all(old==[17,129,237],axis=2))
    assert not np.any(np.all(new==[17,129,237],axis=2))
    np.testing.assert_array_equal(old[valid],new[valid])
    np.testing.assert_array_equal(p.matrix,matrix);np.testing.assert_array_equal(frame,source)


def test_camera5_body_cutoff_keeps_same_ray_across_vga_and_hd_profiles():
    from camera5_projection import Camera5Projection
    from bev_display import camera5_road_visibility
    rays=[]
    for file,h,w in [('camera5_sensor.json',480,640),('camera5_sensor_1080p.json',1080,1920)]:
        p=Camera5Projection(Path(__file__).parent/'config'/file)
        mask=camera5_road_visibility((h,w),p.camera)
        cutoff=np.flatnonzero(mask[:,w//2]==0)[0]
        rays.append((cutoff-p.camera.intrinsic[1,2])/p.camera.intrinsic[1,1])
    assert abs(rays[0]-rays[1])<.004
