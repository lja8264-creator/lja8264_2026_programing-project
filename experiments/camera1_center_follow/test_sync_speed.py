"""Late pose callbacks, original deadlines, rough-road speed regressions."""
import math
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from rclpy.time import Time

from camera5_detector import Camera5LaneDetector
from camera5_node import Camera5LaneNode
from camera5_projection import Camera5Projection
from core import Settings,pursuit
from stability import CurvatureHistory
from far_detector import FarLaneDetector
from test_camera5_ground import quaternion
from test_center_follow import isolated_ros


class Capture:
    def __init__(self):self.messages=[]
    def publish(self,msg):self.messages.append(msg)


@pytest.mark.parametrize('case',['late_pose','expired','latest_only'])
def test_image_waits_for_measured_bracket_without_retiming_or_queue_growth(isolated_ros,case):
    import json
    node=Camera5LaneNode();node.result=Capture();now=[1000.2]
    node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=now[0]))
    node.vehicle_attitude_seen=True
    node.attitude.add(1000.,quaternion(-2.,-1.),'map')
    frame=np.full((1080,1920,3),45,np.uint8)
    def image(stamp):
        msg=node.bridge.cv2_to_imgmsg(frame,'bgr8');msg.header.frame_id='Camera-5'
        msg.header.stamp=Time(seconds=stamp).to_msg();return msg
    try:
        first=image(1000.16);node.on_image(first)
        assert node.pending_image is first and not node.result.messages
        if case=='expired':
            now[0]=1000.7;node.process_pending_image()
            assert node.pending_image is None and node.sync_expired==1
            node.attitude.add(1000.2,quaternion(-2.,-1.),'map');node.process_pending_image()
            assert not node.result.messages
        else:
            expected=1000.16
            if case=='latest_only':
                expected=1000.19;second=image(expected);node.on_image(second)
                assert node.pending_image is second
            node.attitude.add(1000.2,quaternion(-2.,-1.),'map')
            node.process_pending_image()
            assert node.pending_image is None and len(node.result.messages)==1
            result=json.loads(node.result.messages[-1].data)
            stamp=result['stamp']['sec']+result['stamp']['nanosec']/1e9
            assert stamp==pytest.approx(expected,abs=1e-6)
            assert result['bev']['attitude_stamp_s']==pytest.approx(expected,abs=1e-6)
            assert result['synchronization']['waited_frames']>=1
    finally:node.destroy_node()


def straight_path(end):
    return dict(xy=np.column_stack((np.linspace(3.,end,80),np.zeros(80))),width_m=3.)


def test_aging_observation_does_not_brake_60_when_lookahead_remains_observed():
    cfg=Settings(camera_id=5)
    # Same real straight segment, consumed between camera observations.
    for end in [16.,15.3,14.7,14.]:
        result=pursuit(straight_path(end),60/3.6,cfg)
        assert result['target_mps']==pytest.approx(60/3.6)
        assert result['speed_limit_reason']=='CRUISE'
        assert result['target_xy'][0]<=end
    shortened=pursuit(straight_path(11.88),60/3.6,cfg)
    assert shortened['target_mps']==pytest.approx((11.88-5.)/.5)
    assert shortened['speed_limit_reason']=='OBSERVATION_HORIZON'
    assert cfg.lookahead_min_m+shortened['target_mps']*cfg.lookahead_time_s==pytest.approx(11.88)


def test_small_spatial_jitter_does_not_become_a_large_curvature_limit():
    path=straight_path(20.);path['xy'][:,1]=.008*np.sin(np.arange(80)*1.7)
    result=pursuit(path,60/3.6,Settings())
    assert result['curvature_method']=='bounded_polynomial'
    assert result['target_mps']==pytest.approx(60/3.6)
    assert result['curve_fit_residual_m']<.02
    curve=straight_path(20.);curve['xy'][:,1]=.03*(curve['xy'][:,0]-3.)**2
    assert pursuit(curve,60/3.6,Settings())['target_mps']*3.6<40.


def test_far_curvature_spike_requires_distinct_frames_and_near_turn_is_immediate():
    history=CurvatureHistory()
    history.update(1000.,.001,.001,'road');history.update(1000.1,.001,.001,'road')
    assert history.update(1000.2,.08,.001,'road')==pytest.approx(.001)
    for _ in range(8):assert history.update(1000.2,.08,.001,'road')==pytest.approx(.001)
    assert history.update(1000.3,.08,.001,'road')==pytest.approx(.08)
    assert history.update(1000.4,.001,.001,'road')==pytest.approx(.001)
    assert history.update(1000.5,.1,.06,'road')>=.06
    assert history.update(1000.6,.1,.1,'new_map')==pytest.approx(.1)


def test_recorded_exit_supports_20m_profile_with_real_observed_far_lane():
    here=Path(__file__).parent
    image=cv2.imread(str(here/'fixtures/camera5_tunnel_exit_1080p.png'))
    projection=Camera5Projection(here/'config/camera5_sensor_1080p.json',far=20.)
    projection.set_attitude(*np.deg2rad([-2.881379,-1.287476]),1000.)
    detector=Camera5LaneDetector(projection=projection,smooth_masks=True)
    for _ in range(5):detector.process(image)
    assert detector.last_center_status=='detected'
    observed=20.-detector.center[1]/1079*19.2
    assert 15.<observed<=20.


def test_obsolete_search_prior_reacquires_actual_pair_without_removing_geometry_checks():
    here=Path(__file__).parent
    image=cv2.imread(str(here/'fixtures/camera5_tunnel_entrance_1080p.png'))
    projection=Camera5Projection(here/'config/camera5_sensor_1080p.json',far=20.)
    projection.set_attitude(*np.deg2rad([3.10,-.24]),1000.)
    class OldTracker(Camera5LaneDetector):search=FarLaneDetector.search
    trackers=[OldTracker(projection=projection,smooth_masks=True),
              Camera5LaneDetector(projection=projection,smooth_masks=True)]
    for detector in trackers:
        detector.process(image,detect=False)  # initialize grid before seeding tracking state
        detector.previous=[np.array([0.,0.,50.]),np.array([477.,-545.,1304.])]
        detector.lane_width=650.
        for _ in range(3):detector.process(image)
    assert trackers[0].last_center_status!='detected'
    assert trackers[1].last_center_status=='detected'
    assert all(fit is not None for fit in trackers[1].last_fits)


def test_vehicle_teleport_clears_perception_priors_but_normal_motion_does_not(isolated_ros):
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    node=Camera5LaneNode()
    def state(stamp,x):
        msg=CmdAndPoseVel();msg.status=CmdAndPoseVel.VALID;msg.map_id=1
        msg.header.frame_id='map';msg.header.stamp=Time(seconds=stamp).to_msg()
        msg.pose.orientation.w=1.;msg.pose.position.x=x;msg.twist.linear.x=10.
        return msg
    try:
        node.on_vehicle_state(state(1000.,0.));original=node.detector
        node.on_vehicle_state(state(1000.1,1.));assert node.detector is original
        node.on_vehicle_state(state(1000.2,100.));assert node.detector is not original
        assert node.detector.previous==[None,None]
    finally:node.destroy_node()


def test_oscillating_measured_body_attitude_keeps_synthetic_straight_lane():
    here=Path(__file__).parent
    projection=Camera5Projection(here/'config/camera5_sensor_1080p.json',far=20.)
    detector=Camera5LaneDetector(projection=projection,smooth_masks=True)
    detected=0
    for i in range(18):
        projection.set_attitude(*np.deg2rad([3.*math.sin(i*1.7),2.*math.sin(i*1.1)]),1000.+i*.1)
        frame=np.full((1080,1920,3),45,np.uint8)
        for lateral,color in [(1.5,(230,230,230)),(-1.5,(0,210,220))]:
            ground=np.array([[projection.camera.position[0]+distance,projection.camera.position[1]+lateral+offset]
                for distance,offset in [(2.,-.05),(28.,-.05),(28.,.05),(2.,.05)]])
            pixels,_=projection.camera.project(ground,projection.ground_plane)
            cv2.fillPoly(frame,[pixels.astype(np.int32)],color)
        detector.process(frame)
        if i>=4:
            assert detector.last_center_status=='detected'
            detected+=1
            fit=detector.center;rows=np.linspace(fit[1],fit[2],30)/1079
            lateral=(.5-np.polyval(fit[0],rows)/1919)*8.
            assert np.max(np.abs(lateral))<.15
    assert detected==14


def test_recorded_sunlit_cream_line_keeps_sufficient_observed_support():
    here=Path(__file__).parent
    frame=cv2.imread(str(here/'fixtures/camera5_sunlit_highway_1080p.png'))
    p=Camera5Projection(here/'config/camera5_sensor_1080p.json',far=20.)
    p.set_attitude(*np.deg2rad([.16,.34]),1000.)
    detector=Camera5LaneDetector(projection=p,smooth_masks=True)
    for _ in range(7):detector.process(frame)
    assert detector.last_center_status=='detected'
    assert all(f is not None for f in detector.last_fits)
    lo=max(f[1]for f in detector.last_fits);hi=min(f[2]for f in detector.last_fits)
    assert (hi-lo)/1079*19.2>9.


def test_valid_delayed_vehicle_state_uses_same_prediction_freshness_bound(isolated_ros,tmp_path):
    import json
    from app import Inputs
    from std_msgs.msg import String
    from vehicle_state_interface_msgs.msg import CmdAndPoseVel
    from test_center_follow import args,lane
    settings=args(tmp_path);settings.drive=True;settings.speed_kmh=60.
    node=Inputs('pose_freshness_regression',settings);now=[1000.27]
    node.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=now[0]))
    try:
        for stamp,x in [(1000.,0.),(1000.05,.5),(1000.1,1.)]:
            state=CmdAndPoseVel();state.status=CmdAndPoseVel.VALID;state.status_packet_length=245
            state.map_id=1;state.header.frame_id='map';state.child_frame_id='base_link'
            state.header.stamp=Time(seconds=stamp).to_msg();state.pose.orientation.w=1.
            state.pose.position.x=x;state.twist.linear.x=10.;node.on_state(state)
        node.on_lane(String(data=json.dumps(lane(stamp=1000.05,far_m=15.))))
        path,desired=node.assessment()
        assert node.motion_audit['pose_prediction_age_s']==pytest.approx(.17)
        assert node.motion_audit['compensated_translation_m']==pytest.approx(2.2)
        assert path['stamp']==1000.05 and desired['target_mps']>0.
        now[0]=1000.41
        with pytest.raises(ValueError,match='VEHICLE_STALE'):node.assessment()
    finally:node.destroy_node()
