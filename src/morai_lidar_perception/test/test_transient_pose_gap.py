"""A missing pose interval must neither fabricate points nor pulse fresh output."""
import numpy as np
import pytest
from morai_lidar_perception.motion_compensation import PoseHistory
from test_pose_ready_scan_queue import detector,cloud,poses


def test_exact_observation_is_usable_even_beside_a_large_gap():
    history=PoseHistory()
    for t in (1.,1.1,1.5):history.add(t,[t,0.,0.],[0.,0.,0.,1.])
    p,_=history.interpolate(np.array([1.1,1.5]))
    np.testing.assert_allclose(p[:,0],[1.1,1.5])
    with pytest.raises(ValueError,match='POSE_GAP'):history.interpolate(np.array([1.1,1.3,1.5]))
    with pytest.raises(ValueError,match='POSE_COVERAGE'):history.interpolate(np.array([1.6]))


def test_one_gapped_frame_waits_without_republishing_or_decoding(detector,monkeypatch):
    node,now=detector;poses(node,[now-.3,now]);node.on_cloud(cloud(node,now-.1,0.))
    node.last_valid_scan_stamp=now-.12;published=[]
    monkeypatch.setattr(node,'invalid',lambda reason,*a:published.append(reason))
    import morai_lidar_perception.lidar_obstacle_detector as module
    monkeypatch.setattr(module,'detect',lambda *a:pytest.fail('Do not detect an uncompensated scan'))
    node.tick()
    assert published==[] and node.processed_key is None and node.pose_gap_waits==1
    assert node.deskew_status=='POSE_GAP_WAIT' and node.last_valid_scan_stamp==now-.12


def test_new_faulty_scans_cannot_extend_the_gap_deadline(detector,monkeypatch):
    node,now=detector;node.last_valid_scan_stamp=now-.1
    import morai_lidar_perception.lidar_obstacle_detector as module
    clock=[100.];monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    assert node.wait_for_pose_gap(.02)
    clock[0]=100.19;assert node.wait_for_pose_gap(.01)
    clock[0]=100.21;assert not node.wait_for_pose_gap(.001)


@pytest.mark.parametrize('last_valid',[None,-.31,1.])
def test_no_valid_or_stale_or_future_previous_observation_cannot_bridge_gap(detector,last_valid):
    node,now=detector;node.last_valid_scan_stamp=None if last_valid is None else now+last_valid
    assert not node.wait_for_pose_gap(.01)


def test_persistent_gap_still_publishes_invalid_input(detector,monkeypatch):
    node,now=detector;poses(node,[now-.3,now]);node.on_cloud(cloud(node,now-.1,0.))
    node.last_valid_scan_stamp=now-.12
    import time
    node.pose_gap_since=time.monotonic()-.21;invalid=[]
    monkeypatch.setattr(node,'invalid',lambda reason,*a:invalid.append(reason))
    node.tick();assert invalid==['DESKEW_POSE_GAP']


def test_invalid_cloud_is_never_a_pose_wait(detector,monkeypatch):
    node,now=detector;poses(node,[now-.3,now-.2,now-.1,now]);node.on_cloud(cloud(node,now-.05,float('nan')))
    node.last_valid_scan_stamp=now-.1;invalid=[]
    monkeypatch.setattr(node,'invalid',lambda reason,*a:invalid.append(reason))
    node.tick();assert invalid and 'INVALID_POINT_TIMES'in invalid[0]
    assert node.pose_gap_waits==0


def test_next_covered_scan_resumes_with_its_original_timestamp(detector,monkeypatch):
    node,now=detector
    node.last_valid_scan_stamp=now-.15;node.pose_gap_since=0.
    poses(node,[now-.2,now-.1,now]);msg=cloud(node,now-.05,0.);node.on_cloud(msg)
    import morai_lidar_perception.lidar_obstacle_detector as module
    monkeypatch.setattr(module,'detect',lambda *a:module.Result(valid=True,status='OK'))
    outputs=[];monkeypatch.setattr(node,'publish',lambda result,header:outputs.append((result,header)))
    node.tick()
    assert len(outputs)==1 and outputs[0][0].valid
    assert outputs[0][1].stamp==msg.header.stamp and node.pose_gap_since is None
    assert node.last_valid_scan_stamp==pytest.approx(now-.05)
