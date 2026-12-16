"""Use the observed MORAI pose cadence without extrapolating or freshening scans."""
import numpy as np
import pytest
import rclpy
from morai_lidar_perception.lidar_obstacle_detector import LidarObstacleDetector
from test_pose_ready_scan_queue import cloud,poses


@pytest.mark.parametrize('limit,valid',[(.15,False),(.25,True)])
def test_real_200ms_pose_interval_respects_deployed_limit(limit,valid,monkeypatch):
    rclpy.init(args=['--ros-args','-p','deskew_enabled:=true','-p',f'deskew_max_pose_gap_s:={limit}'],domain_id=98)
    node=LidarObstacleDetector()
    try:
        now=node.get_clock().now().nanoseconds/1e9
        poses(node,[now-.2,now]);msg=cloud(node,now-.1,0.);node.on_cloud(msg)
        import morai_lidar_perception.lidar_obstacle_detector as module
        monkeypatch.setattr(module,'detect',lambda *a:module.Result(valid=True,status='OK'))
        output=[];monkeypatch.setattr(node,'publish',lambda result,header:output.append((result,header)))
        node.tick()
        assert len(output)==1 and output[0][0].valid is valid
        assert output[0][1].stamp==msg.header.stamp
        # The larger interpolation bound still rejects missing coverage and
        # telemetry gaps exceeding its configured limit.
        with pytest.raises(ValueError,match='POSE_COVERAGE'):
            node.poses.interpolate(np.array([now+.01]))
        poses(node,[now+.3])
        with pytest.raises(ValueError,match='POSE_GAP'):
            node.poses.interpolate(np.array([now+.15]))
    finally:node.destroy_node();rclpy.shutdown()


def test_configured_cadence_waits_for_actual_pose_without_extrapolating(monkeypatch):
    rclpy.init(args=['--ros-args','-p','deskew_enabled:=true','-p','deskew_max_pose_gap_s:=0.25'],domain_id=98)
    node=LidarObstacleDetector()
    try:
        now=node.get_clock().now().nanoseconds/1e9;poses(node,[now-.35,now-.25])
        msg=cloud(node,now-.225,0.);node.on_cloud(msg)
        import morai_lidar_perception.lidar_obstacle_detector as module
        monkeypatch.setattr(module,'detect',lambda *a:module.Result(valid=True,status='OK'))
        output=[];monkeypatch.setattr(node,'publish',lambda result,header:output.append((result,header)))
        node.tick()
        assert not output and node.deskew_status=='POSE_COVERAGE'
        poses(node,[now-.05]);node.tick()
        assert len(output)==1 and output[0][0].valid
        assert output[0][1].stamp==msg.header.stamp
    finally:node.destroy_node();rclpy.shutdown()
