import numpy as np
import rclpy
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from morai_lidar_perception import lidar_obstacle_detector as module
from morai_lidar_perception.detection_core import Result


def test_new_input_during_processing_does_not_relabel_old_result(monkeypatch):
    rclpy.init(args=[],domain_id=98);node=module.LidarObstacleDetector()
    try:
        stamp=node.get_clock().now().nanoseconds-50000000
        def cloud(ns):
            h=Header();h.frame_id='base_link';h.stamp.sec=ns//10**9;h.stamp.nanosec=ns%10**9
            return point_cloud2.create_cloud_xyz32(h,np.array([[10.,0.,1.]],np.float32))
        first=cloud(stamp);later=cloud(stamp+20000000);seen=[]
        def slow_detection(points,cfg):
            node.on_cloud(later)
            return Result(valid=True,status='OK')
        monkeypatch.setattr(module,'detect',slow_detection)
        monkeypatch.setattr(node,'publish',lambda result,header:seen.append(header))
        node.on_cloud(first);node.tick()
        assert seen and seen[-1].stamp==first.header.stamp
        assert node.latest.header.stamp==later.header.stamp
        assert node.processed_key[1:]==(first.header.stamp.sec,first.header.stamp.nanosec)
    finally:node.destroy_node();rclpy.shutdown()
