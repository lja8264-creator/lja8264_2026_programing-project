"""Simulator obstacle-expiry policy propagates through the atomic merge relay."""
import copy,json,time
from types import SimpleNamespace

from std_msgs.msg import String
from rclpy.time import Time
from morai_common.occupancy import stamp_seconds
from morai_merge.executor import MergePathExecutor
from morai_merge.execution_bundle import pack_bundle
from test_coordinator import coordinator,feed
from test_local_path_executor import Capture


def test_ordinary_merge_relay_and_executor_keep_old_lidar_scene_when_expiry_is_disabled(coordinator):
    n=coordinator;n.obstacle_age_stop_enabled=False;n.retain_ordinary_geometry=True
    n.advisor.sections=[];feed(n,1000.)
    n.objects.header=copy.deepcopy(n.objects.header);n.objects.header.stamp.sec-=2
    n.objects_rx=time.monotonic()-2.
    n.base.obstacle_stamp=copy.deepcopy(n.objects.header.stamp)
    n.tick()
    assert n.output.msg.valid and not n.output.msg.blocked,json.loads(n.control_status.msg.data)
    assert n.output.msg.obstacle_stamp==n.objects.header.stamp
    e=MergePathExecutor()
    try:
        e.obstacle_age_stop_enabled=False;e.output=Capture();e.status_pub=Capture();e.path_pub=Capture()
        e.get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=1000.))
        e.on_route(copy.deepcopy(n.route));e.on_state(copy.deepcopy(n.state))
        e.queue_execution_bundle(String(data=pack_bundle(n.output.msg,n.objects)));e.tick()
        assert e.output.msg.valid and not e.output.msg.blocked,json.loads(e.status_pub.msg.data)
        assert e.output.msg.target_speed_mps>0.
        assert stamp_seconds(e.output.msg.obstacle_stamp)==998.
    finally:
        e.destroy_node()
