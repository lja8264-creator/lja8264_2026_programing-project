import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from morai_lidar_perception.lidar_obstacle_detector import LidarObstacleDetector


def cloud(node,stamp,offset=.08):
    header=Header();header.frame_id='base_link';ns=round(stamp*1e9);header.stamp.sec=ns//10**9;header.stamp.nanosec=ns%10**9
    fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(('x','y','z','time'))]
    return point_cloud2.create_cloud(header,fields,np.array([[10.,0.,1.,offset]],np.float32))


@pytest.fixture
def detector():
    rclpy.init(args=['--ros-args','-p','deskew_enabled:=true'],domain_id=98)
    node=LidarObstacleDetector();now=node.get_clock().now().nanoseconds/1e9
    try:yield node,now
    finally:node.destroy_node();rclpy.shutdown()


def poses(node,times):
    for stamp in times:node.poses.add(stamp,[0.,0.,0.],[0.,0.,0.,1.])


def test_new_uncovered_scan_does_not_starve_previous_ready_scan(detector):
    node,now=detector;poses(node,[now-.3,now-.2,now-.1,now])
    ready=cloud(node,now-.15);pending=cloud(node,now-.05)
    node.on_cloud(ready);node.on_cloud(pending)
    assert node.pose_ready_snapshot()[0] is ready
    assert node.latest is pending and node.pose_ready_selections==1
    poses(node,[now+.1])
    assert node.pose_ready_snapshot()[0] is pending


def test_waiting_for_pose_skips_full_decode_and_detection(detector,monkeypatch):
    node,now=detector;poses(node,[now-.1,now]);node.on_cloud(cloud(node,now-.02))
    import morai_lidar_perception.lidar_obstacle_detector as module
    monkeypatch.setattr(module,'detect',lambda *a:pytest.fail('No detection before pose coverage'))
    original=module.point_cloud2.read_points;fields=[]
    def read(*args,**kw):fields.append(kw['field_names']);return original(*args,**kw)
    monkeypatch.setattr(module.point_cloud2,'read_points',read)
    node.tick()
    assert node.waiting_scans==1 and node.processed_key is None
    assert fields and all(names==('time',) for names in fields)


def test_queue_is_bounded_and_never_reprocesses_older_than_completed_scan(detector):
    node,now=detector;poses(node,[now-.3,now-.2,now-.1,now])
    for i in range(10):node.on_cloud(cloud(node,now-.2+i*.01))
    assert len(node.pending_scans)==3
    chosen=node.pose_ready_snapshot()[0];node.processed_key=(chosen.header.frame_id,chosen.header.stamp.sec,chosen.header.stamp.nanosec)
    assert node.pose_ready_snapshot()[0] is node.latest


def test_pose_gap_and_invalid_point_times_are_not_hidden_by_older_scan(detector):
    node,now=detector;poses(node,[now-.4,now-.3,now])
    node.on_cloud(cloud(node,now-.35,0.))
    invalid=cloud(node,now-.1);node.on_cloud(invalid)
    assert node.pose_ready_snapshot()[0] is invalid
    invalid=cloud(node,now-.05,float('nan'));node.on_cloud(invalid)
    assert node.pose_ready_snapshot()[0] is invalid


@pytest.mark.parametrize('fault',['future','missing_stamp','bad_layout'])
def test_new_invalid_scan_is_not_hidden_by_ready_older_scan(detector,fault):
    node,now=detector;poses(node,[now-.3,now-.2,now-.1,now])
    node.on_cloud(cloud(node,now-.15));bad=cloud(node,now-.05)
    if fault=='future':bad=cloud(node,now+1.)
    if fault=='missing_stamp':bad.header.stamp.sec=0;bad.header.stamp.nanosec=0
    if fault=='bad_layout':bad.row_step=0
    node.on_cloud(bad)
    assert node.pose_ready_snapshot()[0] is bad
