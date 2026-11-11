"""True Camera-5 identity, geometry and shared-input preservation."""
import json,socket,struct,time
from pathlib import Path
import cv2
import numpy as np
import pytest
from camera5_projection import Camera5Projection
from camera5_share import MAGIC,mirroring_socket_class
from camera5_node import Camera5LaneNode,load_roi,save_roi
from core import Settings,camera_pose,center_path
from test_center_follow import isolated_ros,args

HERE=Path(__file__).resolve().parent


def test_camera5_packet_copy_keeps_original_data_and_kernel_timestamp():
    class Tap:
        destination_port=9213
        def sendto(self,data,address):self.data=data;self.address=address
    original=socket.socket;tap=Tap()
    with original(socket.AF_INET,socket.SOCK_DGRAM)as server,original(socket.AF_INET,socket.SOCK_DGRAM)as sender:
        server.bind(('127.0.0.1',0));port=server.getsockname()[1]
        server.setsockopt(socket.SOL_SOCKET,getattr(socket,'SO_TIMESTAMPNS',35),1)
        Mirror=mirroring_socket_class(original,tap,port)
        with Mirror(socket.AF_INET,socket.SOCK_DGRAM,fileno=server.detach())as wrapped:
            wrapped.settimeout(1.);sender.sendto(b'camera5-packet',('127.0.0.1',port))
            data,ancillary,flags,address=wrapped.recvmsg(1024,socket.CMSG_SPACE(16))
    assert data==b'camera5-packet'and ancillary
    assert tap.data[:4]==MAGIC and tap.data[12:]==data
    assert 0<=time.time()-struct.unpack_from('<d',tap.data,4)[0]<1.
    assert tap.address==('127.0.0.1',9213)


def test_camera5_roi_is_separate_and_rejects_camera1_file(tmp_path):
    points=[[.1,.55],[.9,.55],[1.,1.],[0.,1.]];file=tmp_path/'roi.json'
    save_roi(file,{'1.333333':points});assert json.loads(file.read_text())['camera_id']==5
    np.testing.assert_allclose(load_roi(file)['1.333333'],points)
    data=json.loads(file.read_text());data['camera_id']=1;file.write_text(json.dumps(data))
    with pytest.raises(ValueError):load_roi(file)


def test_camera5_intrinsics_and_mount_are_not_camera1():
    for file,w,h,f in [('camera5_sensor.json',640,480,320.),('camera5_sensor_1080p.json',1920,1080,960.)]:
        p=Camera5Projection(HERE/'config'/file);p.prepare(h,w)
        assert p.camera.intrinsic[0,0]==pytest.approx(f)
        np.testing.assert_allclose(p.camera.position,[1.776,-.025,1.094])
        assert p.metadata(h,w)['camera_id']==5
        np.testing.assert_allclose(camera_pose(HERE/'config'/file,5),[1.776,-.025,0.])


def test_camera5_detector_uses_actual_camera5_and_rejects_camera1_images(isolated_ros):
    from std_msgs.msg import String
    node=Camera5LaneNode()
    class Capture:
        def publish(self,msg):self.msg=msg
    capture=Capture();node.result=capture
    p=node.projection;h,w=480,640;frame=np.full((h,w,3),45,np.uint8)
    for y,col in [(1.75,(220,220,220)),(-1.75,(0,210,220))]:
        ground=np.array([[p.camera.position[0]+d,p.camera.position[1]+y+edge]
            for d,edge in [(.8,-.05),(25.,-.05),(25.,.05),(.8,.05)]])
        pixels,_=p.camera.project(ground);cv2.fillPoly(frame,[np.rint(pixels).astype(np.int32)],col)
    msg=node.bridge.cv2_to_imgmsg(frame,encoding='bgr8');msg.header.frame_id='Camera-5'
    try:
        for _ in range(4):msg.header.stamp=node.get_clock().now().to_msg();node.on_image(msg)
        data=json.loads(capture.msg.data)
        assert data['frame_id']=='Camera-5'and data['bev']['camera_id']==5
        assert data['status']=='detected'
        now=node.get_clock().now().nanoseconds/1e9
        path=center_path(data,camera_pose(data['bev']['sensor_file'],5),now,Settings(camera_id=5))
        assert path['width_m']==pytest.approx(3.5,abs=.2)
        with pytest.raises(ValueError,match='CAMERA_1_BEV_REQUIRED'):
            center_path(data,[0,0,0],now,Settings(camera_id=1))
        last=node.last_rx;msg.header.frame_id='Camera-1';node.on_image(msg);assert node.last_rx==last
        node.select_camera1_resolution(1080,1920)
        assert node.projection.camera_id==5 and node.projection.camera.width==1920
        assert node.count_publishers('/vehicle/control_cmd')==0
    finally:node.destroy_node()


def test_camera5_input_subscribes_to_isolated_topics(isolated_ros,tmp_path):
    from app import Inputs
    settings=args(tmp_path);settings.camera_id=5
    node=Inputs('camera5_isolation_test',settings)
    try:
        topics=[s.topic_name for s in node.subscriptions]
        assert '/camera5/lane_detection'in topics and '/perception/lane_detection'not in topics
        assert node.prefix=='/camera5_test'and node.cfg.camera_id==5
    finally:node.destroy_node()


def test_shared_receiver_preserves_capture_time_and_rejects_old_copy(isolated_ros):
    from camera5_receiver import Camera5Receiver
    import rclpy
    # Port is selected dynamically; tests never touch live MORAI camera ports.
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as probe:
        probe.bind(('127.0.0.1',0));port=probe.getsockname()[1]
    from rclpy.parameter import Parameter
    original=Camera5Receiver.declare_parameter
    def declare(self,name,value,*extra,**kwargs):
        return original(self,name,port if name=='camera_port'else True if name=='shared_tap'else value,*extra,**kwargs)
    from unittest.mock import patch
    with patch.object(Camera5Receiver,'declare_parameter',declare):node=Camera5Receiver()
    class Capture:
        def __init__(self):self.messages=[]
        def publish(self,msg):self.messages.append(msg)
    capture=Capture();node.publisher=capture
    _,jpg=cv2.imencode('.jpg',np.zeros((480,640,3),np.uint8));payload=jpg.tobytes()
    def packet(identity,stamp):
        raw=b'MOR'+identity+struct.pack('<II',0,len(payload))+payload+b'EI'
        return MAGIC+struct.pack('<d',stamp)+raw
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM)as sender:
            stamp=time.time()-.1;sender.sendto(packet(b'12345678',stamp),('127.0.0.1',port));node.receive()
            assert len(capture.messages)==1
            msg=capture.messages[0];assert msg.header.frame_id=='Camera-5'
            assert msg.header.stamp.sec+msg.header.stamp.nanosec/1e9==pytest.approx(stamp,abs=1e-6)
            sender.sendto(packet(b'12345679',time.time()-1.),('127.0.0.1',port));node.receive()
            assert len(capture.messages)==1
    finally:node.destroy_node()
