"""MORAI camera UDP fragments -> standard ROS Image; no vehicle UDP socket."""
import json
import socket
import time

from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .lane_core import CameraReceiver


class CameraReceiverNode(Node):
    def __init__(self):
        super().__init__('camera_receiver')
        params={'bind_ip':'0.0.0.0','camera_port':9092,'frame_id':'camera_link'}
        cfg={k:self.declare_parameter(k,v,ParameterDescriptor(read_only=True)).value for k,v in params.items()}
        if not 1<=cfg['camera_port']<=65535:raise ValueError('Invalid camera port')
        self.frame=cfg['frame_id'];self.reader=CameraReceiver();self.bridge=CvBridge()
        self.last_frame=None;self.last_frame_id=None;self.count=0
        self.publisher=self.create_publisher(Image,'/camera/image_raw',qos_profile_sensor_data)
        self.status_pub=self.create_publisher(String,'/camera/status',10)
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,4*1024*1024)
        try:self.sock.bind((cfg['bind_ip'],cfg['camera_port']))
        except OSError:
            self.sock.close();raise
        self.sock.setblocking(False)
        self.create_timer(.01,self.receive);self.create_timer(.5,self.status)
        self.get_logger().info(f"Camera UDP {cfg['bind_ip']}:{cfg['camera_port']} -> /camera/image_raw")

    def receive(self):
        latest=None
        for _ in range(1000):
            try:packet,_=self.sock.recvfrom(65535)
            except BlockingIOError:break
            frame=self.reader.feed(packet)
            if frame is not None and self.reader.frame_id!=self.last_frame_id:
                latest=frame;self.last_frame_id=self.reader.frame_id
        if latest is None:return
        self.last_frame=time.monotonic();self.count+=1
        msg=self.bridge.cv2_to_imgmsg(latest,encoding='bgr8')
        msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id=self.frame
        self.publisher.publish(msg)

    def status(self):
        age=None if self.last_frame is None else time.monotonic()-self.last_frame
        state='WAITING' if age is None else ('RECEIVING' if age<=.3 else 'STALE')
        self.status_pub.publish(String(data=json.dumps({'status':state,'frames':self.count,'age_seconds':age})))

    def destroy_node(self):
        self.sock.close();return super().destroy_node()


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=CameraReceiverNode();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
