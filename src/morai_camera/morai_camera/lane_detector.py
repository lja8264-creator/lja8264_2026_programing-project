"""Existing OpenCV lane filters exposed as an independent ROS 2 image node."""
import json
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .lane_core import LaneDetector


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector')
        self.show=self.declare_parameter('show_window',False,ParameterDescriptor(read_only=True)).value
        self.detector=LaneDetector(controls=False);self.bridge=CvBridge()
        self.last_rx=None;self.stale_reported=False
        self.overlay=self.create_publisher(Image,'/camera/lane_overlay',qos_profile_sensor_data)
        self.bev=self.create_publisher(Image,'/camera/lane_bev',qos_profile_sensor_data)
        self.result=self.create_publisher(String,'/perception/lane_detection',10)
        self.create_subscription(Image,'/camera/image_raw',self.on_image,qos_profile_sensor_data)
        self.create_timer(.1,self.check_stale)

    def on_image(self,msg):
        try:
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            if stamp<=0 or abs(self.get_clock().now().nanoseconds/1e9-stamp)>.5:
                self.result.publish(String(data=json.dumps({'status':'STALE_IMAGE','coordinate_system':'bev_pixels'})))
                return
            frame=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            result,debug=self.detector.process(frame)
        except (CvBridgeError,cv2.error,ValueError) as error:
            self.get_logger().warning('Invalid camera image: '+str(error));return
        self.last_rx=time.monotonic();self.stale_reported=False
        for publisher,image in ((self.overlay,result),(self.bev,debug)):
            output=self.bridge.cv2_to_imgmsg(image,encoding='bgr8');output.header=msg.header;publisher.publish(output)
        def curve(fit):
            if fit is None:return None
            return {'coefficients':fit[0].tolist(),'y_min':int(fit[1]),'y_max':int(fit[2])}
        payload={'stamp':{'sec':msg.header.stamp.sec,'nanosec':msg.header.stamp.nanosec},
                 'frame_id':msg.header.frame_id,'coordinate_system':'bev_pixels',
                 'image_width':frame.shape[1],'image_height':frame.shape[0],
                 'status':self.detector.last_center_status,
                 'left':curve(self.detector.last_fits[0]),'right':curve(self.detector.last_fits[1]),
                 'center':curve(self.detector.center)}
        self.result.publish(String(data=json.dumps(payload)))
        if self.show:
            cv2.imshow('MORAI lane detection',result);cv2.imshow('Bird Eye + Sliding Windows',debug)
            if cv2.waitKey(1)&0xff in (ord('q'),27):self.context.shutdown()

    def check_stale(self):
        if self.last_rx is None or (not self.stale_reported and time.monotonic()-self.last_rx>.3):
            status='WAITING' if self.last_rx is None else 'STALE'
            self.result.publish(String(data=json.dumps({'status':status,'coordinate_system':'bev_pixels',
                                                       'left':None,'right':None,'center':None})))
            if self.last_rx is not None:
                self.detector=LaneDetector(controls=False)
                if self.show:
                    cv2.destroyAllWindows()
                self.stale_reported=True

    def destroy_node(self):
        if self.show:cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=LaneDetectorNode();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
