"""Existing OpenCV lane filters exposed as an independent ROS 2 image node."""
import json
import time
from pathlib import Path

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .lane_core import LaneDetector
from .lane_projection import LaneProjection


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector')
        defaults = dict(show_window=False, image_topic='/camera/image_raw', sensor_file=str(
            Path(get_package_share_directory('morai_camera')) / 'config/camera1_sensor.json'),
            bev_near_m=.8, bev_far_m=5.6, bev_width_m=6.4, ground_z=0.)
        cfg={k:self.declare_parameter(k,v,ParameterDescriptor(read_only=True)).value for k,v in defaults.items()}
        self.show=cfg['show_window']
        self.projection=LaneProjection(cfg['sensor_file'],cfg['bev_near_m'],cfg['bev_far_m'],
                                       cfg['bev_width_m'],cfg['ground_z'])
        self.detector=LaneDetector(projection=self.projection);self.bridge=CvBridge()
        self.last_rx=None;self.stale_reported=False
        self.overlay=self.create_publisher(Image,'/camera/lane_overlay',qos_profile_sensor_data)
        self.bev=self.create_publisher(Image,'/camera/lane_bev',qos_profile_sensor_data)
        self.debug=self.create_publisher(Image,'/camera/lane_debug',qos_profile_sensor_data)
        self.result=self.create_publisher(String,'/perception/lane_detection',10)
        self.create_subscription(Image,cfg['image_topic'],self.on_image,qos_profile_sensor_data)
        self.create_timer(.1,self.check_stale)
        self.windows=['MORAI lane detection - Camera 1','Camera 1 - Bird Eye View','Bird Eye + Sliding Windows']
        if self.show:
            for name in self.windows:
                cv2.namedWindow(name,cv2.WINDOW_NORMAL)
                cv2.resizeWindow(name,1280 if name==self.windows[2] else 800,520 if name==self.windows[2] else 600)
            self.create_timer(.04,self.update_windows)
        self.get_logger().info(f"Camera 1 calibration: {cfg['sensor_file']}; BEV {cfg['bev_near_m']}-{cfg['bev_far_m']} m")

    def on_image(self,msg):
        try:
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            if stamp<=0 or abs(self.get_clock().now().nanoseconds/1e9-stamp)>.5:
                self.result.publish(String(data=json.dumps({'status':'STALE_IMAGE','coordinate_system':'bev_pixels',
                                                           'left':None,'right':None,'center':None})))
                return
            frame=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            result,debug=self.detector.process(frame)
        except (CvBridgeError,cv2.error,ValueError) as error:
            self.get_logger().warning('Invalid camera image: '+str(error));return
        self.last_rx=time.monotonic();self.stale_reported=False
        for publisher,image in ((self.overlay,result),(self.bev,self.detector.last_bev),(self.debug,debug)):
            output=self.bridge.cv2_to_imgmsg(image,encoding='bgr8');output.header=msg.header;publisher.publish(output)
        def curve(fit):
            if fit is None:return None
            return {'coefficients':fit[0].tolist(),'y_min':int(fit[1]),'y_max':int(fit[2])}
        payload={'stamp':{'sec':msg.header.stamp.sec,'nanosec':msg.header.stamp.nanosec},
                 'frame_id':msg.header.frame_id,'coordinate_system':'bev_pixels',
                 'image_width':frame.shape[1],'image_height':frame.shape[0],
                 'bev':self.projection.metadata(*frame.shape[:2]),
                 'status':self.detector.last_center_status,
                 'left':curve(self.detector.last_fits[0]),'right':curve(self.detector.last_fits[1]),
                 'center':curve(self.detector.center)}
        self.result.publish(String(data=json.dumps(payload)))
        if self.show:
            for name,picture in zip(self.windows,(result,self.detector.last_bev,debug)):
                cv2.imshow(name,picture)

    def update_windows(self):
        if self.last_rx is None or time.monotonic()-self.last_rx>.3:
            canvas=np.zeros((480,640,3),np.uint8)
            text='WAITING FOR CAMERA 1' if self.last_rx is None else 'CAMERA 1 STREAM LOST'
            cv2.putText(canvas,text,(35,230),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,210,255),2)
            for name in self.windows:cv2.imshow(name,canvas)
        if cv2.waitKey(1)&0xff in (ord('q'),27) or any(
                cv2.getWindowProperty(name,cv2.WND_PROP_VISIBLE)<1 for name in self.windows):
            self.context.try_shutdown()

    def check_stale(self):
        if self.last_rx is None or (not self.stale_reported and time.monotonic()-self.last_rx>.3):
            status='WAITING' if self.last_rx is None else 'STALE'
            self.result.publish(String(data=json.dumps({'status':status,'coordinate_system':'bev_pixels',
                                                       'left':None,'right':None,'center':None})))
            if self.last_rx is not None:
                self.detector=LaneDetector(projection=self.projection)
                self.stale_reported=True

    def destroy_node(self):
        if self.show:
            for name in self.windows:cv2.destroyWindow(name)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=LaneDetectorNode();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
