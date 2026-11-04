#!/usr/bin/env python3
"""Display independent MORAI camera streams and publish ROS images."""
import json
import socket
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from morai_camera.lane_core import CameraReceiver


class ParkingCameraViewer(Node):
    def __init__(self):
        super().__init__('parking_camera_viewer')
        config = Path(__file__).resolve().parents[1] / 'config/parking_cameras.json'
        self.streams = []
        self.bridge = CvBridge()
        self.front_publisher = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.window = 'MORAI Parking Cameras'
        for camera in json.loads(config.read_text())['cameras']:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
            try:
                sock.bind(('0.0.0.0', camera['port']))
            except OSError:
                sock.close()
                self.close()
                raise
            sock.setblocking(False)
            camera.update(sock=sock, reader=CameraReceiver(), image=None, seen=None, count=0)
            topic = f"/parking/camera/{camera['name']}/image_raw"
            camera['publisher'] = self.create_publisher(Image, topic, qos_profile_sensor_data)
            self.streams.append(camera)
            self.get_logger().info(f"{camera['name']}: UDP {camera['port']} -> {topic}")
        cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window, 1440, 760)
        self.create_timer(.01, self.receive)
        self.create_timer(.05, self.display)
        self.create_timer(5., self.report)

    def receive(self):
        for stream in self.streams:
            latest = None
            deadline = time.monotonic() + .004
            for _ in range(1000):
                try:
                    packet, _ = stream['sock'].recvfrom(65535)
                except BlockingIOError:
                    break
                frame = stream['reader'].feed(packet)
                if frame is not None:
                    latest = frame
                if time.monotonic() > deadline:
                    break
            if latest is not None:
                stream.update(image=latest, seen=time.monotonic(), count=stream['count'] + 1)
                msg = self.bridge.cv2_to_imgmsg(latest, encoding='bgr8')
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'camera_link' if stream['id'] == 1 else f"parking_camera_{stream['id']}"
                stream['publisher'].publish(msg)
                if stream['id'] == 1:
                    self.front_publisher.publish(msg)

    def display(self):
        canvas = np.zeros((760, 1440, 3), np.uint8)
        for index, stream in enumerate(self.streams):
            x, y = (index % 3) * 480, (index // 3) * 380
            age = None if stream['seen'] is None else time.monotonic() - stream['seen']
            live = age is not None and age < .5
            if live:
                canvas[y+20:y+380, x:x+480] = cv2.resize(stream['image'], (480, 360))
            else:
                cv2.putText(canvas, 'WAITING' if age is None else 'STREAM LOST',
                            (x+80, y+190), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 180, 255), 2)
            label = f"{stream['name']} | ID {stream['id']} | UDP {stream['port']}"
            cv2.putText(canvas, label, (x+8, y+16), cv2.FONT_HERSHEY_SIMPLEX, .46, (255,255,255), 1)
        cv2.putText(canvas, 'Reload parking_sensor in MORAI after port changes.',
                    (970, 500), cv2.FONT_HERSHEY_SIMPLEX, .43, (220,220,220), 1)
        cv2.putText(canvas, 'Q / ESC: close viewer', (970, 540), cv2.FONT_HERSHEY_SIMPLEX, .5, (220,220,220), 1)
        cv2.imshow(self.window, canvas)
        if cv2.waitKey(1) & 0xff in (ord('q'), 27) or cv2.getWindowProperty(self.window, cv2.WND_PROP_VISIBLE) < 1:
            self.context.try_shutdown()

    def report(self):
        self.get_logger().info(' | '.join(f"{s['name']}={s['count']} frames" for s in self.streams))

    def close(self):
        for stream in self.streams:
            stream['sock'].close()


def main():
    rclpy.init()
    node = None
    try:
        node = ParkingCameraViewer()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
