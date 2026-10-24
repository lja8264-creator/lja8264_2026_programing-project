import csv
import importlib.util
import json
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
CAMERA = ROOT / '__pycache__' / 'camera'
sys.path.insert(0, str(CAMERA))
from linetrack1 import Follower, load_route
import numpy as np


class RouteTests(unittest.TestCase):
    def test_record_udp_and_follow(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'test.csv'
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]; sock.close()
            proc = subprocess.Popen([sys.executable, str(CAMERA/'practice1.py'), 'record',
                '--headless', '--route', str(path), '--status-port', str(port), '--map-name', 'TEST'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            try:
                deadline = time.monotonic()+8
                while not path.exists() and proc.poll() is None and time.monotonic()<deadline:
                    time.sleep(.05)
                self.assertTrue(path.exists(), 'recorder did not start')
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                    for i in range(15):
                        packet = bytearray(181); packet[:11] = b'#MoraiInfo$'
                        struct.pack_into('<I', packet, 11, 152)
                        struct.pack_into('<Q', packet, 27, i+1)
                        struct.pack_into('<f', packet, 37, 5.)
                        struct.pack_into('<i', packet, 41, 1)
                        struct.pack_into('<ff', packet, 77, float(i)*.6, 10.)
                        struct.pack_into('<f', packet, 97, 0.)
                        packet[-2:] = b'\r\n'
                        sender.sendto(packet, ('127.0.0.1', port)); time.sleep(.07)
                proc.send_signal(signal.SIGINT)
                log = proc.communicate(timeout=5)[0]
                self.assertEqual(proc.returncode, 0, log)
            finally:
                if proc.poll() is None: proc.kill(); proc.communicate()
            route = load_route(path)
            self.assertGreaterEqual(len(route), 10)
            meta = json.loads(path.with_suffix('.csv.json').read_text())
            self.assertEqual(meta['map_name'], 'TEST')
            self.assertFalse(meta['record_fault'])
            follower = Follower(route)
            speed, steer, stop = follower.command(np.array([0.,10.,0.,0.]), 1, .05)
            self.assertGreater(speed, 0); self.assertFalse(stop)
            self.assertTrue(Follower(route).command(np.array([0.,10.,0.,0.]), 2, .05)[2])
            self.assertTrue(Follower(route).command(np.array([0.,20.,0.,0.]), 1, .05)[2])

    def test_rviz_topics(self):
        from route_rviz import RouteView
        from nav_msgs.msg import Path as RosPath
        from visualization_msgs.msg import MarkerArray
        import rclpy
        from rclpy.qos import QoSProfile, DurabilityPolicy
        view = RouteView(open_window=False)
        node = rclpy.create_node('route_test_reader')
        received = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions = [node.create_subscription(RosPath, '/morai_demo/route',
                          lambda msg: received.update(path=msg), qos),
                         node.create_subscription(MarkerArray, '/morai_demo/markers',
                          lambda msg: received.update(markers=msg), qos)]
        try:
            points = np.array([[1000.,2000.],[1001.,2000.]])
            deadline = time.monotonic()+5
            while len(received)<2 and time.monotonic()<deadline:
                view.update(points, np.array([1000.,2000.,0.,0.]), None, False, 'STOP')
                rclpy.spin_once(node, timeout_sec=.1)
            self.assertEqual(len(received), 2)
            self.assertEqual(received['path'].header.frame_id, 'morai_route_view')
            self.assertEqual(received['path'].poses[0].pose.position.x, 0.)
            self.assertEqual(received['path'].poses[1].pose.position.x, 1.)
            self.assertEqual(received['markers'].markers[0].color.r, 1.)
        finally:
            node.destroy_node(); view.close()

if __name__ == '__main__': unittest.main()
