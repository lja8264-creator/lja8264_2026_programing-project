"""Opt-in ROS command -> MORAI UDP; preview never sends simulator commands."""
import math
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from vehicle_state_interface_msgs.msg import CmdAndPoseVel, VehicleControl


def control_packet(speed_mps, angle_rad, stop, packet_length, steer_sign=-1,
                   max_steer_deg=36.25):
    """Convert SI commands into the existing MORAI velocity-mode packet."""
    if not all(math.isfinite(x) for x in (speed_mps, angle_rad, max_steer_deg)):
        raise ValueError('Nonfinite command')
    if max_steer_deg <= 0 or packet_length not in (181, 245):
        raise ValueError('Unknown layout or invalid steering limit')
    steering = max(-.6, min(.6, steer_sign*angle_rad/math.radians(max_steer_deg)))
    payload = struct.pack('<BBBfffff', 2, 4, 1 if stop else 2,
                          0. if stop else max(0., speed_mps*3.6),
                          0., 0., 1. if stop else 0., 0. if stop else steering)
    if packet_length == 245:
        payload += struct.pack('<f', 0.)
    return b'#MoraiCtrlCmd$' + struct.pack('<I', len(payload)) + bytes(12) + payload + b'\r\n'


class VehicleCommandBridge(Node):
    def __init__(self):
        super().__init__('vehicle_command_bridge')
        defaults = {'drive_enabled': False, 'sim_ip': '127.0.0.1', 'command_port': 9093,
                    'max_speed_kmh': 3.0, 'max_steer_deg': 36.25, 'steer_sign': -1,
                    'stale_timeout': .3, 'frame_id': 'mgeo_local'}
        self.cfg = {key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
                    for key, value in defaults.items()}
        if not 1 <= self.cfg['command_port'] <= 65535:
            raise ValueError('Invalid command port')
        for key in ('max_speed_kmh', 'max_steer_deg', 'stale_timeout'):
            if not math.isfinite(self.cfg[key]) or self.cfg[key] <= 0:
                raise ValueError('Invalid ' + key)
        if self.cfg['max_speed_kmh'] > 10 or self.cfg['steer_sign'] not in (-1, 1):
            raise ValueError('Speed limit must be <=10km/h; steering sign must be -1 or 1')
        self.state = self.command = None
        self.state_rx = self.command_rx = 0.
        self.active = False
        self.blocked = False
        self.brake_until = 0.
        self.active_map = None
        self.layout = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.create_subscription(CmdAndPoseVel, '/vehicle/state', self.on_state, 10)
        self.create_subscription(VehicleControl, '/vehicle/control_cmd', self.on_command, 10)
        self.create_timer(.05, self.tick)
        self.get_logger().info('UDP command bridge: drive_enabled=' + str(self.cfg['drive_enabled']))

    def on_state(self, msg):
        self.state, self.state_rx = msg, time.monotonic()

    def on_command(self, msg):
        self.command, self.command_rx = msg, time.monotonic()

    def recent(self, stamp):
        sec = stamp.sec + stamp.nanosec / 1e9
        return sec > 0 and abs(self.get_clock().now().nanoseconds/1e9-sec) <= self.cfg['stale_timeout']

    def send(self, speed=0., angle=0., stop=True):
        if self.layout not in (181, 245):
            return
        try:
            data = control_packet(speed, angle, stop, self.layout,
                                  self.cfg['steer_sign'], self.cfg['max_steer_deg'])
            self.sock.sendto(data, (self.cfg['sim_ip'], self.cfg['command_port']))
        except OSError as error:
            self.get_logger().error('UDP send failed: ' + str(error))
            self.active = False

    def tick(self):
        if not self.cfg['drive_enabled']:
            return
        now = time.monotonic()
        s, c = self.state, self.command
        valid = (s is not None and c is not None
                 and s.status == CmdAndPoseVel.VALID
                 and s.status_packet_length in (181, 245)
                 and now-self.state_rx <= self.cfg['stale_timeout']
                 and now-self.command_rx <= self.cfg['stale_timeout']
                 and self.recent(s.header.stamp) and self.recent(c.header.stamp)
                 and s.header.frame_id == c.header.frame_id == self.cfg['frame_id']
                 and s.map_id == c.map_id
                 and (not self.active or s.map_id == self.active_map)
                 and math.isfinite(c.target_speed_mps) and c.target_speed_mps >= 0
                 and math.isfinite(c.steering_tire_angle))
        if valid and not c.active:
            self.blocked = False
        if valid and c.active and not c.stop and not self.blocked:
            self.layout = s.status_packet_length
            self.active_map = s.map_id
            self.active = True
            self.brake_until = 0.
            self.send(min(c.target_speed_mps, self.cfg['max_speed_kmh']/3.6),
                      c.steering_tire_angle, False)
        else:
            if self.active:
                self.blocked = True
                self.active = False
                self.brake_until = now + 1.
                self.get_logger().warning('Stopped: disengaged or stale/invalid state/command')
            if now < self.brake_until:
                self.send()

    def destroy_node(self):
        if self.cfg['drive_enabled'] and (self.active or time.monotonic() < self.brake_until):
            for _ in range(5):
                self.send()
        self.sock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleCommandBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
