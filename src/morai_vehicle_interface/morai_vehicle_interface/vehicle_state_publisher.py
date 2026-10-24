"""Receive MORAI Ego Vehicle Status UDP and publish ROS 2 vehicle state."""

import math
import socket
import struct
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from vehicle_state_interface_msgs.msg import CmdAndPoseVel


def parse_status(packet):
    """Decode the 181/245-byte layouts used by this MORAI installation.

    Position is simulator-local metres, Euler angles degrees, and speed km/h.
    The raw simulator timestamp is used only to reject duplicate samples.
    """
    if len(packet) not in (181, 245):
        return None
    if packet[:11] != b'#MoraiInfo$' or packet[-2:] != b'\r\n':
        return None
    if struct.unpack_from('<I', packet, 11)[0] != len(packet) - 29:
        return None
    speed = struct.unpack_from('<f', packet, 37)[0] / 3.6
    pose = struct.unpack_from('<6f', packet, 77)
    if not all(math.isfinite(value) for value in (*pose, speed)):
        return None
    return {
        'timestamp': packet[27:35],
        'map_id': struct.unpack_from('<i', packet, 41)[0],
        'pose': pose,
        'speed': speed,
        'packet_length': len(packet),
    }


def transform_state(pose, offset, yaw_offset):
    """Apply a rigid yaw/translation transform and return position/quaternion."""
    x, y, z, roll, pitch, heading = pose
    angle = math.radians(yaw_offset)
    c, s = math.cos(angle), math.sin(angle)
    position = (c*x - s*y + offset[0], s*x + c*y + offset[1], z + offset[2])
    roll, pitch, yaw = map(math.radians, (roll, pitch, heading + yaw_offset))
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    quaternion = (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
                  cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)
    return position, quaternion


class VehicleStatePublisher(Node):
    """Publish received state only; report missing/stale input separately."""

    def __init__(self):
        super().__init__('vehicle_state_publisher')
        defaults = {
            'bind_ip': '0.0.0.0', 'status_port': 9094,
            'frame_id': 'morai_local', 'child_frame_id': 'base_link',
            'offset_x': 0.0, 'offset_y': 0.0, 'offset_z': 0.0,
            'yaw_offset_deg': 0.0, 'stale_timeout': 0.3, 'publish_tf': False,
        }
        self.config = {
            key: self.declare_parameter(
                key, value, ParameterDescriptor(read_only=True)).value
            for key, value in defaults.items()
        }
        cfg = self.config
        if not 1 <= cfg['status_port'] <= 65535:
            raise ValueError('status_port must be between 1 and 65535')
        for key in ('offset_x', 'offset_y', 'offset_z', 'yaw_offset_deg', 'stale_timeout'):
            if not math.isfinite(cfg[key]):
                raise ValueError(key + ' must be finite')
        if cfg['stale_timeout'] <= 0:
            raise ValueError('stale_timeout must be positive')
        if not cfg['frame_id'] or not cfg['child_frame_id'] or cfg['frame_id'] == cfg['child_frame_id']:
            raise ValueError('Frame names must be nonempty and distinct')
        self.publisher = self.create_publisher(Odometry, '/localization/kinematic_state', 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/vehicle/status', 10)
        self.tf = TransformBroadcaster(self) if cfg['publish_tf'] else None
        self.state_publisher = self.create_publisher(CmdAndPoseVel, '/vehicle/state', 10)
        self.last_odometry = None
        self.packet_length = 0
        self.last_rx = None
        self.last_timestamp = None
        self.map_id = None
        self.fault = None
        self.received = 0
        self.invalid = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((cfg['bind_ip'], cfg['status_port']))
        except OSError as error:
            self.sock.close()
            raise RuntimeError(
                f"Cannot bind UDP {cfg['bind_ip']}:{cfg['status_port']}: {error}. "
                'Close any other MORAI status receiver using this port.') from error
        self.sock.setblocking(False)
        self.create_timer(0.02, self.receive)
        self.create_timer(0.1, self.publish_diagnostics)
        self.get_logger().info(
            f"Listening on UDP {cfg['bind_ip']}:{cfg['status_port']}; "
            f"frame={cfg['frame_id']}; no vehicle commands are sent.")

    def receive(self):
        """Drain bounded input, publishing the newest valid sample this tick."""
        latest = None
        for _ in range(100):
            try:
                packet, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            data = parse_status(packet)
            if data is None:
                self.invalid += 1
                continue
            if self.map_id is None:
                self.map_id = data['map_id']
            if data['map_id'] != self.map_id:
                if self.fault is None:
                    self.fault = 'Map changed; verify coordinate alignment and restart node'
                    self.get_logger().error(self.fault)
                latest = None
            if self.fault is not None or data['timestamp'] == self.last_timestamp:
                continue
            self.last_timestamp = data['timestamp']
            self.last_rx = time.monotonic()
            self.received += 1
            latest = data
        if latest is None or self.fault is not None:
            return
        cfg = self.config
        position, quaternion = transform_state(
            latest['pose'], [cfg['offset_x'], cfg['offset_y'], cfg['offset_z']],
            cfg['yaw_offset_deg'])
        msg = Odometry()
        # ROS receipt time, not a claim of simulator/ROS clock synchronization.
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = cfg['frame_id']
        msg.child_frame_id = cfg['child_frame_id']
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = position
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion
        msg.twist.twist.linear.x = latest['speed']
        self.last_odometry = msg
        self.packet_length = latest['packet_length']
        self.publisher.publish(msg)
        if self.tf is not None:
            transform = TransformStamped()
            transform.header = msg.header
            transform.child_frame_id = msg.child_frame_id
            t = transform.transform.translation
            t.x, t.y, t.z = position
            transform.transform.rotation = q
            self.tf.sendTransform(transform)

    def publish_diagnostics(self):
        """Keep communication health available even when no UDP data arrives."""
        age = None if self.last_rx is None else time.monotonic() - self.last_rx
        state = DiagnosticStatus(name='morai_vehicle_state', hardware_id='MORAI Ego Vehicle')
        if self.fault:
            state.level, state.message = DiagnosticStatus.ERROR, self.fault
        elif age is None:
            state.level, state.message = DiagnosticStatus.WARN, 'WAITING_FOR_UDP'
        elif age > self.config['stale_timeout']:
            state.level, state.message = DiagnosticStatus.ERROR, 'STALE: vehicle status lost'
        else:
            state.level, state.message = DiagnosticStatus.OK, 'RECEIVING'
        fields = {'map_id': self.map_id, 'received_packets': self.received,
                  'invalid_packets': self.invalid, 'status_age_seconds': age}
        state.values = [KeyValue(key=key, value=str(value)) for key, value in fields.items()]
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [state]
        self.diagnostics.publish(msg)
        state_msg = CmdAndPoseVel()
        state_msg.header.frame_id = self.config['frame_id']
        state_msg.child_frame_id = self.config['child_frame_id']
        if self.last_odometry is not None:
            # Preserve observation time when reporting stale or invalid state.
            state_msg.header = self.last_odometry.header
            state_msg.pose = self.last_odometry.pose.pose
            state_msg.twist = self.last_odometry.twist.twist
        state_msg.map_id = self.map_id if self.map_id is not None else -1
        state_msg.status_packet_length = self.packet_length
        if self.fault:
            state_msg.status = CmdAndPoseVel.MAP_CHANGED
        elif age is None:
            state_msg.status = CmdAndPoseVel.WAITING_FOR_DATA
        elif age > self.config['stale_timeout']:
            state_msg.status = CmdAndPoseVel.STALE
        else:
            state_msg.status = CmdAndPoseVel.VALID
        state_msg.status_message = state.message
        self.state_publisher.publish(state_msg)

    def destroy_node(self):
        """Release the UDP port when the node stops."""
        self.sock.close()
        return super().destroy_node()


def main(args=None):
    """Run the ROS 2 vehicle-state receiver."""
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleStatePublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
