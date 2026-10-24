"""Packet and ROS/UDP integration tests; never contact a MORAI command port."""
import math
import socket
import struct
import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor

from morai_vehicle_interface.vehicle_state_node import (
    VehicleStateNode, parse_status, transform_state,
)


def packet(length=245, stamp=1, map_id=1):
    data = bytearray(length)
    data[:11] = b'#MoraiInfo$'
    struct.pack_into('<I', data, 11, length - 29)
    struct.pack_into('<Q', data, 27, stamp)
    struct.pack_into('<f', data, 37, 36.0)
    struct.pack_into('<i', data, 41, map_id)
    struct.pack_into('<6f', data, 77, 10., 20., 3., 0., 0., 90.)
    data[-2:] = b'\r\n'
    return data


@pytest.mark.parametrize('length', [181, 245])
def test_packet_units_and_validation(length):
    raw = packet(length)
    parsed = parse_status(raw)
    assert parsed['speed'] == pytest.approx(10.)
    assert parsed['pose'] == (10., 20., 3., 0., 0., 90.)
    assert parse_status(raw[:-1]) is None
    raw[0] = 0
    assert parse_status(raw) is None
    raw = packet(length)
    struct.pack_into('<f', raw, 77, float('nan'))
    assert parse_status(raw) is None
    raw = packet(length)
    struct.pack_into('<I', raw, 11, 0)
    assert parse_status(raw) is None


def test_rigid_coordinate_transform():
    position, quaternion = transform_state((10., 20., 3., 0., 0., 90.), (1., 2., 4.), 90.)
    assert position == pytest.approx((-19., 12., 7.))
    assert quaternion == pytest.approx((0., 0., 1., 0.), abs=1e-7)


def test_udp_to_ros_and_communication_faults():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    rclpy.init(args=['--ros-args', '-p', f'status_port:={port}', '-p', 'stale_timeout:=0.1'])
    receiver = None
    reader = None
    executor = SingleThreadedExecutor()
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    odom, status = [], []
    try:
        receiver = VehicleStateNode()
        reader = rclpy.create_node('vehicle_state_test_reader')
        subs = [reader.create_subscription(Odometry, '/localization/kinematic_state', odom.append, 10),
                reader.create_subscription(DiagnosticArray, '/vehicle/status', status.append, 10)]
        executor.add_node(receiver)
        executor.add_node(reader)

        def spin(seconds, send=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if send is not None:
                    sender.sendto(send, ('127.0.0.1', port))
                executor.spin_once(timeout_sec=.01)

        spin(.6)
        assert any(m.status[0].message == 'WAITING_FOR_UDP' for m in status)
        assert not odom
        sender.sendto(b'invalid', ('127.0.0.1', port))
        # Unique simulator timestamps are needed for genuinely fresh samples.
        for stamp in range(1, 30):
            spin(.025, packet(stamp=stamp))
        assert odom
        msg = odom[-1]
        assert msg.header.frame_id == 'morai_local'
        assert msg.child_frame_id == 'base_link'
        assert msg.pose.pose.position.x == pytest.approx(10.)
        assert msg.pose.pose.position.y == pytest.approx(20.)
        assert msg.twist.twist.linear.x == pytest.approx(10.)
        assert msg.pose.pose.orientation.z == pytest.approx(math.sqrt(.5))
        assert any(m.status[0].message == 'RECEIVING' for m in status)
        spin(.4)
        count = len(odom)
        spin(.3, packet(stamp=29))
        assert len(odom) == count  # Duplicates never refresh or republish state.
        assert status[-1].status[0].message.startswith('STALE')
        spin(.3, packet(stamp=30, map_id=2))
        assert 'Map changed' in status[-1].status[0].message
        spin(.3, packet(stamp=31, map_id=1))
        assert len(odom) == count  # Map faults remain latched until restart.
        assert 'Map changed' in status[-1].status[0].message
        assert receiver.invalid >= 1
    finally:
        sender.close()
        if reader is not None:
            reader.destroy_node()
        if receiver is not None:
            receiver.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
