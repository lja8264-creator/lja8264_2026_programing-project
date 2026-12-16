"""Verify subscriber decoding, ROS delivery, and freshness checks."""

import math
import time

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor

from morai_vehicle_interface.vehicle_state_subscriber import (
    VehicleStateSubscriber, decode_state,
)


def sample():
    msg = Odometry()
    msg.header.frame_id = 'morai_local'
    msg.child_frame_id = 'base_link'
    msg.pose.pose.position.x = 10.0
    msg.pose.pose.position.y = 20.0
    msg.pose.pose.orientation.z = math.sqrt(.5)
    msg.pose.pose.orientation.w = math.sqrt(.5)
    msg.twist.twist.linear.x = 3.0
    return msg


def test_heading_and_invalid_values():
    msg = sample()
    state = decode_state(msg)
    assert state['yaw'] == pytest.approx(math.pi / 2)
    assert state['speed_mps'] == 3.0
    assert state['x'] == 10.0
    msg.pose.pose.position.x = float('nan')
    with pytest.raises(ValueError):
        decode_state(msg)
    msg = sample()
    msg.pose.pose.orientation.z = msg.pose.pose.orientation.w = 0.0
    with pytest.raises(ValueError):
        decode_state(msg)


def test_ros_subscription_stale_duplicates_and_recovery():
    rclpy.init(args=[])
    reader = VehicleStateSubscriber()
    source = rclpy.create_node('test_vehicle_state_source')
    publisher = source.create_publisher(Odometry, '/localization/kinematic_state', 10)
    executor = SingleThreadedExecutor()
    executor.add_node(reader)
    executor.add_node(source)

    def spin(seconds, msg=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if msg is not None:
                publisher.publish(msg)
            executor.spin_once(timeout_sec=.01)

    def publish_fresh():
        msg = sample()
        msg.header.stamp = source.get_clock().now().to_msg()
        spin(.05, msg)
        return msg

    try:
        assert reader.health()[0] == 'WAITING'
        end = time.monotonic() + 3
        while publisher.get_subscription_count() == 0 and time.monotonic() < end:
            spin(.02)
        assert publisher.get_subscription_count() > 0
        msg = publish_fresh()
        assert reader.health()[0] == 'OK'
        assert reader.state['y'] == 20.0
        spin(.4, msg)
        assert reader.health()[0] == 'STALE'
        publish_fresh()
        assert reader.health()[0] == 'OK'
        invalid = sample()
        invalid.pose.pose.position.x = float('inf')
        spin(.05, invalid)
        assert reader.health()[0] == 'INVALID'
        publish_fresh()
        assert reader.health()[0] == 'OK'
        old = sample()
        old.header.stamp.sec = 1
        spin(.05, old)
        assert reader.health()[0] == 'STALE'
    finally:
        reader.destroy_node()
        source.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
