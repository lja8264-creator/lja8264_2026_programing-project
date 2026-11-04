"""A new UDP observation must reach control without a diagnostic timer tick."""
import socket
import time
from types import SimpleNamespace
import pytest
import rclpy
from vehicle_state_interface_msgs.msg import CmdAndPoseVel
from morai_vehicle_interface.vehicle_state_publisher import VehicleStatePublisher
from test_vehicle_state import packet


def test_immediate_typed_state_preserves_real_stamp_and_duplicate_watchdog():
    probe=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);probe.bind(('127.0.0.1',0));port=probe.getsockname()[1];probe.close()
    rclpy.init(args=['--ros-args','-p',f'status_port:={port}','-p','receive_period_s:=0.005'])
    node=VehicleStatePublisher();sender=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);odom=[];state=[]
    node.publisher=SimpleNamespace(publish=odom.append);node.state_publisher=SimpleNamespace(publish=state.append)
    try:
        sender.sendto(packet(stamp=1),('127.0.0.1',port));node.receive()
        assert len(state)==1 and state[0].status==CmdAndPoseVel.VALID
        assert state[0].header==odom[0].header and state[0].pose==odom[0].pose.pose
        first_stamp=state[0].header.stamp;first_rx=node.last_rx
        sender.sendto(packet(stamp=1),('127.0.0.1',port));node.receive()
        assert len(state)==1 and node.last_rx==first_rx and node.duplicate_packets==1
        sender.sendto(packet(stamp=2),('127.0.0.1',port));node.receive()
        assert len(state)==2 and state[-1].header.stamp!=first_stamp
        last_stamp=state[-1].header.stamp;node.last_rx=time.monotonic()-1.
        node.publish_diagnostics()
        assert state[-1].status==CmdAndPoseVel.STALE and state[-1].header.stamp==last_stamp
    finally:sender.close();node.destroy_node();rclpy.shutdown()
