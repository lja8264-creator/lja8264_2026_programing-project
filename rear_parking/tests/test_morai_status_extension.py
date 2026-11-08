"""Test the documented extension without running a ROS node or sending packets."""
import sys
from pathlib import Path
import struct
import pytest


def parser():
    pytest.importorskip('rclpy',reason='Optional ROS parser checks: source rear_parking/ros_env.sh')
    root=Path(__file__).resolve().parents[2]
    for package in ('morai_vehicle_interface','morai_common'):
        sys.path.insert(0,str(root/'src'/package))
    from morai_vehicle_interface.vehicle_state_publisher import parse_status
    return parse_status


def status(length=245,front=12.5):
    packet=bytearray(length);packet[:11]=b'#MoraiInfo$';packet[-2:]=b'\r\n'
    struct.pack_into('<I',packet,11,length-29);packet[36]=4
    struct.pack_into('<6f',packet,53,4.47,1.82,1.45,.88,2.7,.89)
    struct.pack_into('<2f',packet,137,front,-2.)
    return bytes(packet)


def test_245_documented_actual_steer_raw_sign():
    result=parser()(status())['parking_telemetry']
    assert result['front_steer_angle_deg_raw']==12.5
    assert result['rear_steer_angle_deg_raw']==-2.
    assert result['steering_sign_validated'] is False


@pytest.mark.parametrize('length,front',[(181,12.),(245,float('nan')),(245,120.)])
def test_legacy_or_bad_steering_does_not_fabricate_feedback(length,front):
    result=parser()(status(length,front))['parking_telemetry']
    assert 'front_steer_angle_deg_raw' not in result
