import struct
import time
from types import SimpleNamespace

import pytest
from morai_navigation.simulator_signal import parse_traffic_status, simulator_permission
from test_traffic_fsm_node import fsm_node


def packet(flags=16, kind=0):
    return b'#TrafficLight$'+struct.pack('<I',16)+bytes(12)+b'C119BS010073'+struct.pack('<hh',kind,flags)+b'\r\n'


def test_decodes_actual_morai_green_packet():
    assert parse_traffic_status(packet())==dict(signal_id='C119BS010073',light_type=0,status=16)


@pytest.mark.parametrize('data',[b'',packet()[:-1],b'x'+packet()[1:],packet()+b'X'])
def test_malformed_packets_are_rejected(data):
    with pytest.raises(ValueError):parse_traffic_status(data)


@pytest.mark.parametrize('kind,flags,maneuver,enabled,expected',[
    (0,16,'left',True,'GO'), (0,16,'left',False,'STOP'),
    (2,16,'left',True,'STOP'), (2,32,'left',False,'GO'),
    (2,33,'left',False,'GO'), (0,1,'straight',True,'STOP'),
    (0,4,'straight',True,'STOP'), (0,16,'straight',False,'GO'),
    (100,16,'straight',True,'UNKNOWN'), (0,-1,'straight',True,'UNKNOWN'),
])
def test_directional_permissions(kind,flags,maneuver,enabled,expected):
    assert simulator_permission(dict(light_type=kind,status=flags),maneuver,enabled)[0]==expected


def test_unlit_packet_decodes_to_unknown():
    assert parse_traffic_status(packet(-1))['status']==-1


def test_only_fresh_matching_simulator_signal_can_confirm_go(fsm_node):
    n=fsm_node;n.signal_source='simulator_udp';n.three_lamp_left=True
    target=SimpleNamespace(signal_ids=('ours',),maneuver='left')
    now=n.get_clock().now().nanoseconds/1e9
    n.simulator_status=dict(signal_id='ours',light_type=0,status=16)
    n.simulator_status_rx=time.monotonic();n.simulator_status_stamp=now-.2
    n.observe_target(target,now-.19)
    n.simulator_status_stamp=now-.01;n.observe_target(target,now)
    assert n.fsm.green_ready and n.fsm.color=='GO'
    n.simulator_status=dict(signal_id='other',light_type=0,status=16)
    n.observe_target(target,now+.01)
    assert n.fsm.color=='UNKNOWN' and not n.fsm.green_ready
    n.simulator_status=dict(signal_id='ours',light_type=0,status=16)
    n.simulator_status_rx=time.monotonic()-1.
    n.observe_target(target,now+.02)
    assert n.fsm.color=='UNKNOWN' and not n.fsm.green_ready
