import copy
import json
import math
import struct
import pytest
from morai_camera.parking_transport import parking_packet
from parking_rl import udp_watchdog
from parking_rl.model import Actuator, State, integrate
from parking_rl.steering_contract import audit_record
from test_udp_speed_contract import run_child


@pytest.mark.parametrize('degrees', [36.25, 45., 60.])
@pytest.mark.parametrize('fraction', [-1., -.5, .25, 1.])
def test_virtual_front_wheel_angle_and_normalized_wire_use_the_same_maximum(config, degrees, fraction):
    vehicle = copy.deepcopy(config['vehicle']); maximum = vehicle['max_steer'] = math.radians(degrees)
    target = fraction * maximum
    packet = parking_packet(.2, target, 2, False, 245, max_steer=maximum)
    wire = struct.unpack_from('<BBBfffff', packet, 30)[-1]
    assert -wire * maximum == pytest.approx(target)
    state = State(gear=-1); actuator = Actuator(vehicle)
    for _ in range(1000): actuator.update(state, target, 0., .01)
    assert state.steer == pytest.approx(target)
    state.speed = -.2; start = state.yaw
    integrate(state, state.speed, state.steer, 1., vehicle['wheelbase'])
    assert state.yaw - start == pytest.approx(-.2 * math.tan(-wire * maximum) / vehicle['wheelbase'])


@pytest.mark.parametrize('degrees', [36.25, 45., 60.])
def test_child_normal_and_braked_packets_keep_the_configured_steering_scale(monkeypatch, tmp_path, degrees):
    maximum = math.radians(degrees)
    packets, replies = run_child(monkeypatch, tmp_path, .2, .5, maximum*.75, maximum)
    assert packets and not any('fault' in r for r in replies)
    fields = [struct.unpack_from('<BBBfffff', p, 30) for p in packets]
    assert fields[0][2] == 2 and fields[-1][2] == 1
    assert all(f[-1] == pytest.approx(-.75) for f in fields)
    assert fields[-1][3] == 0. and fields[-1][6] == 1.
    assert all(json.loads(line)['max_steer_rad'] == maximum for line in (tmp_path/'child.jsonl').read_text().splitlines())


@pytest.mark.parametrize('maximum', [0., -.1, math.nan, math.inf, 1.4])
def test_invalid_steering_scale_is_rejected_before_process_creation(tmp_path, maximum):
    with pytest.raises(ValueError, match='steering limit'):
        udp_watchdog.WatchdogSender(('unused', 0), tmp_path/'unused', max_steer_rad=maximum)
    assert not (tmp_path/'unused').exists()


def test_parent_fallback_uses_the_same_scale_without_network_packets(monkeypatch, tmp_path):
    packets = []
    class Socket:
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def sendto(self, packet, address): packets.append(packet)
    monkeypatch.setattr(udp_watchdog.socket, 'socket', lambda *args: Socket())
    sender = udp_watchdog.WatchdogSender.__new__(udp_watchdog.WatchdogSender)
    sender.max_steer_rad = math.radians(60.); sender.speed_limit_mps = .5
    sender.last = math.radians(45.), 2
    sender.address = ('unused', 0); sender.log_path = tmp_path/'unused'; sender.fallback_packets = 0
    sender.emergency_brake()
    assert len(packets) == sender.fallback_packets == 3
    for packet in packets:
        fields = struct.unpack_from('<BBBfffff', packet, 30)
        assert fields[-1] == pytest.approx(-.75) and fields[2] == 1 and fields[6] == 1.


def test_archived_scale_audit_cannot_label_a_current_vehicle_as_verified(tmp_path, monkeypatch):
    from parking_rl import steering_contract
    record = tmp_path/'events'; record.write_text('archived raw input')
    maximum = math.radians(36.25); samples = []
    for phase, sign in [('steer_positive', 1), ('steer_negative', -1)]:
        for index in range(30):
            target = sign*.15
            packet = parking_packet(0., target, 4, False, 245, max_steer=maximum)
            samples.append(dict(phase=phase, time=index*.1, speed=0., raw_steer=target,
                                command=dict(packet_hex=packet.hex())))
    monkeypatch.setattr(steering_contract, 'aligned_samples', lambda record: samples)
    report = audit_record(record, maximum)
    assert report['mapping_matches_configuration'] and report['inferred_effective_max_deg'] == pytest.approx(36.25)
    assert not report['full_lock_measured'] and not report['current_vehicle_verified']
    assert not audit_record(record, math.radians(60.))['mapping_matches_configuration']
