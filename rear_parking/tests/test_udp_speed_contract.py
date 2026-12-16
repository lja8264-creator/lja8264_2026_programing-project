"""Exercise the child protocol without opening any network sockets."""
import struct
import pytest
from parking_rl import udp_watchdog


@pytest.mark.parametrize('limit', [0., -.1, float('nan'), float('inf'), 1.])
def test_invalid_frozen_limit_is_rejected_before_process_creation(limit, tmp_path):
    with pytest.raises(ValueError, match='speed limit'):
        udp_watchdog.WatchdogSender(('127.0.0.1', 9093), tmp_path/'unused', limit)
    assert not (tmp_path/'unused').exists()


def run_child(monkeypatch, tmp_path, speed, limit, steer=0., max_steer_rad=None):
    clock = [100.]
    packets = []
    replies = []
    message = dict(speed=speed, steer=steer, gear=2, stop=False, deadline=100.4)

    class Connection:
        shutdown_sent = False

        def send(self, reply): replies.append(reply)

        def poll(self):
            return message is not None or bool(packets) and not self.shutdown_sent

        def recv(self):
            nonlocal message
            if message is not None:
                result, message = message, None
                return result
            self.shutdown_sent = True
            return dict(shutdown=True)

        def close(self): pass

    class Socket:
        def sendto(self, packet, address): packets.append(packet)
        def close(self): pass

    def sleep(seconds): clock[0] += seconds
    monkeypatch.setattr(udp_watchdog.socket, 'socket', lambda *args: Socket())
    monkeypatch.setattr(udp_watchdog.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(udp_watchdog.time, 'sleep', sleep)
    # A rejected first command leaves the sender unarmed. End its fake pipe
    # after the fault so the child can exit without generating packets.
    original_send = Connection.send

    def send(self, reply):
        original_send(self, reply)
        if reply.get('fault'): packets.append(None)

    monkeypatch.setattr(Connection, 'send', send)
    steering = {} if max_steer_rad is None else dict(max_steer_rad=max_steer_rad)
    udp_watchdog.sender(Connection(), ('unused', 0), tmp_path/'child.jsonl', speed_limit_mps=limit, **steering)
    return [p for p in packets if p is not None], replies


@pytest.mark.parametrize('speed', [.5000000198682149, 3./3.6])
def test_child_accepts_trained_three_kmh_profile(monkeypatch, tmp_path, speed):
    packets, replies = run_child(monkeypatch, tmp_path, speed, 3./3.6)
    fields = struct.unpack_from('<BBBfffff', packets[0], 30)
    assert fields[1:3] == (2, 2)
    assert fields[3] == pytest.approx(-speed*3.6)
    assert any('ack_monotonic_s' in reply for reply in replies)
    assert not any('fault' in reply for reply in replies)
    assert struct.unpack_from('<BBBfffff', packets[-1], 30)[2] == 1


@pytest.mark.parametrize('speed,limit', [(.5000000198682149, .5), (.84, 3./3.6)])
def test_child_reports_over_limit_instead_of_silent_ack_timeout(monkeypatch, tmp_path, speed, limit):
    packets, replies = run_child(monkeypatch, tmp_path, speed, limit)
    assert not packets
    assert any(reply.get('fault', '').startswith('INVALID_SENDER_COMMAND') for reply in replies)
