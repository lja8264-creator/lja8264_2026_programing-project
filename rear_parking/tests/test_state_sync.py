import pytest
from parking_rl.state_sync import MeasuredStatePairs


def state(stamp):
    sec=int(stamp);return dict(header=dict(stamp=dict(sec=sec,nanosec=round((stamp-sec)*1e9))))


def test_receive_order_does_not_mix_different_packet_times():
    sync=MeasuredStatePairs()
    sync.push('state',state(100.),10.);sync.push('telemetry',dict(stamp_sec=100.),10.01)
    sync.push('state',state(100.15),10.15)
    s,t,ages,info=sync.read(100.17,10.17)
    assert t['stamp_sec']==100. and info['difference_s']==0
    assert ages==pytest.approx([.17,.16])
    sync.push('telemetry',dict(stamp_sec=100.15),10.18)
    _,t,_,info=sync.read(100.19,10.19)
    assert t['stamp_sec']==100.15 and info['difference_s']<1e-6


def test_real_skew_is_not_relabelled_or_accepted():
    sync=MeasuredStatePairs();sync.push('state',state(100.),10.)
    sync.push('telemetry',dict(stamp_sec=100.05),10.05)
    with pytest.raises(ValueError,match='WAIT_SYNCHRONIZED'):sync.read(100.1,10.1)


def test_new_receipts_cannot_make_old_source_data_fresh():
    sync=MeasuredStatePairs();sync.push('state',state(100.),10.4)
    sync.push('telemetry',dict(stamp_sec=100.),10.4)
    with pytest.raises(ValueError,match='WAIT_SYNCHRONIZED'):sync.read(100.4,10.4)
    sync=MeasuredStatePairs();sync.push('state',state(100.),9.6)
    sync.push('telemetry',dict(stamp_sec=100.),9.6)
    with pytest.raises(ValueError,match='WAIT_SYNCHRONIZED'):sync.read(100.1,10.1)


def test_delayed_packets_do_not_roll_observation_back():
    sync=MeasuredStatePairs()
    for key,payload in [('state',state(100.1)),('telemetry',dict(stamp_sec=100.1))]:sync.push(key,payload,10.1)
    sync.read(100.12,10.12)
    sync.push('state',state(100.),10.13);sync.push('telemetry',dict(stamp_sec=100.),10.14)
    assert sync.read(100.15,10.15)[1]['stamp_sec']==100.1


def test_future_and_unbounded_history_are_rejected():
    sync=MeasuredStatePairs(capacity=2)
    for i in range(5):sync.push('state',state(100.+i*.01),10.+i*.01)
    assert len(sync.buffers['state'])==2
    sync.push('telemetry',dict(stamp_sec=100.04),10.04)
    with pytest.raises(ValueError,match='WAIT_SYNCHRONIZED'):sync.read(100.,10.)


def test_epoch_float_rounding_matches_same_udp_packet():
    sync=MeasuredStatePairs();stamp_ns=1794250712427411800
    payload=dict(header=dict(stamp=dict(sec=stamp_ns//10**9,nanosec=stamp_ns%10**9)))
    sync.push('state',payload,10.);sync.push('telemetry',dict(stamp_sec=stamp_ns/1e9),10.001)
    assert sync.read(stamp_ns/1e9+.02,10.02)[3]['difference_s']<=1e-6
