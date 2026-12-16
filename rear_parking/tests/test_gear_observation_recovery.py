import pytest
from parking_rl.trial_core import GearGuard,CommandedMotionClock
from parking_rl.morai_live import brake_preserving_requested_gear


class Sender:
    def __init__(self,last):self.last=last;self.sent=[]
    def send(self,speed,steer,gear,stop):
        self.sent.append((speed,steer,gear,stop));self.last=(steer,gear)


def test_sensor_pause_does_not_revert_an_inflight_reverse_request():
    guard=GearGuard(post_ack_dwell_s=1.)
    guard.apply(0.,4,-.2,0.,0.)
    request=guard.apply(0.,4,-.2,0.,.6)
    sender=Sender((0.,request['gear']))
    # Objects become stale before a complete sample can update cached D to R.
    assert brake_preserving_requested_gear(sender,.1,4)==2
    assert sender.sent==[(0.,.1,2,True)]
    # Fresh actual R arrives after the old pending timer would have expired.
    guard.resume_after_observation_stop(0.,2,sender.last[1],2.1)
    assert guard.apply(0.,2,-.2,.1,2.2)['reason']=='GEAR_SETTLING'
    assert guard.apply(0.,2,-.2,.1,3.2)['speed']==-.2


def test_stale_observed_gear_does_not_undo_an_acknowledged_settling_gear():
    guard=GearGuard(post_ack_dwell_s=1.)
    guard.apply(0.,2,.2,0.,0.);guard.apply(0.,2,.2,0.,.6)
    guard.apply(0.,4,.2,0.,.7)
    sender=Sender((0.,4))
    brake_preserving_requested_gear(sender,0.,2)
    guard.resume_after_observation_stop(0.,4,4,1.3)
    assert guard.apply(0.,4,.2,0.,1.8)['reason']=='READY'


def test_recovery_requires_measured_standstill_and_matching_ack():
    guard=GearGuard()
    with pytest.raises(ValueError,match='NOT_STOPPED'):
        guard.resume_after_observation_stop(.2,2,2,1.)
    with pytest.raises(ValueError,match='ACK_MISMATCH'):
        guard.resume_after_observation_stop(0.,4,2,1.)


def test_real_ack_timeout_and_ack_loss_are_not_suppressed():
    guard=GearGuard();guard.apply(0.,4,-.2,0.,0.);guard.apply(0.,4,-.2,0.,.6)
    with pytest.raises(ValueError,match='TIMEOUT'):guard.apply(0.,4,-.2,0.,2.2)
    with pytest.raises(ValueError,match='TIMEOUT'):guard.resume_after_observation_stop(0.,2,2,3.)
    guard=GearGuard(post_ack_dwell_s=1.)
    guard.apply(0.,4,-.2,0.,0.);guard.apply(0.,4,-.2,0.,.6);guard.apply(0.,2,-.2,0.,.7)
    with pytest.raises(ValueError,match='ACK_LOST'):guard.apply(0.,4,-.2,0.,.8)


def test_unarmed_sender_uses_current_measured_gear_only_for_braking():
    sender=Sender(None)
    assert brake_preserving_requested_gear(sender,0.,4)==4
    assert sender.sent==[(0.,0.,4,True)]


def test_braking_history_records_sent_zero_speed_not_stale_policy_motion():
    from types import SimpleNamespace
    import numpy as np
    control=SimpleNamespace(c={'max_steer':.6},env=SimpleNamespace(last_action=np.array([1.,-.4])))
    sender=Sender((.1,2))
    brake_preserving_requested_gear(sender,.3,4,control)
    np.testing.assert_allclose(control.env.last_action,[.5,0.])
    assert sender.sent[-1]==(0.,.3,2,True)


def test_pilot_budget_excludes_long_sensor_gear_and_steering_pauses():
    clock=CommandedMotionClock()
    for step in range(400):clock.observe(step*.04,False)
    assert clock.elapsed==0.
    for step in range(26):clock.observe(20.+step*.04,True)
    assert clock.elapsed==pytest.approx(1.)
    clock.observe(21.04,False)
    clock.observe(40.,False)
    assert clock.elapsed==pytest.approx(1.04)


def test_pilot_clock_does_not_credit_unobserved_long_gaps():
    clock=CommandedMotionClock();clock.observe(0.,True);clock.observe(10.,False)
    assert clock.elapsed==.1
    with pytest.raises(ValueError,match='NONMONOTONIC'):clock.observe(9.,False)
