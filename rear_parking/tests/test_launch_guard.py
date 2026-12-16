import math
import pytest
from parking_rl.trial_core import LaunchGuard


def command(speed=-.25,steer=-.6,stop=False):return dict(speed=speed,steer=steer,stop=stop,gear=2,reason='READY')


def test_steering_settles_before_low_speed_launch():
    g=LaunchGuard()
    a=g.apply(command(),0.,0.,1.);assert a['stop'] and a['speed']==0
    a=g.apply(command(),0.,-.6,1.1);assert a['stop']
    a=g.apply(command(),0.,-.6,1.31);assert not a['stop'] and a['speed']==-.1
    assert a['steer']==-.6 and a['gear']==2


def test_actual_direction_must_be_confirmed_before_accelerating():
    g=LaunchGuard();g.apply(command(),0.,-.6,0.)
    for t in [.3,.5,.7]:
        a=g.apply(command(),.02,-.6,t)
        assert a['speed']==-.1 and not g.verified
    g.apply(command(),-.06,-.6,1.)
    a=g.apply(command(),-.06,-.6,1.25)
    assert g.verified and -.121<a['speed']<-.1
    b=g.apply(command(),-.08,-.6,1.29)
    assert abs(b['speed']-a['speed'])<=.2*.04+1e-9


def test_stop_and_gear_wait_reset_launch_and_stop_immediately():
    g=LaunchGuard();g.apply(command(),0.,-.6,0.)
    g.apply(command(),-.1,-.6,.3);g.apply(command(),-.1,-.6,.6)
    assert g.verified
    a=g.apply(command(stop=True),-.1,-.6,.7)
    assert a['stop'] and g.direction is None
    a=g.apply(command(speed=0.),-.1,-.6,.8);assert a['speed']==0
    a=g.apply(command(),0.,-.6,.9);assert a['speed']==0 and a['stop']


def test_sign_change_cannot_reuse_previous_verified_launch():
    g=LaunchGuard();g.apply(command(),0.,-.6,0.)
    g.apply(command(),-.1,-.6,.3);g.apply(command(),-.1,-.6,.6)
    assert g.verified
    a=g.apply(command(speed=.25),0.,-.6,.7)
    assert not g.verified and a['speed']==0 and a['stop']


def test_small_ppo_target_is_not_increased_to_launch_speed():
    g=LaunchGuard();g.apply(command(speed=-.07),0.,-.6,0.)
    a=g.apply(command(speed=-.07),0.,-.6,.3)
    assert a['speed']==-.07


def test_unsettled_steering_times_out_and_bad_inputs_rejected():
    g=LaunchGuard();g.apply(command(),0.,0.,0.)
    with pytest.raises(ValueError,match='STEERING_NOT_SETTLED'):g.apply(command(),0.,0.,2.1)
    with pytest.raises(ValueError,match='NONFINITE'):LaunchGuard().apply(command(),math.nan,0.,0.)
    with pytest.raises(ValueError,match='Invalid launch'):LaunchGuard(initial_speed=.3)


@pytest.mark.parametrize('speed,expected',[(-.25,2),(.25,4),(0.,4)])
def test_p_gear_selection_uses_requested_direction_without_forced_d(speed,expected):
    from parking_rl.trial_core import GearGuard
    guard=GearGuard(post_ack_dwell_s=1.)
    first=guard.apply(0.,1,speed,0.,1.)
    assert first['stop'] and first['gear']==1
    request=guard.apply(0.,1,speed,0.,1.6)
    assert request['stop'] and request['gear']==expected
def test_successful_steering_settle_clears_wait_timer_before_next_ppo_target():
    from parking_rl.trial_core import LaunchGuard
    guard=LaunchGuard()
    command=dict(speed=-.2,steer=.5,gear=2,stop=False,reason='READY')
    assert guard.apply(command,0.,0.,0.)['stop']
    assert guard.apply(command,0.,.5,1.6)['stop']
    assert not guard.apply(command,0.,.5,1.81)['stop']
    assert guard.wait_since is None
    command['steer']=-.5
    assert guard.apply(command,0.,.5,1.9)['stop']
    assert guard.apply(command,0.,.5,2.2)['stop']  # old timer would falsely expire
    assert guard.apply(command,0.,-.5,2.3)['stop']
    assert not guard.apply(command,0.,-.5,2.51)['stop']


def test_continuous_steering_allows_only_low_speed_until_direction_is_verified():
    guard=LaunchGuard(steering_mode='continuous_low_speed')
    original=command(speed=-.25,steer=.6)
    first=guard.apply(original,0.,-.6,0.)
    assert first['speed']==-.1 and not first['stop']
    assert first['steer']==original['steer'] and first['gear']==original['gear']
    assert original['speed']==-.25
    guard.apply(original,-.04,0.,.3)
    last=guard.apply(original,-.05,.3,.51)
    assert guard.verified and -.121<last['speed']<-.1
    stop=guard.apply(command(stop=True),-.05,.3,.55)
    assert stop['stop'] and not guard.verified


def test_continuous_steering_never_increases_small_policy_request():
    guard=LaunchGuard(steering_mode='continuous_low_speed')
    assert guard.apply(command(speed=-.028),0.,.6,0.)['speed']==-.028
    with pytest.raises(ValueError,match='steering mode'):LaunchGuard(steering_mode='disabled')
