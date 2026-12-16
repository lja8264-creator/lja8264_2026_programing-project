import copy
import math
import numpy as np
import pytest
from parking_rl.alignment_correction import AlignmentCorrection, validate


RULE=dict(schema='parking_alignment_correction_v1',radius_m=3.,retreat_allowance_m=1.5,
          angle_weight=8.,lateral_weight=4.,max_bonus=8.,near_stall_timeout_s=45.)


def test_alignment_can_improve_while_temporarily_retreating_from_goal():
    tracker=AlignmentCorrection(RULE,[.5,.3,.4],[0.,0.,0.])
    # Further from the goal, but both heading and lateral alignment improve.
    assert tracker.update([1.,.2,.2])==pytest.approx(2.)


def test_oscillation_and_heading_lateral_tradeoff_cannot_farm_credit():
    tracker=AlignmentCorrection(RULE,[.5,.3,.4],[0.,0.,0.])
    bonus=tracker.update([.5,.2,.2])
    for _ in range(8):
        assert tracker.update([.5,.3,.4])==0.
        assert tracker.update([.5,.2,.2])==0.
    # Trading away 0.2 rad of heading for 0.4 m of lateral error is no gain.
    assert tracker.update([.5,.6,0.])==0.
    assert tracker.total_bonus==bonus


def test_unchanged_pose_and_first_region_entry_have_no_bonus():
    tracker=AlignmentCorrection(RULE,[4.,.3,.4],[0.,0.,0.])
    assert tracker.update([4.,.2,.2])==0.
    assert tracker.update([2.,.2,.2])==0.
    assert tracker.update([2.,.2,.2])==0.
    assert tracker.update([1.8,.1,.1])>0.


def test_retreat_limit_and_failed_or_invalid_states_have_no_credit():
    tracker=AlignmentCorrection(RULE,[.1,.2,.4],[0.,0.,0.])
    assert tracker.update([2.,0.,0.])==0.
    assert tracker.update([.1,0.,0.],eligible=False)==0.
    assert tracker.update([.1,0.,0.])>0.


def test_budget_is_bounded_and_heading_wrap_is_correct():
    rule=dict(RULE,max_bonus=.5)
    tracker=AlignmentCorrection(rule,[.2,.2,-math.pi+.1],[0.,0.,math.pi])
    assert tracker.measure([.2,.2,-math.pi+.1])[1]==pytest.approx(.1)
    assert tracker.update([0.,0.,math.pi])==pytest.approx(.5)
    assert tracker.update([0.,0.,math.pi])==0.


@pytest.mark.parametrize('key,value',[('max_bonus',float('nan')),('angle_weight',0.),
                                    ('radius_m',-1.),('near_stall_timeout_s',10.)])
def test_invalid_config_is_rejected(key,value):
    with pytest.raises(ValueError):
        validate(dict(alignment_correction_training=dict(RULE,**{key:value}),
                      unproductive_stop_training=dict(stall_timeout_s=15.)))


def test_near_stall_is_extended_without_forcing_actions_or_relaxing_horizon(config):
    from test_generalization_env import configured
    from parking_rl.generalization_env import GeneralizationParkingEnv
    from parking_rl.learning import fingerprint
    c,anchor=configured(config)
    c['simulation']['horizon']=10.
    c['unproductive_stop_training']=dict(grace_s=1.5,progress_m=.1,
        progress_yaw_rad=math.radians(2),rate=-.25,max_cost=6.,
        stall_timeout_s=2.,stall_failure_penalty=-8.)
    modified=copy.deepcopy(c)
    modified['alignment_correction_training']=dict(RULE,radius_m=100.,retreat_allowance_m=100.,near_stall_timeout_s=5.)
    assert fingerprint(c)==fingerprint(modified)
    old=GeneralizationParkingEnv(c);new=GeneralizationParkingEnv(modified)
    try:
        old.reset(seed=2,options=anchor);new.reset(seed=2,options=anchor)
        before=new.state.pose().copy()
        old_done=False
        for _ in range(100):
            if not old_done:
                _,_,old_done,_,old_info=old.step(np.zeros(2,np.float32))
            _,_,term,trunc,info=new.step(np.zeros(2,np.float32))
            if old_done and new.stop_behavior.wait<5.:
                assert not term and not trunc
            if term or trunc:break
        assert old_info['reason']==info['reason']=='policy_stall'
        assert old.stop_behavior.wait<new.stop_behavior.wait
        assert info['elapsed']<10. and info['reward_terms']['alignment_correction']==0.
        np.testing.assert_array_equal(new.state.pose(),before)
        assert new.state.speed==0.
    finally:old.close();new.close()


def test_hard_timeout_still_wins_over_correction_allowance(config):
    from test_generalization_env import configured
    from parking_rl.generalization_env import GeneralizationParkingEnv
    c,anchor=configured(config);c['simulation']['horizon']=2.
    c['alignment_correction_training']=dict(RULE,radius_m=100.,retreat_allowance_m=100.)
    env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=2,options=anchor)
        for _ in range(100):
            _,_,term,trunc,info=env.step(np.zeros(2,np.float32))
            if term or trunc:break
        assert not term and trunc and info['reason']=='timeout'
    finally:env.close()


def test_teacher_snapshot_restores_progress_and_continuity_digest(config):
    from test_generalization_env import configured
    from parking_rl.generalization_env import GeneralizationParkingEnv
    from parking_rl.hybrid_expert import capture_state,restore_state
    c,anchor=configured(config);c['alignment_correction_training']=dict(RULE,radius_m=100.,retreat_allowance_m=100.)
    env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=2,options=anchor)
        snapshot=capture_state(env);digest=env.training_snapshot()['digest']
        env.alignment_correction.total_bonus=3.
        assert env.training_snapshot()['digest']!=digest
        restore_state(env,snapshot)
        assert env.alignment_correction.total_bonus==0.
        assert env.training_snapshot()['digest']==digest
    finally:env.close()
