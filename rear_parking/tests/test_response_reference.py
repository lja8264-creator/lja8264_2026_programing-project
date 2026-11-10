import copy
import math
import numpy as np
import pytest
from parking_rl.env import load_config
from parking_rl.response_reference import ResponseReference


def reference(direction=-1):
    c=load_config('rear_parking/deployments/morai_rear_candidate_v1/policy/config.yaml')['vehicle']
    plan=dict(initial=[5.,0.,0.],segments=[dict(pose=[5.+direction*2.2,0.,0.],direction=direction,curvature=0.,distance=2.2)])
    ref=ResponseReference(c,plan,speed=.15,decision_dt=.5,feedback=dict(stop_hold_s=1.,heading_gain=1.2,cross_track_gain=.3))
    ref.index=1;ref.phase='drive';return ref


@pytest.mark.parametrize('direction',[-1,1])
def test_cross_track_feedback_corrects_left_offset_in_both_gears(direction):
    ref=reference(direction);obs=np.zeros(29,np.float32);obs[:4]=[-5/12,-.2/12,0.,1.];obs[8]=direction
    action,_=ref.predict(obs)
    # Negative steering in either gear creates a lateral correction toward the
    # line (opposite yaw response in R is accounted for by the kinematics).
    assert action[0]<0 and abs(action[0])<=1


def test_momentary_zero_speed_is_insufficient_to_advance_a_braking_segment():
    ref=reference();ref.phase='brake';obs=np.zeros(29,np.float32);obs[:4]=[-2.8/12,0,0,1];obs[8]=-1
    ref.predict(obs);assert ref.index==1
    obs[6]=.1/ref.c['max_speed'];ref.predict(obs);assert ref.index==1
    obs[6]=0.;ref.predict(obs);assert ref.index==1
    ref.predict(obs);assert ref.index==2


def test_completed_approach_does_not_issue_reverse_before_stopped_handoff():
    ref=reference(1);ref.index=len(ref.segments)
    obs=np.zeros(29,np.float32);obs[3]=1.;obs[8]=1.
    action,_=ref.predict(obs)
    np.testing.assert_array_equal(action,[0.,0.])


def test_reaching_endpoint_heading_does_not_finish_an_arc_halfway_before_its_position():
    c=load_config('rear_parking/deployments/morai_rear_candidate_v1/policy/config.yaml')['vehicle'];k=.2
    endpoint=[math.sin(.2)/k,(1-math.cos(.2))/k,.2]
    plan=dict(initial=[0.,0.,0.],segments=[dict(pose=endpoint,direction=1,curvature=k,distance=1.)])
    ref=ResponseReference(c,plan,speed=.15,decision_dt=.5,feedback=dict(stop_hold_s=1.,heading_gain=1.2,cross_track_gain=.3,progress_mode='position'));ref.index=1;ref.phase='drive'
    xy=np.array([math.sin(.1)/k,(1-math.cos(.1))/k]);heading=.2
    from parking_rl.geometry import rotation
    obs=np.zeros(29,np.float32);obs[:2]=-xy@rotation(heading)/12;obs[2:4]=[math.sin(-heading),math.cos(-heading)];obs[8]=1.
    action,_=ref.predict(obs)
    assert ref.phase=='drive' and action[1]>0


def test_terminal_creep_latches_stop_inside_certified_region_instead_of_reversing_again():
    ref=reference();ref.handoff=dict(local_pose=[2.8,0.,0.],position_tolerance_m=.04,yaw_tolerance_rad=.035,certificate=dict(accepted=True));ref.f['terminal_creep']=True;ref.index=len(ref.segments)
    obs=np.zeros(29,np.float32);obs[3]=1.;obs[8]=-1;obs[0]=-2.87/12
    assert ref.predict(obs)[0][1]<0
    obs[0]=-2.82/12;obs[6]=-.06/ref.c['max_speed']
    np.testing.assert_array_equal(ref.predict(obs)[0],[0.,0.])
    obs[0]=-2.78/12;obs[6]=0.
    np.testing.assert_array_equal(ref.predict(obs)[0],[0.,0.])
    obs[1]=-.08/12
    np.testing.assert_array_equal(ref.predict(obs)[0],[0.,0.]);assert ref.phase=='terminal_needs_replan'


def test_distant_reference_uses_supplied_estimate_without_changing_policy_input():
    from parking_rl.providers import Estimate,encode
    from parking_rl.model import State
    from parking_rl.response_reference import reference_observation
    from parking_rl.hierarchy import relative_pose
    state=State(x=28.,y=-7.,yaw=.8)
    goal=np.array([-3.,2.,-.4])
    estimate=Estimate(goal,2.5,5.,state,[])
    c=reference().c
    bounded=encode(estimate,c,[-50,50,-50,50]);saved=bounded.copy()
    assert abs(bounded[0])==1.
    raw=reference_observation(estimate,bounded)
    from parking_rl.geometry import rotation
    expected=np.r_[(state.pose()[:2]-goal[:2])@rotation(goal[2]),1.2]
    np.testing.assert_allclose(relative_pose(raw),expected,atol=1e-6)
    np.testing.assert_array_equal(bounded,saved)
    estimate.valid=False
    with pytest.raises(ValueError,match='INVALID_REFERENCE'):reference_observation(estimate,bounded)
