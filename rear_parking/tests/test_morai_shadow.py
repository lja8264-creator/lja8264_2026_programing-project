import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
import yaml
from parking_rl.morai_shadow import ShadowPolicy
from parking_rl.learning import fixed_cases
from parking_rl.geometry import rotation

ROOT=Path(__file__).resolve().parents[1]
BUNDLE=ROOT/'deployments/morai_rear_candidate_v1'


@pytest.fixture
def shadow():
    contract=yaml.safe_load((ROOT/'configs/morai_shadow_v1.yaml').read_text())
    cases=fixed_cases(BUNDLE/'validation.json')
    case=next(c for c in cases if c['options']['bay_index']==9)
    e=ShadowPolicy(BUNDLE/'policy',case,contract)
    try:yield e
    finally:e.close()


def messages(e):
    s=e.env.state
    world=np.array([s.x,s.y])@rotation(e.world_yaw).T+e.origin
    yaw=s.yaw+e.world_yaw
    state=dict(header=dict(stamp=dict(sec=100,nanosec=0),frame_id='mgeo_local'),status=1,map_id=1,
        pose=dict(position=dict(x=world[0],y=world[1]),orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))),
        twist=dict(linear=dict(x=s.speed)))
    tel=dict(stamp_sec=100.,map_id=1,frame_id='mgeo_local',packet_length=245,gear={1:4,-1:2}[s.gear],
        front_steer_angle_deg_raw=math.degrees(s.steer),length_m=4.47,width_m=1.82,wheelbase_m=2.7)
    return state,tel


def test_real_state_encoder_matches_training_and_never_authorizes_actuation(shadow):
    state,tel=messages(shadow);expected=shadow.env.observation();count=shadow.norm.obs_rms.count
    r=shadow.inspect(state,tel,100.02)
    assert r['input_blockers']==[]
    np.testing.assert_allclose(r['observation'],expected,atol=2e-6)
    assert r['policy_action'] is not None and len(r['policy_action'])==2
    assert r['guarded_command']['stop'] and r['guarded_command']['reason']=='WAIT_SPACE_OBSERVATION'
    assert not r['command_transmission'] and 'MAP_ALIGNMENT_NOT_CERTIFIED' in r['actuation_blockers']
    assert shadow.norm.obs_rms.count==count and not shadow.norm.training


@pytest.mark.parametrize('change,reason',[
    ('stale','STALE_OR_FUTURE_INPUT'),('park','WAIT_DRIVE_OR_REVERSE_FEEDBACK'),
    ('map','MAP_ID_MISMATCH'),('frame','FRAME_MISMATCH'),('far','OUTSIDE_CONFIGURED_MAP'),
    ('skew','UNSYNCHRONIZED_INPUT'),('dimension','VEHICLE_DIMENSION_MISMATCH'),
    ('nan','MALFORMED_INPUT'),('missing','MALFORMED_INPUT'),
    ('heading','REAR_START_HEADING_OUTSIDE_VALIDATED_RANGE'),
    ('distance','REAR_START_DISTANCE_OUTSIDE_VALIDATED_RANGE')])
def test_invalid_inputs_block_policy_inference(shadow,change,reason):
    state,tel=messages(shadow);now=100.02
    if change=='stale':now=101.
    elif change=='park':tel['gear']=1
    elif change=='map':tel['map_id']=2
    elif change=='frame':state['header']['frame_id']='unknown'
    elif change=='far':state['pose']['position']['x']+=210.
    elif change=='skew':tel['stamp_sec']=99.88
    elif change=='dimension':tel['width_m']=2.5
    elif change=='nan':state['pose']['position']['x']=float('nan')
    elif change=='missing':del tel['front_steer_angle_deg_raw']
    elif change=='heading':
        yaw=shadow.env.state.yaw+shadow.world_yaw+math.pi/2
        state['pose']['orientation'].update(z=math.sin(yaw/2),w=math.cos(yaw/2))
    elif change=='distance':
        point=shadow.env.goal[:2]+rotation(shadow.env.goal[2])@np.array([8.,0.])
        world=point@rotation(shadow.world_yaw).T+shadow.origin
        state['pose']['position'].update(x=world[0],y=world[1])
    r=shadow.inspect(state,tel,now)
    assert reason in r['input_blockers'] and r['policy_action'] is None
    assert r['guarded_command']['stop'] and not r['command_transmission']


def test_missing_streams_and_receipt_staleness_are_not_fabricated(shadow):
    assert shadow.inspect(None,None,100.)['input_blockers']==['WAIT_STATE','WAIT_TELEMETRY']
    s,t=messages(shadow)
    assert 'STALE_OR_FUTURE_INPUT' in shadow.inspect(s,t,100.02,telemetry_receipt_age=1.)['input_blockers']


def test_changed_decision_period_rejected():
    c=yaml.safe_load((ROOT/'configs/morai_shadow_v1.yaml').read_text());c['period_s']=.05
    case=fixed_cases(BUNDLE/'validation.json')[0]
    with pytest.raises(ValueError,match='decision period'):ShadowPolicy(BUNDLE/'policy',case,c)


def test_world_coordinates_are_transformed_before_goal_and_bounds_checks(shadow):
    s,t=messages(shadow);expected=shadow.env.state.pose().copy()
    r=shadow.inspect(s,t,100.02)
    np.testing.assert_allclose(r['training_pose'],expected,atol=1e-10)
    assert np.linalg.norm(np.array(r['reported_pose'][:2])-expected[:2])>1000
    assert 'OUTSIDE_CONFIGURED_MAP' not in r['input_blockers']
