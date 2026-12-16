import copy
import json
from pathlib import Path
import pickle
import numpy as np
import pytest
from parking_rl.generalization_env import GeneralizationParkingEnv
from parking_rl.env import ParkingEnv
from parking_rl.hybrid_expert import capture_state,restore_state,rollout,write_dataset
from parking_rl.study_sampling import pose_key
from parking_rl.geometry import rotation


def configured(config):
    c=copy.deepcopy(config);c['simulation']['horizon']=40.
    c['generalization_training']=dict(position_jitter_m=.1,yaw_jitter_deg=2.)
    c['direct_ppo']=dict(training_starts=[])
    e=ParkingEnv(c)
    try:
        e.reset(seed=1,options=dict(stage=1,bay_index=0));g=e.goal.copy()
        xy=g[:2]+rotation(g[2])@[.65,0.]
        options=dict(stage=1,bay_index=0,start_kind='entry',state=dict(x=float(xy[0]),y=float(xy[1]),yaw=g[2],gear=-1))
    finally:e.close()
    return c,options


def test_exact_dagger_snapshot_preserves_history_and_actuator_response(config):
    c,o=configured(config);a=GeneralizationParkingEnv(c);b=GeneralizationParkingEnv(c)
    try:
        a.reset(seed=3,options=o);a.step(np.array([.1,-.2],np.float32))
        snapshot=pickle.loads(pickle.dumps(capture_state(a)))
        b.reset(seed=9,options=o);restore_state(b,snapshot)
        np.testing.assert_array_equal(a.observation(),b.observation())
        assert a.actuator.now==b.actuator.now and a.elapsed==b.elapsed
        for action in ([.1,-.2],[0.,0.]):
            left=a.step(np.array(action,np.float32));right=b.step(np.array(action,np.float32))
            np.testing.assert_array_equal(left[0],right[0])
            assert left[1:4]==right[1:4]
    finally:a.close();b.close()


def test_hybrid_expert_accepts_only_actual_completed_rollout(config):
    c,o=configured(config)
    # The live study's categorical contract is required by this expert.
    c['simulation'].update(action_speed_scale='command_cap',command_speed_cap_mps=.833333333333,
        action_encoding=dict(kind='categorical_commands_v1',steering=[-1.,-.75,0.,.75,1.],speed=[-1.,-.5,-.1,0.,.1,.5,1.]))
    report,data=rollout(c,o,timeout=.5)
    assert report['accepted'] and report['reason']=='success' and report['line_crossings']==0
    assert report['scope']=='partial' and not report['planner_only_success']
    assert len(data['actions'])>1 and data['observations'].shape[0]==len(data['actions'])


def test_failed_expert_path_is_not_a_training_label(config):
    c,o=configured(config);o['state']['x']=1000.
    report,data=rollout(c,o,timeout=.1)
    assert not report['accepted'] and data is None and 'error' in report


def test_dataset_requires_independent_dev_episodes(config,tmp_path):
    from parking_rl.learning import fingerprint
    data=dict(observations=np.zeros((2,len(fingerprint(config)['names'])),np.float32),
        actions=np.zeros((2,2),np.int64),rewards=np.zeros(2,np.float32))
    row=dict(split='train',accepted=True,target_id='angled_01',reason='success',line_crossings=0,
        options=dict(bay_index=0,state=dict(x=0.,y=0.,yaw=0.,gear=-1)))
    with pytest.raises(ValueError,match='No verified dev'):
        write_dataset(tmp_path/'dataset',config,[(row,data)],[])


def test_failed_episode_cannot_enter_expert_dataset(config,tmp_path):
    with pytest.raises(ValueError,match='Unverified expert'):
        write_dataset(tmp_path/'bad',config,[(dict(accepted=False,reason='timeout'),{})],[])


def test_pose_key_distinguishes_bays_and_heading():
    a=dict(bay_index=0,state=dict(x=0.,y=0.,yaw=0.,gear=1));b=copy.deepcopy(a);b['bay_index']=1
    assert pose_key(a)!=pose_key(b)
