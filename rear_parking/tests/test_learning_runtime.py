import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.morai import GuardInput,RuntimeGuard,existing_slot_detection
from parking_rl.learning import train,load_policy,evaluate,fixed_cases
from parking_rl.env import ParkingEnv
from parking_rl.cli import replay


def valid_sample(**kwargs):
    return GuardInput(**(dict(stamp=10.,state_valid=True,speed=0.,actual_steer=.1,gear=1,
                      target_valid=True,target_age=.2,space_valid=True)|kwargs))


def test_runtime_freshness_missing_feedback_target_and_space():
    g=RuntimeGuard()
    for sample,reason in [(valid_sample(stamp=8.),'INVALID_STATE'),
                          (valid_sample(actual_steer=None),'WAIT_MEASURED_STEERING'),
                          (valid_sample(target_valid=False),'STOP_AND_REOBSERVE'),
                          (valid_sample(space_valid=False),'WAIT_SPACE_OBSERVATION'),
                          (valid_sample(collision=True),'COLLISION')]:
        command=g.apply(sample,.2,1.,10.)
        assert command['stop'] and command['speed_mps']==0 and command['reason']==reason
    assert g.apply(valid_sample(),.2,1.,10.)['stop']  # collision remains latched
    assert not RuntimeGuard().apply(valid_sample(),.2,1.,10.)['stop']


def test_runtime_stop_shift_ack_timeout_latch():
    g=RuntimeGuard()
    assert g.apply(valid_sample(speed=.5),0.,-1.,10.)['reason']=='BRAKE_BEFORE_SHIFT'
    assert g.apply(valid_sample(),0.,-1.,10.)['reason']=='WAIT_GEAR_ACK'
    assert g.apply(valid_sample(stamp=12.),0.,-1.,12.)['reason']=='GEAR_ACK_TIMEOUT'
    assert g.apply(valid_sample(stamp=13.,gear=-1),0.,-1.,13.)['stop']
    g=RuntimeGuard();g.apply(valid_sample(),0.,-1.,10.)
    assert not g.apply(valid_sample(stamp=10.2,gear=-1),0.,-1.,10.2)['stop']


def test_existing_slot_no_covariance_or_partial_rejected():
    with pytest.raises(ValueError):existing_slot_detection({},None,[0,0,0],'map',0.)
    with pytest.raises(ValueError):existing_slot_detection(dict(world_frame='map',alignment_source='SOURCE_TIME_VEHICLE_POSE',extent_complete=False),np.eye(5),[0,0,0],'map',0.)


@pytest.mark.parametrize('normalize',[False,True])
def test_train_checkpoint_resume_frozen_eval_and_replay(config,tmp_path,normalize):
    config['simulation']['horizon']=.5
    config['training'].update(n_steps=32,batch_size=16,n_epochs=1,vec_normalize=normalize,
                              eval_every=64,checkpoint_every=32,curriculum=False,eval_deterministic=not normalize)
    root=Path(__file__).parents[1]
    report=train(config,tmp_path/'train',64,root/'configs/validation.json')
    assert report['environment_steps']==64 and len(report['update_seconds'])==2
    assert report['evaluations'][0]['policy_mode']==('stochastic' if normalize else 'deterministic')
    assert (tmp_path/'train/checkpoint_32/model.zip').exists()
    model,norm=load_policy(tmp_path/'train/final',config)
    before={k:v.clone() for k,v in model.policy.state_dict().items()}
    count=norm.obs_rms.count if norm else 0
    cases=fixed_cases(root/'configs/held_out.json')
    result=evaluate(model,config,cases[:1],norm,record=tmp_path/'record')
    assert result['aggregate']['attempts']==1
    assert all(np.array_equal(before[k],v) for k,v in model.policy.state_dict().items())
    import torch
    rng=torch.get_rng_state().clone()
    stochastic=evaluate(model,config,cases[:1],norm,deterministic=False)
    assert torch.equal(torch.get_rng_state(),rng)
    assert stochastic==evaluate(model,config,cases[:1],norm,deterministic=False)
    assert stochastic['policy_mode']=='stochastic'
    assert all(np.array_equal(before[k],v) for k,v in model.policy.state_dict().items())
    if norm:assert norm.obs_rms.count==count;norm.close()
    replay_result=replay(next((tmp_path/'record').glob('*.json')),True)
    assert replay_result['max_state_error']<1e-8
    report2=train(config,tmp_path/'resume',32,root/'configs/validation.json',tmp_path/'train/final')
    assert report2['environment_steps']==32
    meta=json.loads((tmp_path/'resume/final/metadata.json').read_text())
    assert meta['timesteps']==96
    bad=copy.deepcopy(config);bad['vehicle']['max_speed']=2.
    with pytest.raises(ValueError):load_policy(tmp_path/'train/final',bad)
