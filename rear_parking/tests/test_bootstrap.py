import copy
import json
import numpy as np
from parking_rl.bootstrap import discounted_returns,exclusions,pose_key
from parking_rl.learning import fingerprint
from parking_rl.model import Actuator,State


def test_boundary_loss_matches_saturation_without_losing_wrong_side_gradient():
    import torch
    from parking_rl.bootstrap import bounded_action_errors
    predicted=torch.tensor([[1.2,-1.2],[1.2,-1.2],[.3,.1]],requires_grad=True)
    target=torch.tensor([[1.,-1.],[-1.,1.],[.2,.2]])
    error=bounded_action_errors(predicted,target)
    assert torch.equal(error[0],torch.zeros(2))
    error.sum().backward()
    assert predicted.grad[1,0]>0 and predicted.grad[1,1]<0
    assert predicted.grad[2,0]>0 and predicted.grad[2,1]<0


def test_stationary_mask_keeps_new_turns_motion_and_terminal_stop(config):
    from parking_rl.bootstrap import stationary_hold_mask
    x=np.zeros((12,52),np.float32);a=np.zeros((12,2),np.float32);ids=np.zeros(12,int)
    x[0,6]=.2/config['vehicle']['max_speed']  # Still moving: braking is meaningful.
    a[1,0]=1.  # New stationary steering command, not a redundant hold.
    a[2,1]=-.15/config['vehicle']['max_speed']  # Real reverse request.
    keep=stationary_hold_mask(x,a,ids,config['vehicle'])
    assert keep[:3].all() and not keep[3:8].any() and keep[-4:].all()


def test_returns_are_actual_discounted_rewards():
    assert np.allclose(discounted_returns([1.,2.,100.],.5),[27.,52.,100.])


def test_manifest_exclusion_contains_explicit_poses_and_seeds(tmp_path):
    (tmp_path/'validation.json').write_text(json.dumps(dict(split='validation',cases=[
        dict(seed=17,options=dict(state=dict(x=1.,y=2.,yaw=.2,gear=-1)))])))
    seeds,poses,files=exclusions(tmp_path)
    assert seeds=={17} and pose_key(dict(x=1.,y=2.,yaw=.2,gear=-1,speed=0.,steer=0.)) in poses
    assert len(files)==1


def test_deadband_requires_explicit_bundle_migration(config):
    changed=copy.deepcopy(config);changed['vehicle']['speed_deadband_mps']=.05
    assert fingerprint(changed)!=fingerprint(config)
    state=State(gear=-1,speed=-.2);actuator=Actuator(changed['vehicle'])
    actuator.update(state,0.,.03,.01)
    assert state.gear==-1 and -.2<state.speed<0 and actuator.switches==0
    for _ in range(500):actuator.update(state,0.,.03,.01)
    assert state.gear==-1 and state.speed==0 and actuator.switches==0
