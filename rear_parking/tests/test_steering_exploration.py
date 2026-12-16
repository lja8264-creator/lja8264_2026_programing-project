import copy
import math
import numpy as np
import pytest
import torch
from stable_baselines3 import PPO
from parking_rl.env import ParkingEnv
from parking_rl.parallel_residual_policy import install,isolate
from parking_rl.steering_exploration import relax_prior


def configured(config,parallel=False):
    c=copy.deepcopy(config);c['vehicle']['max_steer']=math.pi/4
    c['simulation']['action_encoding']=dict(kind='categorical_commands_v1',
        steering=[-1.,-36.25/45,0.,36.25/45,1.],speed=[-1.,0.,1.])
    c['layout']['bays'][-1].update(id='parallel_test',parking_style='parallel',width=2.3,depth=6.2)
    c['direct_ppo']=dict(target_ids=[b['id']for b in c['layout']['bays']])
    env=ParkingEnv(c);model=PPO('MlpPolicy',env,n_steps=8,batch_size=4,n_epochs=1,
        policy_kwargs=dict(net_arch=[16,16]),seed=18)
    if parallel:install(model,c,None);isolate(model,model)
    heads=[model.policy.action_net]
    if parallel:heads += [model.policy.parallel_action_net,model.policy.parallel_head[-1]]
    with torch.no_grad():
        for head in heads:
            head.weight[[0,4]]=head.weight[[1,3]]
            head.bias[[0,4]]=head.bias[[1,3]]-(0. if parallel and head is heads[-1] else 8.)
    return c,env,model


@pytest.mark.parametrize('parallel',[False,True])
def test_relaxation_increases_exploration_without_changing_commands_or_values(config,parallel):
    c,env,model=configured(config,parallel)
    try:
        raw=np.random.default_rng(20).normal(size=(1024,env.observation_space.shape[0])).astype(np.float32)
        raw[:,4:6]=[2.6/6,5.1/10];raw[::2,4:6]=[2.3/6,6.2/10]
        x=torch.as_tensor(raw);policy=model.policy
        with torch.no_grad():
            distribution=policy.get_distribution(x).distribution
            before_prob=distribution[0].probs[:,[0,4]].sum(1).clone()
            before_speed=distribution[1].logits.clone()
            before_action=model.predict(raw,deterministic=True)[0]
            before_values=policy.predict_values(x).clone()
        for p in policy.parameters():p.grad=torch.ones_like(p)*.01
        policy.optimizer.step();policy.optimizer.zero_grad(set_to_none=True)
        # Restore the duplicate-row construction after deliberately populating Adam.
        with torch.no_grad():
            for head in [policy.action_net]+([policy.parallel_action_net,policy.parallel_head[-1]]if parallel else []):
                head.weight[[0,4]]=head.weight[[1,3]]
                head.bias[[0,4]]=head.bias[[1,3]]-(0. if parallel and head is policy.parallel_head[-1] else 8.)
        optimizer=copy.deepcopy(policy.optimizer.state_dict())
        with torch.no_grad():
            before_action=model.predict(raw,deterministic=True)[0];before_values=policy.predict_values(x).clone()
            old=policy.get_distribution(x).distribution
            before_prob=old[0].probs[:,[0,4]].sum(1).clone();before_speed=old[1].logits.clone()
        report=relax_prior(policy,c,gap=3.)
        with torch.no_grad():
            after=policy.get_distribution(x).distribution
            np.testing.assert_array_equal(model.predict(raw,deterministic=True)[0],before_action)
            torch.testing.assert_close(policy.predict_values(x),before_values,rtol=0,atol=0)
            torch.testing.assert_close(after[1].logits,before_speed,rtol=0,atol=0)
            assert bool(torch.all(after[0].probs[:,[0,4]].sum(1)>before_prob*20))
        for k,state in optimizer['state'].items():
            for name,value in state.items():torch.testing.assert_close(policy.optimizer.state_dict()['state'][k][name],value,rtol=0,atol=0)
        assert report['deterministic_commands_preserved_for_all_inputs']
    finally:env.close()


def test_learned_high_angle_features_are_not_overwritten(config):
    c,env,model=configured(config,parallel=True)
    try:
        with torch.no_grad():model.policy.parallel_action_net.weight[0,0]+=.1
        before=copy.deepcopy(model.policy.state_dict())
        with pytest.raises(ValueError,match='distinct features'):relax_prior(model.policy,c)
        for name,value in before.items():torch.testing.assert_close(model.policy.state_dict()[name],value,rtol=0,atol=0)
    finally:env.close()


@pytest.mark.parametrize('gap',[0.,-1.,float('nan'),8.,10.])
def test_invalid_or_non_relaxing_gap_is_rejected(config,gap):
    c,env,model=configured(config)
    try:
        with pytest.raises(ValueError):relax_prior(model.policy,c,gap=gap)
    finally:env.close()
