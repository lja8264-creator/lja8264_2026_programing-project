import copy
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv
from parking_rl.env import ParkingEnv
from parking_rl.providers import target_entrance,observation_contract
from parking_rl.geometry import rotation,box
from parking_rl.parallel_residual_policy import install


def test_target_entrance_is_invariant_to_world_translation_and_rotation(config):
    bay=copy.deepcopy(config['layout']['bays'][0]);expected=target_entrance(bay)
    angle=.71;shift=np.array([21.,-13.]);rot=rotation(angle)
    p=np.array([bay['x'],bay['y']])@rot.T+shift
    bay['polygon']=(box(bay)@rot.T+shift).tolist();bay.update(x=p[0],y=p[1],yaw=bay['yaw']+angle)
    np.testing.assert_allclose(target_entrance(bay),expected,atol=1e-12)


def test_appending_entrance_preserves_all_previous_observation_values(config):
    c=copy.deepcopy(config);old=ParkingEnv(c)
    c.setdefault('observation',{})['target_entrance']=True;new=ParkingEnv(c)
    try:
        a,_=old.reset(seed=451);b,_=new.reset(seed=451)
        np.testing.assert_array_equal(a,b[:-2])
        np.testing.assert_allclose(b[-2:],target_entrance(new.bay),atol=1e-7)
        assert len(b)==len(observation_contract(c)[1])
    finally:old.close();new.close()


def test_equal_sized_bays_use_entrance_instead_of_aspect_ratio(config):
    c=copy.deepcopy(config)
    c['simulation']['action_encoding']=dict(kind='categorical_commands_v1',steering=[-1.,0.,1.],speed=[-1.,0.,1.])
    c.setdefault('observation',{})['target_entrance']=True
    c['layout']['bays'][-1].update(parking_style='parallel',width=2.3,depth=6.2)
    c['direct_ppo']=dict(target_ids=[b['id']for b in c['layout']['bays']])
    env=DummyVecEnv([lambda:ParkingEnv(c)])
    try:
        model=PPO('MlpPolicy',env,n_steps=8,batch_size=4,n_epochs=1,policy_kwargs=dict(net_arch=[16,16]))
        install(model,c,None)
        x=torch.zeros((2,env.observation_space.shape[0]));x[:,3]=1.;x[:,4]=2.3/6;x[:,5]=6.2/10
        x[0,-2:]=torch.tensor([1.,0.]);x[1,-2:]=torch.tensor([0.,-1.])
        assert model.policy.parallel_mask(x).flatten().tolist()==[False,True]
    finally:env.close()
