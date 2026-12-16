import copy
import math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from parking_rl.env import ParkingEnv
from parking_rl.direct_live import LiveParkingEnv,DirectTrialController
from parking_rl.learning import fingerprint,demonstration_weights
from parking_rl.maneuver_speed import (with_three_kph,maneuver_cap,validate_profile,
    live_command_limit,observed_speed_limit,MAX_COMMAND_MPS)
from test_speed_profile import reset_at_distance


@pytest.mark.parametrize('distance,steer,expected',[
    (8.,0.,3.),(8.,math.radians(25),1.5),(8.,math.radians(-30),1.5),
    (.8,0.,.9),(.3,math.radians(30),.9)])
def test_distance_and_steering_envelope(config,distance,steer,expected):
    c=with_three_kph(config)
    assert float(maneuver_cap(c,distance,steer))*3.6==pytest.approx(expected)


def test_profile_is_continuous_and_never_accelerates_before_wheels_unwind(config):
    c=with_three_kph(config);distances=np.linspace(0,6,1000)
    speeds=maneuver_cap(c,distances,0.)
    assert np.all(np.diff(speeds)>=0) and np.max(np.diff(speeds))<.002
    assert float(maneuver_cap(c,8.,math.radians(30),0.))*3.6==pytest.approx(1.5)
    assert float(maneuver_cap(c,8.,0.,math.radians(30)))*3.6==pytest.approx(1.5)
    assert .9<float(maneuver_cap(c,1.5,0.))*3.6<3.


@pytest.mark.parametrize('direction',[-1,1])
def test_training_and_live_commands_share_caps_including_requested_steer(config,direction):
    c=with_three_kph(config);c['simulation']['bounds']=[-100.,100.,-100.,100.]
    c['layout']['obstacles']=[]
    gym=ParkingEnv(c);live=LiveParkingEnv(c)
    try:
        for distance,steer in [(8.,0.),(8.,1.),(.4,0.),(.4,1.)]:
            reset_at_distance(gym,distance);reset_at_distance(live,distance)
            a=np.array([steer,direction],np.float32)
            expected=gym.command_targets(a);actual=live.command_targets(a)
            np.testing.assert_array_equal(actual[0],expected[0]);assert actual[1:]==pytest.approx(expected[1:])
            trial=object.__new__(DirectTrialController);trial.env=live;trial.action=a
            trial.speed_cap=MAX_COMMAND_MPS;trial.live_speed_deadband=0.;trial.phase='ppo_parking';trial.c=c['vehicle']
            assert trial.command()['speed']==pytest.approx(expected[2])
        reset_at_distance(gym,8.)
        # The actual physical model can move at the cruise ceiling, not just display it.
        for _ in range(40):
            _,_,term,trunc,_=gym.step([0.,direction])
            assert not (term or trunc)
        assert abs(gym.state.speed)*3.6>2.8
    finally:gym.close();live.close()


def test_cap_uses_measured_pose_and_wheels_rather_than_hidden_truth(config):
    c=with_three_kph(config);env=ParkingEnv(c)
    try:
        reset_at_distance(env,8.)
        env.estimate.vehicle=copy.deepcopy(env.estimate.vehicle)
        env.state.steer=env.c['max_steer']
        assert env.command_speed_cap()==pytest.approx(MAX_COMMAND_MPS)
        env.estimate.vehicle.steer=env.c['max_steer']
        assert env.command_speed_cap()*3.6==pytest.approx(1.5)
    finally:env.close()


@pytest.mark.parametrize('field,value',[
    ('final_speed_mps',.4),('turn_speed_mps',.7),('transition_distance_m',0.),
    ('turn_full_rad',0.),('turn_start_rad',math.nan)])
def test_bad_profile_rejected_before_training_or_live_use(config,field,value):
    c=with_three_kph(config);c['simulation']['maneuver_speed_profile'][field]=value
    with pytest.raises(ValueError,match='profile'):ParkingEnv(c)
    with pytest.raises(ValueError,match='profile'):live_command_limit(c)


def test_changed_profile_is_part_of_model_contract_and_legacy_limits_stay(config):
    original=fingerprint(config);c=with_three_kph(config)
    assert fingerprint(c)!=original
    changed=copy.deepcopy(c);changed['simulation']['maneuver_speed_profile']['final_distance_m']+=.1
    assert fingerprint(changed)!=fingerprint(c)
    assert live_command_limit(config)==.5 and observed_speed_limit(config)==.7
    assert live_command_limit(c)==pytest.approx(3/3.6)
    assert observed_speed_limit(c)>3/3.6
    assert fingerprint(config)==original


def test_demonstration_event_weights_use_the_same_action_dependent_scale(config):
    c=with_three_kph(config);c.setdefault('observation',{})['control_history']=True
    c['simulation']['action_speed_scale']='command_cap'
    env=ParkingEnv(c)
    try:
        raw,_=reset_at_distance(env,8.)
        actions=np.array([[1.,.8],[0.,.8]],np.float32)
        observations=np.repeat(raw[None],2,axis=0)
        # Match history to each requested physical target. Steering is already at target.
        from parking_rl.providers import observation_contract
        names=observation_contract(c)[1]
        for i,a in enumerate(actions):
            observations[i,7]=a[0]
            observations[i,names.index('last_target_steer/max')]=a[0]
            cap=float(maneuver_cap(c,8.,a[0]*env.c['max_steer'],a[0]*env.c['max_steer']))
            observations[i,names.index('last_target_speed/max')]=a[1]*cap/env.c['max_speed']
        np.testing.assert_allclose(demonstration_weights(observations,actions,c),1.)
    finally:env.close()


def test_new_speed_project_preserves_weights_and_can_continue_learning(config,tmp_path):
    import json
    import torch
    import yaml
    from stable_baselines3.common.vec_env import DummyVecEnv,VecNormalize
    from parking_rl.learning import TimedPPO,save_bundle,load_policy,train
    from parking_rl.speed_profile import build_maneuver
    source=tmp_path/'source';template=tmp_path/'template.yaml'
    config['auto_training']={'profiles':[],'resume_best':{'0':{'bundle':'old'}}}
    config['training'].update(freeze_obs_normalization=True,num_envs=1,n_steps=8,batch_size=8,
        n_epochs=1,eval_every=1000,checkpoint_every=1000,vec_normalize=True,stop_file=str(tmp_path/'STOP'))
    base=DummyVecEnv([lambda:ParkingEnv(config)]);norm=VecNormalize(base,norm_reward=False);norm.training=False
    model=TimedPPO('MlpPolicy',norm,n_steps=8,batch_size=8,n_epochs=1,
        policy_kwargs={'net_arch':[16,16]},seed=18)
    try:save_bundle(model,config,source,norm)
    finally:norm.close()
    config['training']['demonstration_anchor']={'dataset':'preserved_old_data'}
    template.write_text(yaml.safe_dump(config))
    from parking_rl.maneuver_speed_training import current_source
    state=tmp_path/'state';state.mkdir();controller=tmp_path/'controller';controller.mkdir()
    (state/'training_project.json').write_text(json.dumps({'config':str(template),'initial_bundle':'stale_seed'}))
    (state/'job.json').write_text(json.dumps({'controller':str(controller)}))
    (controller/'best_by_profile.json').write_text(json.dumps({'0':{'bundle':str(source)}}))
    assert current_source(state)==(template,source)
    output=tmp_path/'project';report=build_maneuver(source,template,output)
    from parking_rl.env import load_config
    c=load_config(output/'config.yaml')
    from parking_rl.parking_curriculum import speed_training_project
    assert speed_training_project(output/'config.yaml')['initial_bundle']==str(output/'warm_start')
    wrong=copy.deepcopy(c);wrong['simulation']['maneuver_speed_profile']['final_distance_m']+=.1
    wrong_path=tmp_path/'wrong.yaml';wrong_path.write_text(yaml.safe_dump(wrong))
    with pytest.raises(ValueError,match='differs'):speed_training_project(wrong_path)
    assert c['vehicle']==config['vehicle'] and c['layout']==config['layout']
    assert 'demonstration_anchor' not in c['training']
    assert c['speed_profile_training']['previous_demonstration_anchor']==config['training']['demonstration_anchor']
    assert c['auto_training']['resume_best']=={} and not report['active_training_changed']
    assert not report['prior_demonstration_actions_reused']
    import zipfile
    with zipfile.ZipFile(source/'model.zip')as a,zipfile.ZipFile(output/'warm_start/model.zip')as b:
        assert a.read('policy.pth')==b.read('policy.pth')
        assert a.read('policy.optimizer.pth')==b.read('policy.optimizer.pth')
    with pytest.raises(ValueError,match='schema/scales'):load_policy(source,c)
    result=train(c,tmp_path/'run',16,'rear_parking/configs/validation.json',output/'warm_start')
    assert result['environment_steps']==16
    new,normalizer=load_policy(tmp_path/'run/final',c)
    try:assert new.num_timesteps==16 and not normalizer.training
    finally:normalizer.close()


def test_explicit_speed_switch_preserves_active_training_and_project(config,tmp_path,monkeypatch):
    import json
    import yaml
    from parking_rl import parking_curriculum as module
    state=tmp_path/'state';state.mkdir();p=state/'training_project.json'
    original={'config':'old_config','initial_bundle':'old_model'};p.write_text(json.dumps(original))
    (state/'job.json').write_text(json.dumps({'pid':10,'controller':'old_job'}))
    monkeypatch.setattr(module,'STATE',state);monkeypatch.setattr(module,'build',lambda:'old_config')
    monkeypatch.setattr(module,'alive',lambda *_:True)
    monkeypatch.setattr(module,'speed_training_project',lambda *_:{'config':'new','initial_bundle':'new_model'})
    with pytest.raises(RuntimeError,match='Save and stop'):
        module.launch(SimpleNamespace(config='new_config'))
    assert json.loads(p.read_text())==original
