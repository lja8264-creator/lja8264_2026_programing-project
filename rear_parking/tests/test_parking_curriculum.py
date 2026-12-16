import copy
import json
import math
from pathlib import Path
import numpy as np
import pytest
import torch
import yaml
from shapely.geometry import Polygon
from shapely.affinity import translate
from parking_rl import auto_train as auto
from parking_rl.auto_train import apply_profile,promotion_passed
from parking_rl.env import ParkingEnv,load_config
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.learning import train,load_policy,fixed_cases
from parking_rl.model import State,footprint
from parking_rl.near_bay_starts import free_aisle
from parking_rl.live_view import TrainingReplay
from parking_rl.parking_curriculum import continuous_settings,latest_saved_bundle,guarded_resume,curriculum_case_settings,explicit_resume

PROJECT=Path('rear_parking/configs/ppo_parking_curriculum_v6')


def test_custom_partial_to_whole_curriculum_survives_launcher_and_keeps_profile_anchor(config):
    config['simulation'].setdefault('aisle_start',{})
    profiles=[{'name':'partial','demonstration_anchor':{'dataset':'partial_data'}},
              {'name':'whole','demonstration_anchor':{'dataset':'whole_data'}}]
    config['auto_training']={'profiles':profiles,'custom_curriculum':True,'resume_best':{'0':{'bundle':'mixed_model'}}}
    c=curriculum_case_settings(config,reset_progress=True)
    assert c['auto_training']['profiles']==profiles
    assert c['auto_training']['case_mode']=='curriculum'and c['auto_training']['resume_best']=={}
    c['auto_training']['start_profile']=1;c['auto_training']['resume_best']={'1':{'bundle':'whole_model'}}
    curriculum_case_settings(c,reset_progress=False)
    assert c['auto_training']['start_profile']==1 and c['auto_training']['resume_best']
    apply_profile(c,{'demonstration_anchor':profiles[0]['demonstration_anchor']})
    assert c['training']['demonstration_anchor']['dataset']=='partial_data'
    c['training']['demonstration_anchor']['dataset']='changed'
    assert profiles[0]['demonstration_anchor']['dataset']=='partial_data'


def test_explicit_candidate_resume_checks_contract_hash_and_preserves_real_clock(config,tmp_path):
    c=copy.deepcopy(config);c['simulation'].update(horizon=.2,aisle_start={})
    c['training'].update(n_steps=8,batch_size=8,n_epochs=1,eval_every=1000,checkpoint_every=1000)
    train(c,tmp_path/'run',8,'rear_parking/configs/validation.json')
    bundle=tmp_path/'run/final';c['auto_training']={'resume_best':{'0':{'bundle':'old_validation'}}}
    c['training']['resume_timestep_floor']=1000
    assert explicit_resume(c,bundle)==bundle
    assert c['training']['resume_timestep_floor']==1000 and c['auto_training']['resume_best']=={}
    wrong=copy.deepcopy(c);wrong['vehicle']['max_speed']*=2
    with pytest.raises(ValueError,match='contract differs'):explicit_resume(wrong,bundle)
    with (bundle/'model.zip').open('ab')as f:f.write(b'changed')
    with pytest.raises(ValueError,match='hash mismatch'):explicit_resume(c,bundle)


def test_explicit_retention_guard_survives_continuous_launcher_and_resume(config,tmp_path):
    config['auto_training']={'protect_validated_policy':True,'start_profile':0}
    best=tmp_path/'best';latest=tmp_path/'latest'
    for directory,steps in [(best,100),(latest,500)]:
        directory.mkdir();(directory/'metadata.json').write_text(json.dumps({'timesteps':steps}))
        (directory/'config.yaml').write_text(yaml.safe_dump(config))
    config['auto_training']['resume_best']={'0':{'bundle':str(best)}}
    c=continuous_settings(config)
    assert c['auto_training']['resume_strategy']=='best'
    assert c['auto_training']['validate_baseline']
    assert c['auto_training']['rollback_after_bad_rounds']==1
    assert guarded_resume(c,latest)==best
    assert c['training']['resume_timestep_floor']==500
    c['training']['resume_timestep_floor']=700
    assert guarded_resume(c,latest)==best
    assert c['training']['resume_timestep_floor']==700
    c['auto_training']['protect_validated_policy']=False
    assert guarded_resume(c,latest)==latest


def test_bootstrap_accumulates_learning_but_keeps_measured_rollback(config):
    config['auto_training']={'protect_validated_policy':True,'accumulate_updates':True,
        'selection_retention_guard':True,'selection_retention_drop':0.}
    auto=continuous_settings(config)['auto_training']
    assert auto['resume_strategy']=='latest' and auto['rollback_after_bad_rounds']==3
    assert auto['rollback_success_drop']==0. and auto['rollback_retention_drop']==0.
    assert auto['selection_retention_guard'] and auto['selection_retention_drop']==0.


def test_guarded_resume_rejects_different_observation_contract(config,tmp_path):
    config['auto_training']={'protect_validated_policy':True,'resume_best':{'0':{'bundle':str(tmp_path)}}}
    wrong=copy.deepcopy(config);wrong['vehicle']['max_speed']*=2
    (tmp_path/'config.yaml').write_text(yaml.safe_dump(wrong))
    with pytest.raises(ValueError,match='contract differs'):guarded_resume(config,tmp_path)


@pytest.fixture(scope='module')
def course():return load_config(PROJECT/'config.yaml')


def test_all_levels_have_disjoint_evaluation_and_realistic_D_starts(course):
    allowed=free_aisle(course);train_rows=[];valid_rows=[];held_rows=[]
    profiles=course['auto_training']['profiles']
    assert [len(p['target_ids']) for p in profiles]==[1,1,1,3,11,21]
    for p in profiles:
        bank=json.loads(Path(p['start_bank']).read_text())['starts']
        valid=[c['options'] for c in fixed_cases(p['validation'])]
        held=[c['options'] for c in fixed_cases(p['held_out'])]
        assert len(valid)>=100
        train_rows+=bank;valid_rows+=valid;held_rows+=held
        for row in bank+valid+held:
            assert course['layout']['bays'][row['bay_index']]['id'] in p['target_ids']
            s=State(**row['state']);assert s.gear==1 and s.speed==0. and s.steer==0.
            body=Polygon(footprint(s,course['vehicle']))
            previous=translate(body,xoff=-2*math.cos(s.yaw),yoff=-2*math.sin(s.yaw))
            assert allowed.covers(body.union(previous).convex_hull.buffer(.12))
    sig=lambda rows:{json.dumps(r['state'],sort_keys=True) for r in rows}
    assert not sig(train_rows)&(sig(valid_rows)|sig(held_rows))
    assert not sig(valid_rows)&sig(held_rows)
    narrow=json.loads(Path(profiles[0]['start_bank']).read_text())['starts']
    assert max(r['state']['x'] for r in narrow)-min(r['state']['x'] for r in narrow)<=.2
    assert max(r['state']['yaw'] for r in narrow)-min(r['state']['yaw'] for r in narrow)<=math.radians(4)


def test_reset_preserves_hidden_features_but_changes_saturated_output_and_noise(course):
    audit=json.loads((PROJECT/'warm_start/reset_audit.json').read_text())
    source=Path(audit['source']);old_config=load_config(source/'config.yaml')
    old,on=load_policy(source,old_config);new,nn=load_policy(PROJECT/'warm_start',course)
    try:
        assert new.use_sde and new.policy.squash_output and new.sde_sample_freq==8
        for name in audit['copied_hidden_parameters']:
            assert torch.equal(old.policy.state_dict()[name],new.policy.state_dict()[name])
        assert not torch.equal(old.policy.action_net.weight,new.policy.action_net.weight)
        assert torch.count_nonzero(new.policy.value_net.weight)==0
        np.testing.assert_array_equal(on.obs_rms.mean,nn.obs_rms.mean)
        assert audit['new_deterministic_steering_limit_fraction']==0.
        assert audit['new_stochastic_steering_limit_fraction']<.05
        assert all(.2<s<.6 for s in audit['sampled_action_std'])
        assert not new.policy.optimizer.state
        with pytest.raises(ValueError,match='schema/scales'):load_policy(source,course)
    finally:on.close();nn.close()


def test_new_normalized_speed_uses_actual_cap_instead_of_hidden_extra_clipping(course):
    e=DirectParkingEnv(course)
    try:
        e.reset(seed=1);cap=e.command_speed_cap()
        e.step([.2,.5]);assert e.last_action[1]*e.c['max_speed']==pytest.approx(.5*cap)
        e.reset(seed=1);e.step([.2,-.5]);assert e.last_action[1]*e.c['max_speed']==pytest.approx(-.5*cap)
    finally:e.close()


def result(success,targets):
    metrics=dict(success_rate=success,clean_success_rate=success,mean_position_error=4.,
        timeout_rate=1-success,mean_steering_limit_fraction=0.,line_violation_rate=0.)
    return dict(aggregate=metrics,stages={'3':dict(metrics)},targets={key:dict(metrics) for key in targets})


def test_promotion_cannot_hide_a_failed_bay_or_missing_retention(course):
    a=course['auto_training'];r=result(.9,['a','b'])
    assert promotion_passed(r,True,True,a,['a','b'])
    r['targets']['b']['success_rate']=.7
    assert not promotion_passed(r,True,True,a,['a','b'])
    assert not promotion_passed(result(.9,['a']),True,True,a,['a','b'])
    assert not promotion_passed(result(.9,['a','b']),False,True,a,['a','b'])


def fake_controller(monkeypatch,course,tmp_path,successes):
    c=copy.deepcopy(course);c['auto_training'].update(max_rounds=len(successes),plateau_rounds=20)
    path=tmp_path/'config.yaml';path.write_text(yaml.safe_dump(c))
    calls=[];rates=iter(successes)
    def fake_train(config,output,steps,manifest,resume,**kwargs):
        calls.append(copy.deepcopy(config));assert kwargs['env_factory'] is DirectParkingEnv
        (output/'final').mkdir(parents=True)
        return dict(environment_steps=steps,wall_seconds=.01)
    def fake_eval(model,config,cases,*a,**kw):
        assert len(cases)>=100
        return result(next(rates),config['direct_ppo']['target_ids'])
    monkeypatch.setattr(auto,'train',fake_train)
    monkeypatch.setattr(auto,'load_policy',lambda *a:(None,None))
    monkeypatch.setattr(auto,'evaluate',fake_eval)
    output=tmp_path/'auto';auto.run_auto(path,output,PROJECT/'warm_start')
    return json.loads((output/'auto_status.json').read_text()),calls,output


def test_two_consecutive_passes_are_required_before_expanding(course,tmp_path,monkeypatch):
    state,calls,_=fake_controller(monkeypatch,course,tmp_path,[.8,.79,.85,.9])
    assert [row['profile'] for row in state['history']]==[0,0,0,0]
    assert state['profile']==1
    assert all(c['direct_ppo']['target_ids']==['angled_01'] for c in calls)
    assert state['method_environment_steps']==4096*4


def test_three_zero_success_checks_stop_without_promoting(course,tmp_path,monkeypatch):
    c=copy.deepcopy(course);c['auto_training']['zero_success_stop_rounds']=3
    state,_,output=fake_controller(monkeypatch,c,tmp_path,[0.,0.,0.,0.])
    assert state['phase']=='needs_review' and state['profile']==0
    assert len(state['history'])==3
    assert json.loads((output/'diagnosis.json').read_text())['zero_success_rounds']==3


def test_resuming_does_not_clear_previous_zero_success_checks(course,tmp_path,monkeypatch):
    c=copy.deepcopy(course);c['auto_training'].update(resume_zero_success_rounds=2,zero_success_stop_rounds=3)
    state,_,_=fake_controller(monkeypatch,c,tmp_path,[0.])
    assert state['phase']=='needs_review' and state['zero_success_rounds']==3
    assert len(state['history'])==1


def test_continuous_training_accumulates_latest_weights_until_manual_stop(course,tmp_path,monkeypatch):
    c=continuous_settings(copy.deepcopy(course));c['auto_training']['plateau_rounds']=1
    c['auto_training']['resume_zero_success_rounds']=3
    assert c['auto_training']['max_rounds'] is None
    assert not c['auto_training']['zero_success_stop_rounds'] and not c['auto_training']['steering_limit_stop_rounds']
    path=tmp_path/'continuous.yaml';path.write_text(yaml.safe_dump(c));output=tmp_path/'auto';calls=[]
    def fake_train(config,run,steps,manifest,resume,**kwargs):
        calls.append(resume);(run/'final').mkdir(parents=True)
        if len(calls)==5:(output/'STOP').touch()
        return dict(environment_steps=steps,wall_seconds=.01)
    monkeypatch.setattr(auto,'train',fake_train)
    monkeypatch.setattr(auto,'load_policy',lambda *a:(None,None))
    monkeypatch.setattr(auto,'evaluate',lambda *a,**kw:result(0.,['angled_01']))
    auto.run_auto(path,output,PROJECT/'warm_start')
    state=json.loads((output/'auto_status.json').read_text())
    assert state['phase']=='stopped' and state['max_rounds'] is None and len(calls)==5
    assert state['zero_success_rounds']==7
    assert calls[1:]==[str(output/f'round_{i:03d}/final') for i in range(1,5)]
    assert (output/'round_004/diagnosis.json').exists()


def test_latest_checkpoint_resumption_does_not_revert_to_the_older_best(tmp_path):
    def bundle(path,step,normalization=False):
        path.mkdir(parents=True)
        (path/'metadata.json').write_text(json.dumps(dict(timesteps=step,normalization=normalization)))
        (path/'model.zip').write_bytes(b'checkpoint')
    root=tmp_path/'controller';bundle(root/'round_001/final',20);bundle(root/'round_002/final',30)
    bundle(root/'round_003/checkpoint_40',40,True)
    assert latest_saved_bundle(root,'older_best')==root/'round_002/final'
    (root/'round_003/checkpoint_40/vecnormalize.pkl').write_bytes(b'stats')
    assert latest_saved_bundle(root,'older_best')==root/'round_003/checkpoint_40'


def test_bounded_policy_can_train_resume_and_reconstruct_its_real_actions(course,tmp_path):
    c=copy.deepcopy(course);c.pop('auto_training')
    c['simulation']['horizon']=1.
    c['training'].update(n_steps=16,batch_size=8,n_epochs=1,checkpoint_every=16,eval_every=1000,
                         stop_file=str(tmp_path/'STOP'))
    first=tmp_path/'first'
    train(c,first,16,PROJECT/'one_bay_narrow/validation.json',PROJECT/'warm_start',env_factory=DirectParkingEnv)
    second=tmp_path/'second'
    report=train(c,second,16,PROJECT/'one_bay_narrow/validation.json',first/'final',env_factory=DirectParkingEnv)
    assert report['environment_steps']==16
    model,norm=load_policy(second/'final',c)
    try:assert model.use_sde and model.policy.squash_output and torch.isfinite(model.policy.log_std).all()
    finally:norm.close()
    replay=TrainingReplay(second)
    try:
        replay.poll();assert replay.follow() and replay.max_verified_error<1e-8
        assert replay.current['target_id']=='angled_01'
        assert replay.current['state']['gear']==1
    finally:replay.close()
