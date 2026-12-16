import copy
import fcntl
import json
from pathlib import Path
import pytest
import torch
import yaml
from parking_rl import auto_train as auto
from parking_rl.env import load_config,ParkingEnv
from parking_rl.learning import train,load_policy,fixed_cases
from parking_rl.live_view import resolve_run

ROOT=Path(__file__).resolve().parents[1]


def test_sparse_evaluation_never_uses_quick_checks_for_selection(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=10,full_evaluation_every=10,
        quick_evaluation_every=2,quick_evaluation_cases=3,validate_baseline=False)
    path.write_text(yaml.safe_dump(c));calls=fake_runtime(monkeypatch,[summary(1)]*4+[summary(0)])
    auto.run_auto(path,tmp_path/'auto')
    history=json.loads((tmp_path/'auto/history.json').read_text())
    assert len(calls)==10
    assert [h['round'] for h in history if h['evaluation_kind']=='quick']==[2,4,6,8]
    assert [h['round'] for h in history if h['validation'] is not None]==[10]
    assert all(h['stale_rounds']==0 for h in history[:9])
    assert history[-1]['validation']['aggregate']['success_rate']==0
    selected=json.loads((tmp_path/'auto/best_by_profile.json').read_text())
    assert selected['0']['metrics']['success_rate']==0
    assert all((tmp_path/f'auto/round_{i:03d}/quick_validation.json').exists() for i in [2,4,6,8])
    assert not (tmp_path/'auto/round_002/auto_validation.json').exists()


def test_quick_selection_covers_every_group_without_changing_cases():
    cases=[dict(name=f'{group}_{i}',stage=3,task_group=group) for group in ['ordinary','full','entry','finish'] for i in range(100)]
    chosen=auto.quick_cases(cases,40)
    from collections import Counter
    assert Counter(r['task_group'] for r in chosen)==dict.fromkeys(['ordinary','full','entry','finish'],10)
    assert all(row in cases for row in chosen)
    assert chosen==auto.quick_cases(cases,40)
    with pytest.raises(ValueError):auto.quick_cases(cases,3)


def test_bounded_study_always_finishes_with_full_evaluation(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=3,full_evaluation_every=10,quick_evaluation_every=2,
        quick_evaluation_cases=3,validate_baseline=False)
    path.write_text(yaml.safe_dump(c));fake_runtime(monkeypatch,[summary(0),summary(0)])
    auto.run_auto(path,tmp_path/'auto')
    history=json.loads((tmp_path/'auto/history.json').read_text())
    assert [row['evaluation_kind'] for row in history]==['none','quick','full']
    assert (tmp_path/'auto/round_003/auto_validation.json').exists()


@pytest.mark.parametrize('setting',[dict(full_evaluation_every=0),dict(full_evaluation_every=2.5),dict(quick_evaluation_every=-1)])
def test_bad_evaluation_cadence_rejected(setting):
    with pytest.raises(ValueError):auto.evaluation_kind(1,setting)


def setup_config(config,tmp_path,profiles=1):
    manifest=tmp_path/'validation.json'
    cases=fixed_cases(ROOT/'configs/validation.json')
    manifest.write_text(json.dumps({'split':'validation','cases':[next(c for c in cases if c['stage']==s) for s in (1,2,3)]}))
    config['simulation'].update(horizon=.2,aisle_start={})
    config['training'].update(n_steps=16,batch_size=8,n_epochs=1,checkpoint_every=16,
                              curriculum=False,vec_normalize=True,learning_rate=.00013,ent_coef=.012)
    config['auto_training']=dict(steps_per_round=32,max_rounds=2,promotion_success=.8,
        retention_success=.6,promotion_checks=1,plateau_rounds=10,
        profiles=[dict(name=f'profile_{i}',aisle_start={},validation=str(manifest)) for i in range(profiles)])
    path=tmp_path/'config.yaml';path.write_text(yaml.safe_dump(config));return path


def summary(success=0,error=4):
    metrics=dict(success_rate=success,mean_position_error=error,timeout_rate=1-success)
    return dict(stages={str(s):dict(metrics) for s in (1,2,3)},aggregate=metrics)


def fake_runtime(monkeypatch,results):
    calls=[];sequence=iter(results)
    def fake_train(config,path,steps,manifest,resume):
        calls.append(dict(config=copy.deepcopy(config),resume=resume))
        (path/'final').mkdir(parents=True)
        return dict(environment_steps=steps,wall_seconds=.01)
    monkeypatch.setattr(auto,'train',fake_train)
    monkeypatch.setattr(auto,'load_policy',lambda *a:(None,None))
    monkeypatch.setattr(auto,'evaluate',lambda *a,**kw:next(sequence))
    return calls


def test_real_automatic_rounds_resume_weights_stats_and_parameters(config,tmp_path):
    path=setup_config(config,tmp_path);output=tmp_path/'auto'
    auto.run_auto(path,output)
    state=json.loads((output/'auto_status.json').read_text())
    assert state['phase']=='budget_complete' and len(state['history'])==2
    first=output/'round_001/final';second=output/'round_002'
    initial=json.loads((second/'initial/metadata.json').read_text())
    assert initial['timesteps']==32
    model,norm=load_policy(second/'final',config)
    before,norm1=load_policy(first,config)
    resumed,resumed_norm=load_policy(second/'initial',config)
    try:
        assert all(torch.equal(value,resumed.policy.state_dict()[key]) for key,value in before.policy.state_dict().items())
        assert resumed_norm.obs_rms.count==norm1.obs_rms.count
        assert model.num_timesteps==64 and model.seed==config['training']['seed']+202
        assert model.learning_rate==.00013 and model.ent_coef==.012
        assert norm.obs_rms.count>norm1.obs_rms.count and not norm.training
    finally:norm.close();norm1.close();resumed_norm.close()
    assert resolve_run(output)==second
    with pytest.raises(ValueError,match='new output'):auto.run_auto(path,output)


def test_promotes_only_with_earlier_performance_retained(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path,profiles=2)
    failed_retention=summary(1);failed_retention['stages']['1']['success_rate']=0
    calls=fake_runtime(monkeypatch,[failed_retention,summary(1)])
    auto.run_auto(path,tmp_path/'auto')
    state=json.loads((tmp_path/'auto/auto_status.json').read_text())
    assert [h['profile'] for h in state['history']]==[0,0]
    assert state['profile']==1 and len(calls)==2


def test_plateau_stops_and_preserves_stronger_baseline(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path)
    c=load_config(path);c['auto_training']['plateau_rounds']=2;path.write_text(yaml.safe_dump(c))
    calls=fake_runtime(monkeypatch,[summary(),summary(),summary()])
    output=tmp_path/'auto';auto.run_auto(path,output,resume='original_bundle')
    state=json.loads((output/'auto_status.json').read_text())
    assert state['phase']=='needs_review' and state['model']=='original_bundle'
    assert calls[1]['resume']=='original_bundle'
    assert (output/'diagnosis.json').exists()


def test_duplicate_controller_lock_rejected(config,tmp_path):
    path=setup_config(config,tmp_path);output=tmp_path/'auto';output.mkdir()
    with (output/'.controller.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with pytest.raises(RuntimeError,match='already running'):auto.run_auto(path,output)


def test_stop_request_saves_final_bundle(config,tmp_path):
    path=setup_config(config,tmp_path);stop=tmp_path/'STOP';stop.touch()
    config['training']['stop_file']=str(stop)
    result=train(config,tmp_path/'train',32,tmp_path/'validation.json')
    assert result['stop_reason']=='stop_requested' and result['environment_steps']==1
    assert (tmp_path/'train/final/model.zip').exists()


def test_all_auto_validation_starts_valid_and_disjoint_from_final_test():
    config=load_config(ROOT/'configs/auto_aisle.yaml');env=ParkingEnv(config)
    held=json.loads(Path(config['auto_training']['held_out']).read_text())
    signatures=lambda rows:{json.dumps(c['options'],sort_keys=True) for c in rows}
    try:
        for profile in config['auto_training']['profiles']:
            manifest=json.loads(Path(profile['validation']).read_text())
            assert manifest['split']=='validation' and len(manifest['cases'])==44
            assert not signatures(manifest['cases']) & signatures(held['cases'])
            for case in manifest['cases']:
                _,info=env.reset(seed=case['seed'],options=case['options']|{'stage':case['stage']})
                assert not env._collision() and not env._outside()
                if case['stage']==3:assert info['start_kind']=='aisle'
    finally:env.close()


def test_progress_comparison_requires_real_gain():
    assert auto.better(dict(success_rate=.2,mean_position_error=10),dict(success_rate=.1,mean_position_error=1))
    assert auto.better(dict(success_rate=0,mean_position_error=3.7),dict(success_rate=0,mean_position_error=4))
    assert not auto.better(dict(success_rate=0,mean_position_error=3.95),dict(success_rate=0,mean_position_error=4))
    assert not auto.better(dict(success_rate=.1,mean_position_error=1),dict(success_rate=.2,mean_position_error=10))


def test_comparison_time_limit_is_separate_from_training_and_recorded(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path);c['simulation']['horizon']=180.
    c['auto_training'].update(max_rounds=1,comparison_horizon_seconds=80.,comparison_manifests=[str(tmp_path/'validation.json')])
    path.write_text(yaml.safe_dump(c));seen=[];calls=fake_runtime(monkeypatch,[])
    def evaluate_at_limit(model,configuration,*args,**kwargs):
        limit=configuration['simulation']['horizon'];seen.append(limit)
        return dict(summary(1),horizon_seconds=limit)
    monkeypatch.setattr(auto,'evaluate',evaluate_at_limit)
    output=tmp_path/'auto';auto.run_auto(path,output)
    assert calls[0]['config']['simulation']['horizon']==180.
    assert seen==[180.,80.]
    assert json.loads((output/'round_001/auto_validation.json').read_text())['horizon_seconds']==180.
    assert json.loads((output/'round_001/comparison_validation.json').read_text())['horizon_seconds']==80.


def test_line_aware_comparison_and_promotion(config,tmp_path,monkeypatch):
    prior=dict(success_rate=0,mean_position_error=4,mean_line_contact_seconds=2.)
    assert auto.better(dict(prior,mean_line_contact_seconds=1.),prior)
    assert not auto.better(dict(prior,mean_position_error=3,mean_line_contact_seconds=3.),prior)
    assert not auto.better(dict(prior,mean_position_error=10,mean_line_contact_seconds=0.),prior)
    path=setup_config(config,tmp_path,profiles=2);c=load_config(path)
    c['auto_training']['max_line_violation_rate']=.1;path.write_text(yaml.safe_dump(c))
    result=summary(1)
    for values in result['stages'].values():values['line_violation_rate']=.5
    fake_runtime(monkeypatch,[result,result]);auto.run_auto(path,tmp_path/'auto')
    state=json.loads((tmp_path/'auto/auto_status.json').read_text())
    assert state['profile']==0 and not state['history'][-1]['lines_passed']


def test_successful_centering_breaks_tie_without_overriding_line_cost():
    previous=dict(success_rate=.5,mean_position_error=.1,mean_line_contact_seconds=1.,mean_success_center_error_m=.08)
    assert auto.better(dict(previous,mean_success_center_error_m=.06),previous)
    assert not auto.better(dict(previous,success_rate=.4,mean_success_center_error_m=0.),previous)
    assert not auto.better(dict(previous,mean_line_contact_seconds=2.,mean_success_center_error_m=0.),previous)
    assert not auto.better(dict(previous,mean_position_error=1.,mean_success_center_error_m=0.),previous)


def test_latest_model_continues_through_plateau_with_separate_best(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=4,plateau_rounds=2,resume_strategy='latest',plateau_action='report')
    path.write_text(yaml.safe_dump(c));output=tmp_path/'auto'
    calls=fake_runtime(monkeypatch,[summary() for _ in range(5)])
    auto.run_auto(path,output,resume='original_bundle')
    assert len(calls)==4
    assert calls[0]['resume']=='original_bundle'
    assert calls[1]['resume']==str(output/'round_001/final')
    assert calls[2]['resume']==str(output/'round_002/final')
    assert calls[3]['resume']==str(output/'round_003/final')
    state=json.loads((output/'auto_status.json').read_text())
    assert state['phase']=='budget_complete' and state['round']==4
    assert state['model']==str(output/'round_004/final') and state['best_model']=='original_bundle'
    assert (output/'round_002/diagnosis.json').exists()
    assert json.loads((output/'best_by_profile.json').read_text())['0']['bundle']=='original_bundle'


def test_real_continuous_round_timesteps_increase(config,tmp_path):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=3,steps_per_round=16,plateau_rounds=1,
                              resume_strategy='latest',plateau_action='report')
    path.write_text(yaml.safe_dump(c));output=tmp_path/'auto'
    auto.run_auto(path,output)
    counts=[]
    for number in (1,2,3):
        run=output/f'round_{number:03}'
        counts.append(json.loads((run/'initial/metadata.json').read_text())['timesteps'])
        benchmark=json.loads((run/'benchmark.json').read_text())
        assert benchmark['final_timesteps']-benchmark['initial_timesteps']==16
    assert counts==[0,16,32]
    assert json.loads((output/'round_003/final/metadata.json').read_text())['timesteps']==48


def test_unlimited_rounds_do_not_stop_on_budget_or_validation_target(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=None,stop_on_target=False,resume_strategy='latest',plateau_action='report')
    path.write_text(yaml.safe_dump(c));output=tmp_path/'auto'
    calls=fake_runtime(monkeypatch,[summary(1),summary(1),summary(1)])
    fake_train=auto.train
    def stop_after_third(*args):
        result=fake_train(*args)
        if len(calls)==3:(output/'STOP').touch()
        return result
    monkeypatch.setattr(auto,'train',stop_after_third)
    auto.run_auto(path,output)
    state=json.loads((output/'auto_status.json').read_text())
    assert state['max_rounds'] is None and state['phase']=='stopped' and len(calls)==3
    assert calls[-1]['resume']==str(output/'round_002/final')
    assert (output/'round_001/validation_target_met.json').exists()


def test_restoring_best_weights_keeps_real_interaction_clock(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=3,steps_per_round=16,plateau_rounds=1,
                              resume_strategy='best',plateau_action='report')
    path.write_text(yaml.safe_dump(c));output=tmp_path/'auto'
    monkeypatch.setattr(auto,'evaluate',lambda *a,**kw:summary())
    auto.run_auto(path,output)
    assert [json.loads((output/f'round_{i:03}/initial/metadata.json').read_text())['timesteps'] for i in (1,2,3)]==[0,16,32]
    assert json.loads((output/'round_003/final/metadata.json').read_text())['timesteps']==48
    initial,_=load_policy(output/'round_003/initial',c)
    best,_=load_policy(output/'round_001/final',c)
    assert all(torch.equal(v,initial.policy.state_dict()[k]) for k,v in best.policy.state_dict().items())


def test_explicit_old_start_retention_is_evaluated_before_promotion(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training']['retention_manifests']=[str(tmp_path/'validation.json')]
    path.write_text(yaml.safe_dump(c));output=tmp_path/'auto'
    fake_runtime(monkeypatch,[summary(1),summary(0),summary(1),summary(1)])
    auto.run_auto(path,output)
    state=json.loads((output/'auto_status.json').read_text())
    assert not state['history'][0]['retention_passed'] and state['history'][1]['retention_passed']
    assert (output/'round_001/prior_profiles_validation.json').exists()


def test_latest_training_accumulates_then_rolls_back_after_three_bad_rounds(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=4,resume_strategy='latest',plateau_action='report',
        selection_metric='clean_success_rate',selection_retention_guard=True,
        retention_manifests=[str(tmp_path/'validation.json')],rollback_after_bad_rounds=3,
        rollback_success_drop=.2,promotion_success=1.)
    path.write_text(yaml.safe_dump(c));output=tmp_path/'auto'
    def clean(value):
        result=summary(value)
        for metric in [result['aggregate'],*result['stages'].values()]:
            metric.update(clean_success_rate=value,line_violation_rate=0.)
        return result
    results=[clean(.9),clean(.875)]
    for value in (.6,.55,.5,.9):results.extend([clean(value),clean(.875)])
    calls=fake_runtime(monkeypatch,results);auto.run_auto(path,output,resume='original_bundle')
    assert [x['resume'] for x in calls]==['original_bundle',str(output/'round_001/final'),
                                           str(output/'round_002/final'),'original_bundle']
    assert [x['config']['training']['resume_timestep_floor'] for x in calls]==[0,32,64,96]
    history=json.loads((output/'history.json').read_text())
    assert [h['rolled_back'] for h in history]==[False,False,True,False]
    assert history[2]['bundle']==str(output/'round_003/final')


def test_clean_success_improvement_cannot_replace_best_after_retention_loss(config,tmp_path,monkeypatch):
    path=setup_config(config,tmp_path);c=load_config(path)
    c['auto_training'].update(max_rounds=1,resume_strategy='latest',plateau_action='report',
        selection_metric='clean_success_rate',selection_retention_guard=True,selection_retention_drop=.125,
        retention_manifests=[str(tmp_path/'validation.json')])
    path.write_text(yaml.safe_dump(c));output=tmp_path/'auto'
    def clean(value):
        result=summary(value)
        for metric in [result['aggregate'],*result['stages'].values()]:metric['clean_success_rate']=value
        return result
    fake_runtime(monkeypatch,[clean(.6),clean(.875),clean(.9),clean(.5)])
    auto.run_auto(path,output,resume='original_bundle')
    best=json.loads((output/'best_by_profile.json').read_text())['0']
    assert best['bundle']=='original_bundle'
    row=json.loads((output/'history.json').read_text())[0]
    assert not row['improved'] and not row['selection_retention_passed']
