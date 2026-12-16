import contextlib
import json
from pathlib import Path
from types import SimpleNamespace
from parking_rl import fresh_multimap_training as controller


def test_failed_maneuver_validation_resumes_retained_bundle(monkeypatch,tmp_path):
    project=tmp_path/'project';project.mkdir();root=project/'continuous';root.mkdir()
    anchor=project/'anchor';anchor.mkdir();(anchor/'metadata.json').write_text('{"timesteps":0}')
    rule=dict(manifest='maneuvers',reference_bundle=str(anchor),reference_metrics=dict(
        attempts=2,parallel_success=1,other_success=1,switches=4,ready_failures=0),
        learning_rate_backoff=dict(after_rejections=2,factor=.5,minimum=1e-6))
    config=dict(training=dict(seed=1,learning_rate=3e-5,evaluation_workers=1,maneuver_retention=rule,
        controller_evaluation=dict(quick_every_rounds=1,full_every_rounds=1,legacy_every_rounds=100)),
        multimap_training=dict(start_stage=0))
    (project/'validation_manifests.json').write_text(json.dumps({'0':'stage'}))
    (root/'auto_status.json').write_text(json.dumps(dict(profile=0,resume=str(anchor))))
    monkeypatch.setattr(controller,'load_config',lambda path:config)
    monkeypatch.setattr(controller,'fixed_cases',lambda path:[dict(name=str(path))])
    monkeypatch.setattr(controller.signal,'signal',lambda *args:None)
    monkeypatch.setattr(controller,'TrainingSession',lambda:SimpleNamespace(
        evaluation_guard=lambda path:contextlib.nullcontext(),close=lambda:None))
    resumes=[];rates=[]
    def train(c,folder,steps,manifest,resume,**kwargs):
        resumes.append(Path(resume));rates.append(c['training']['learning_rate']);folder.mkdir();(folder/'final').mkdir()
        if len(resumes)==3:(root/'STOP').touch()
        return dict(environment_steps=4096,stability_guard={})
    monkeypatch.setattr(controller,'train',train)
    def assess(bundle,c,cases,*args,**kwargs):
        # Aggregate success alone looks excellent, but the second assessment
        # detects an unacceptable return of repeated gear changes.
        episodes=[dict(parking_style=style,reason='success',line_crossings=0,
            gear_switches=40,parking_ready_failure=False)for style in ('parallel','ordinary')]
        return dict(aggregate=dict(clean_success_rate=1.),maps={'main':dict(clean_success_rate=1.)},
            task_groups={},episodes=episodes)
    monkeypatch.setattr(controller,'assessment',assess)
    controller.run(project,root)
    assert resumes==[anchor,anchor,anchor]
    assert rates==[3e-5,3e-5,1.5e-5]
    status=json.loads((root/'auto_status.json').read_text())
    assert status['phase']=='stopped'
    assert status['history'][0]['rollback_reason']=='maneuver_retention'
    assert status['history'][0]['maneuver_retention']['reasons']==['repeated_shifts']
    assert status['maneuver_anchor']['bundle']==str(anchor)
    assert status['effective_learning_rate']==1.5e-5


def test_restart_keeps_rollback_choice_instead_of_newest_rejected_weights(tmp_path,monkeypatch):
    anchor=tmp_path/'anchor';anchor.mkdir();(anchor/'metadata.json').write_text('{}')
    rejected=tmp_path/'round_016/final';rejected.mkdir(parents=True)
    monkeypatch.setattr(controller,'latest_saved_bundle',lambda *args:rejected)
    for phase in ('continuing','stopped'):
        assert controller.continuation_bundle(tmp_path,dict(phase=phase,resume=str(anchor)),anchor)==anchor
    report=rejected.parent/'maneuver_validation.json'
    report.write_text(json.dumps(dict(decision=dict(retained=False))))
    previous=dict(phase='validating_maneuvers',active_run=str(rejected.parent),maneuver_anchor=dict(bundle=str(anchor)))
    assert controller.continuation_bundle(tmp_path,previous,rejected)==anchor
    assert controller.continuation_bundle(tmp_path,dict(phase='training'),anchor)==rejected


def test_sustained_maneuver_retention_recovers_backed_off_learning_rate(monkeypatch,tmp_path):
    project=tmp_path/'project';project.mkdir();root=project/'continuous';root.mkdir()
    anchor=project/'anchor';anchor.mkdir();(anchor/'metadata.json').write_text('{"timesteps":0}')
    rule=dict(manifest='maneuvers',reference_bundle=str(anchor),reference_metrics=dict(
        attempts=2,parallel_success=1,other_success=1,switches=4,ready_failures=0),
        learning_rate_backoff=dict(after_rejections=2,factor=.5,minimum=3e-6),
        learning_rate_recovery=dict(after_acceptances=2,factor=1.5,maximum=3e-5))
    config=dict(training=dict(seed=1,learning_rate=3e-5,evaluation_workers=1,maneuver_retention=rule,
        controller_evaluation=dict(quick_every_rounds=1,full_every_rounds=1,legacy_every_rounds=100)),
        multimap_training=dict(start_stage=0))
    (project/'validation_manifests.json').write_text(json.dumps({'0':'stage'}))
    (root/'auto_status.json').write_text(json.dumps(dict(profile=0,resume=str(anchor),effective_learning_rate=1e-5)))
    monkeypatch.setattr(controller,'load_config',lambda path:config)
    monkeypatch.setattr(controller,'fixed_cases',lambda path:[dict(name=str(path))])
    monkeypatch.setattr(controller.signal,'signal',lambda *args:None)
    monkeypatch.setattr(controller,'TrainingSession',lambda:SimpleNamespace(
        evaluation_guard=lambda path:contextlib.nullcontext(),close=lambda:None))
    rates=[]
    def train(c,folder,steps,manifest,resume,**kwargs):
        rates.append(c['training']['learning_rate']);folder.mkdir();(folder/'final').mkdir()
        if len(rates)==3:(root/'STOP').touch()
        return dict(environment_steps=4096,stability_guard={})
    monkeypatch.setattr(controller,'train',train)
    def assess(bundle,c,cases,*args,**kwargs):
        episodes=[dict(parking_style=style,reason='success',line_crossings=0,
            gear_switches=2,parking_ready_failure=False)for style in ('parallel','ordinary')]
        return dict(aggregate=dict(clean_success_rate=.5),maps={'main':dict(clean_success_rate=.5)},
            task_groups={},episodes=episodes)
    monkeypatch.setattr(controller,'assessment',assess)
    controller.run(project,root)
    assert rates[0]==1e-5 and rates[1]==1e-5 and abs(rates[2]-1.5e-5)<1e-12
    status=json.loads((root/'auto_status.json').read_text())
    assert abs(status['effective_learning_rate']-1.5e-5)<1e-12
    assert status['history'][1]['learning_rate_adjustment']['reason']=='sustained_maneuver_retention'


def test_stage_score_improvement_can_promote_retained_anchor_when_opted_in(monkeypatch,tmp_path):
    project=tmp_path/'project';project.mkdir();root=project/'continuous';root.mkdir()
    anchor=project/'anchor';anchor.mkdir();(anchor/'metadata.json').write_text('{"timesteps":0}')
    rule=dict(manifest='maneuvers',reference_bundle=str(anchor),reference_metrics=dict(
        attempts=2,parallel_success=1,other_success=1,switches=4,ready_failures=0),
        promote_on_stage_score_gain=0.01)
    config=dict(training=dict(seed=1,learning_rate=1e-5,evaluation_workers=1,maneuver_retention=rule,
        controller_evaluation=dict(quick_every_rounds=1,full_every_rounds=1,legacy_every_rounds=100)),
        multimap_training=dict(start_stage=0))
    (project/'validation_manifests.json').write_text(json.dumps({'0':'stage'}))
    (root/'auto_status.json').write_text(json.dumps(dict(profile=0,resume=str(anchor),
        maneuver_anchor=dict(bundle=str(anchor),metrics=rule['reference_metrics'],stage_score=0.20))))
    monkeypatch.setattr(controller,'load_config',lambda path:config)
    monkeypatch.setattr(controller,'fixed_cases',lambda path:[dict(name=str(path))])
    monkeypatch.setattr(controller.signal,'signal',lambda *args:None)
    monkeypatch.setattr(controller,'TrainingSession',lambda:SimpleNamespace(
        evaluation_guard=lambda path:contextlib.nullcontext(),close=lambda:None))
    calls=[]
    def train(c,folder,steps,manifest,resume,**kwargs):
        calls.append(folder);folder.mkdir();(folder/'final').mkdir()
        if len(calls)==2:(root/'STOP').touch()
        return dict(environment_steps=4096,stability_guard={})
    monkeypatch.setattr(controller,'train',train)
    def assess(bundle,c,cases,*args,**kwargs):
        episodes=[dict(parking_style=style,reason='success',line_crossings=0,
            gear_switches=2,parking_ready_failure=False)for style in ('parallel','ordinary')]
        return dict(aggregate=dict(clean_success_rate=.25),maps={'main':dict(clean_success_rate=.25)},
            task_groups={},episodes=episodes)
    monkeypatch.setattr(controller,'assessment',assess)
    controller.run(project,root)
    status=json.loads((root/'auto_status.json').read_text())
    assert status['maneuver_anchor']['bundle']==str(root/'round_001/final')
    assert status['maneuver_anchor']['stage_score']==0.25
    assert status['history'][0]['maneuver_retention']['promote'] is True


def test_minimum_anchor_upgrades_legacy_anchor_and_compacts_history_when_opted_in(monkeypatch,tmp_path):
    project=tmp_path/'project';project.mkdir();root=project/'continuous';root.mkdir()
    old_anchor=project/'old_anchor';old_anchor.mkdir();(old_anchor/'metadata.json').write_text('{"timesteps":1000}')
    new_anchor=project/'new_anchor';new_anchor.mkdir();(new_anchor/'metadata.json').write_text('{"timesteps":50000}')
    rule=dict(manifest='maneuvers',reference_bundle=str(old_anchor),
        reference_metrics=dict(attempts=2,parallel_success=1,other_success=1,switches=4,ready_failures=0),
        minimum_anchor=dict(bundle=str(new_anchor),
            metrics=dict(attempts=2,parallel_success=1,other_success=1,switches=4,ready_failures=0),
            stage_score=0.24,initial_learning_rate=3.4e-6))
    config=dict(training=dict(seed=1,learning_rate=2e-6,compact_status_history=True,evaluation_workers=1,
        maneuver_retention=rule,
        controller_evaluation=dict(quick_every_rounds=1,full_every_rounds=1,legacy_every_rounds=100)),
        multimap_training=dict(start_stage=0))
    (project/'validation_manifests.json').write_text(json.dumps({'0':'stage'}))
    (root/'auto_status.json').write_text(json.dumps(dict(profile=0,phase='stopped',resume=str(old_anchor),
        effective_learning_rate=2e-6,
        maneuver_anchor=dict(bundle=str(old_anchor),metrics=rule['reference_metrics'],stage_score=0.20),
        history=[dict(round=1,curriculum_validation=dict(aggregate=dict(clean_success_rate=.2),episodes=[dict(x=1)]))])))
    monkeypatch.setattr(controller,'load_config',lambda path:config)
    monkeypatch.setattr(controller,'fixed_cases',lambda path:[dict(name=str(path))])
    monkeypatch.setattr(controller.signal,'signal',lambda *args:None)
    monkeypatch.setattr(controller,'TrainingSession',lambda:SimpleNamespace(
        evaluation_guard=lambda path:contextlib.nullcontext(),close=lambda:None))
    resumes=[];rates=[]
    def train(c,folder,steps,manifest,resume,**kwargs):
        resumes.append(Path(resume));rates.append(c['training']['learning_rate'])
        folder.mkdir();(folder/'final').mkdir();(folder/'final/metadata.json').write_text('{"timesteps":54096}')
        (root/'STOP').touch()
        return dict(environment_steps=4096,stability_guard={})
    monkeypatch.setattr(controller,'train',train)
    controller.run(project,root)
    assert resumes==[new_anchor]
    assert abs(rates[0]-3.4e-6)<1e-12
    status=json.loads((root/'auto_status.json').read_text())
    assert status['maneuver_anchor']['bundle']==str(new_anchor)
    assert 'episodes' not in status['history'][0]['curriculum_validation']


def test_exclude_parallel_targets_and_occupy_parallel_bays():
    import yaml
    from parking_rl.multimap_env import MultiMapParkingEnv

    cfg_path = Path('/home/a/morai_ws/rear_parking/runs/unfreeze_entry_20261128/continuous_project/config.yaml')
    if not cfg_path.exists():
        return
    c = yaml.safe_load(cfg_path.read_text())
    c['multimap_training']['exclude_parallel_targets'] = True
    c['multimap_training']['occupy_parallel_bays_probability'] = 1.0
    env = MultiMapParkingEnv(c)
    styles = []
    obs_counts = []
    for s in range(12):
        env.set_worker_index(s % 3, 3)
        env.reset(seed=5000 + s)
        styles.append(env.bay.get('parking_style'))
        if env.current_map == 'main':
            obs_counts.append(len(env.obstacles))
    assert 'parallel' not in styles
    assert obs_counts and min(obs_counts) >= 4
