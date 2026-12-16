import copy
import json
from pathlib import Path
import pytest
import yaml
from parking_rl.learning import fingerprint,evaluation_result
from parking_rl.policy_deployment import digest,resolve_deployment
from parking_rl.trained_release import runtime_config,retained,rank,snapshot,build


def metrics(success=.5,line=0.):
    return dict(attempts=10,clean_success_rate=success,success_rate=success,collision_rate=0.,
        line_violation_rate=line,out_of_bounds_rate=1-success,timeout_rate=0.,
        mean_center_error_m=1-success,mean_success_parking_time_s=30. if success else None)


def configuration(config):
    c=copy.deepcopy(config);bay=copy.deepcopy(c['layout']['bays'][0])
    c['layout']['bays']=[dict(bay,id='ordinary'),dict(bay,id='parallel',parking_style='parallel')]
    c['vehicle']['speed_deadband_mps']=.05
    c['direct_ppo']=dict(target_ids=['ordinary','parallel'],live_map_region_veto=False,
                         live_speed_deadband_mps=.01,required_observation_inputs=999)
    return c


def bundle(path,c,content=b'policy'):
    path.mkdir(parents=True)
    (path/'model.zip').write_bytes(content);(path/'vecnormalize.pkl').write_bytes(b'normalization')
    (path/'config.yaml').write_text(yaml.safe_dump(c))
    (path/'metadata.json').write_text(json.dumps(dict(timesteps=100,model_sha256=digest(path/'model.zip'),
                                                    preprocessing=fingerprint(c))))


def parent(root,c):
    root.mkdir();bundle(root/'policy',c)
    (root/'runtime.yaml').write_text(yaml.safe_dump(c));(root/'catalog.yaml').write_text(yaml.safe_dump(c))
    policy=dict(bundle='policy',config='runtime.yaml',config_sha256=digest(root/'runtime.yaml'),
                sha256={name:digest(root/'policy'/name)for name in ['model.zip','config.yaml','metadata.json','vecnormalize.pkl']})
    record=dict(format=1,catalog_sha256=digest(root/'catalog.yaml'),policies={'old':policy},
                targets={k:{'policy':'old'}for k in ['ordinary','parallel']})
    (root/'deployment.json').write_text(json.dumps(record))


def episode(target,index,success):
    return dict(case=target+'_'+str(index),seed=index,stage=3,target_id=target,
        parking_style='parallel'if target=='parallel'else'rviz_rear',region_id='test',
        reason='success'if success else'out_of_bounds',position_error=.1 if success else 3.,
        angle_error=.01,elapsed=30.,gear_switches=1,line_crossings=0,line_contact_seconds=0.,
        center_error_m=.1 if success else 3.)


def test_runtime_preserves_control_profile_and_contract_but_removes_training_termination(config):
    c=configuration(config);c['training_maneuver_limits']={'only_training':True}
    c['auto_training']={'profiles':[]};c['training']['demonstration_anchor']={'dataset':'volatile'}
    original=copy.deepcopy(c);runtime=runtime_config(c,c,'ordinary','trained')
    assert 'training_maneuver_limits'not in runtime and 'auto_training'not in runtime
    assert 'demonstration_anchor'not in runtime['training']
    assert runtime['direct_ppo']['live_map_region_veto']is False
    assert runtime['direct_ppo']['live_speed_deadband_mps']==.01
    assert runtime['direct_ppo']['required_observation_inputs']==len(fingerprint(c)['names'])
    assert fingerprint(runtime)==fingerprint(c)and runtime['simulation']==c['simulation']
    assert c==original
    wrong=copy.deepcopy(c);wrong['layout']['world_origin']=[1.,2.]
    with pytest.raises(ValueError,match='map/frame'):runtime_config(wrong,c,'ordinary','wrong')
    wrong=copy.deepcopy(c);wrong['layout']['bays'][0]['yaw']+=.1
    with pytest.raises(ValueError,match='target geometry'):runtime_config(wrong,c,'ordinary','wrong')


def test_selection_rejects_target_regression_even_with_faster_time():
    old=metrics(.8)
    fast=dict(metrics(.7),mean_success_parking_time_s=5.)
    assert not retained(fast,old)
    assert not retained(metrics(.9,.1),old)
    assert retained(metrics(.9),old)and rank(metrics(.9))>rank(old)


def test_snapshot_does_not_mislabel_parallel_alignment_as_complete_parking(config,tmp_path):
    c=configuration(config);installed=tmp_path/'parent';parent(installed,c)
    controller=tmp_path/'controller';run=controller/'round_001';run.mkdir(parents=True)
    bundle(run/'final',c)
    (run/'prior_profiles_validation.json').write_text(json.dumps({'targets':{
        'ordinary':metrics(.8),'parallel':metrics(1.)}}))
    result=snapshot(controller,installed,tmp_path/'reports')
    assert list(result)==['trained_ordinary']


def test_frozen_update_routes_new_policy_without_following_mutable_training_files(config,tmp_path):
    c=configuration(config);installed=tmp_path/'parent';parent(installed,c)
    reports=tmp_path/'reports';reports.mkdir();(reports/'baseline').mkdir()
    baseline=[episode(target,i,target=='ordinary'and i<5)for target in ['ordinary','parallel']for i in range(10)]
    (reports/'baseline/evaluation.json').write_text(json.dumps(evaluation_result(baseline,c)))
    source=tmp_path/'source';bundle(source,c,b'new trained policy')
    runtime=tmp_path/'runtime.yaml';runtime.write_text(yaml.safe_dump(runtime_config(c,c,'ordinary','new')))
    (reports/'candidates.json').write_text(json.dumps({'new':dict(target='ordinary',bundle=str(source),
        config=str(runtime),source=str(source))}))
    result=reports/'validation/new';result.mkdir(parents=True)
    (result/'evaluation.json').write_text(json.dumps(evaluation_result([episode('ordinary',i,i<9)for i in range(10)],c)))
    release=tmp_path/'release';summary=build(installed,reports,release)
    assert summary['updated_targets']==['ordinary']and summary['retained_targets']==['parallel']
    path,policy=resolve_deployment(release/'catalog.yaml',release,'ordinary')
    assert (policy/'model.zip').read_bytes()==b'new trained policy'
    (source/'model.zip').write_bytes(b'future training model')
    assert resolve_deployment(release/'catalog.yaml',release,'ordinary')==(path,policy)
    (policy/'model.zip').write_bytes(b'changed deployed model')
    with pytest.raises(ValueError,match='file changed'):
        resolve_deployment(release/'catalog.yaml',release,'ordinary')


def test_public_entrypoints_share_the_same_frozen_default_and_keep_preview_default():
    import inspect
    from parking_rl.policy_deployment import DEFAULT_PPO_BUNDLE,DEFAULT_PPO_CONFIG
    from parking_rl.morai_rviz import make_node,cli_mode
    signature=inspect.signature(make_node)
    assert signature.parameters['ppo_bundle'].default==DEFAULT_PPO_BUNDLE
    assert signature.parameters['ppo_config'].default==DEFAULT_PPO_CONFIG
    assert cli_mode(False,False,False,False,False)=='ppo_only_preview'
    script=Path('rear_parking/scripts/run_morai_ppo.sh').read_text()
    assert 'import DEFAULT_PPO_BUNDLE,DEFAULT_PPO_CONFIG'in script
    assert 'PARKING_PPO_ACTIVE=()'in script
