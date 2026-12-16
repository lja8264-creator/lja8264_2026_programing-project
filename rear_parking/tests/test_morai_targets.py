import copy
import json
from pathlib import Path
import numpy as np
import pytest
import yaml
from parking_rl.morai_targets import DEFAULT_SPEC,entry,read_catalog,checked_spec
from parking_rl.morai_target_select import select,snapshot_objects,ranked_targets
from parking_rl.env import load_config
from parking_rl.geometry import rotation

BASE=Path('rear_parking/reports/morai_commissioning_v2')


def snapshot():
    s=json.loads((BASE/'current_snapshot_002.json').read_text())
    stamp=s['topics']['/vehicle/state']['stamp']
    s['topics']['/safety/current_obstacles']=dict(valid=True,stamp=stamp,age_s=.02,frame='mgeo_local',map_id=1,objects=[])
    return s


def spec():return yaml.safe_load(Path(DEFAULT_SPEC).read_text())


def test_ranking_and_explicit_target_do_not_enable_unknown_bays():
    specs={'angled_01':spec(),'angled_02':spec()}
    assert ranked_targets(specs,dict(x=-5.,y=0.),'auto')[0]=='angled_02'
    assert ranked_targets(specs,dict(x=-5.,y=0.),'angled_01')==['angled_01']
    with pytest.raises(ValueError,match='unknown'):ranked_targets(specs,dict(x=0.,y=0.),'angled_99')


@pytest.mark.parametrize('change',['missing','stale','invalid','wrong_frame','skew'])
def test_occupancy_failure_is_not_a_free_space_observation(change):
    s=snapshot();o=s['topics']['/safety/current_obstacles']
    if change=='missing':del s['topics']['/safety/current_obstacles']
    elif change=='stale':o['age_s']=.5
    elif change=='invalid':o['valid']=False
    elif change=='wrong_frame':o['frame']='base_link'
    elif change=='skew':o['stamp']-=1.
    with pytest.raises(ValueError):snapshot_objects(s)


def test_catalog_integrity_rejects_changed_files_and_unapproved_targets(tmp_path):
    e=entry(DEFAULT_SPEC);p=tmp_path/'catalog.json';p.write_text(json.dumps(dict(targets=[e,dict(target_id='angled_99',accepted=False)])))
    assert list(read_catalog(p))==['angled_01']
    e['sha256'][DEFAULT_SPEC]='0'*64;p.write_text(json.dumps(dict(targets=[e])))
    with pytest.raises(ValueError,match='Changed'):read_catalog(p)


def test_unaccepted_bank_never_uses_an_existing_grid(tmp_path):
    s=spec();bank=json.loads(Path(s['bank']).read_text());bank['certificate']['accepted']=False
    p=tmp_path/'bank.json';p.write_text(json.dumps(bank));s['bank']=str(p)
    p=tmp_path/'spec.yaml';p.write_text(yaml.safe_dump(s))
    with pytest.raises(ValueError,match='evidence'):checked_spec(p)


def test_occupied_target_is_rejected_before_path_generation(tmp_path,monkeypatch):
    import parking_rl.morai_target_select as selector
    s=snapshot();c=load_config(spec()['scene_config']);b=c['layout']['bays'][0]
    center=np.array([b['x'],b['y']])@rotation(c['layout']['world_yaw']).T+c['layout']['world_origin']
    poly=np.array([[-5,-5],[5,-5],[5,5],[-5,5]])+center
    s['topics']['/safety/current_obstacles']['objects']=[dict(id=1,center=[*center,0.],size=[10.,10.,2.],yaw=0.,polygon=poly.tolist(),velocity=[0.,0.])]
    p=tmp_path/'snapshot.json';p.write_text(json.dumps(s))
    monkeypatch.setattr(selector,'read_catalog',lambda _: {'angled_01':spec()})
    def forbidden(*a,**k):raise AssertionError('Occupied bay must not be planned')
    monkeypatch.setattr(selector,'connect',forbidden)
    result=select('unused',p,tmp_path/'selection')
    assert result['status']=='blocked' and 'Observed obstacle' in result['attempts'][0]['reason']
    assert result['command_transmission'] is False


def test_already_parked_auto_does_not_plan_an_unnecessary_departure(tmp_path,monkeypatch):
    import parking_rl.morai_target_select as selector
    s=json.loads((BASE/'parked_snapshot.json').read_text());stamp=s['topics']['/vehicle/state']['stamp']
    s['topics']['/safety/current_obstacles']=dict(valid=True,stamp=stamp,age_s=.02,frame='mgeo_local',map_id=1,objects=[])
    p=tmp_path/'snapshot.json';p.write_text(json.dumps(s));monkeypatch.setattr(selector,'read_catalog',lambda _: {'angled_01':spec()})
    def forbidden(*a,**k):raise AssertionError('Already parked must not drive out')
    monkeypatch.setattr(selector,'connect',forbidden)
    result=select('unused',p,tmp_path/'selection');assert result['status']=='already_parked' and result['command_transmission'] is False


def test_auto_continues_to_next_validated_bay_after_occupied_nearest(tmp_path,monkeypatch):
    import parking_rl.morai_target_select as selector
    s=snapshot();p=tmp_path/'snapshot.json';p.write_text(json.dumps(s))
    other=yaml.safe_load(Path('rear_parking/reports/morai_multibay_v1/catalog/angled_02/grid/connection_spec.yaml').read_text())
    monkeypatch.setattr(selector,'read_catalog',lambda _: {'angled_01':spec(),'angled_02':other})
    monkeypatch.setattr(selector,'occupied',lambda env,*_:env.bay['id']=='angled_01')
    def no_route(*a,**k):raise RuntimeError('Second bay route unavailable')
    monkeypatch.setattr(selector,'connect',no_route)
    result=select('unused',p,tmp_path/'selection')
    assert [a['target_id'] for a in result['attempts']]==['angled_01','angled_02']
    assert 'Observed obstacle' in result['attempts'][0]['reason']
    assert result['attempts'][1]['routes'][0]['reason']=='Second bay route unavailable'
    assert 'NO_CLEAN_ROUTE' in result['attempts'][1]['reason']
    assert result['command_transmission'] is False


def test_invalid_saved_geometry_is_not_treated_as_empty():
    s=snapshot();s['topics']['/safety/current_obstacles']['objects']=[dict(center=[float('nan'),0.,0.],size=[1.,1.,1.],velocity=[0.,0.],polygon=[[0.,0.],[1.,0.],[0.,1.]],yaw=0.)]
    with pytest.raises(ValueError,match='Invalid occupancy'):snapshot_objects(s)


def test_real_failed_departure_reports_initial_paint_without_calling_planner(tmp_path,monkeypatch):
    import parking_rl.morai_target_select as selector
    source=Path('rear_parking/reports/morai_run_xgngXJ/snapshot.json')
    s=json.loads(source.read_text());p=tmp_path/'snapshot.json';p.write_text(json.dumps(s))
    other=yaml.safe_load(Path('rear_parking/reports/morai_multibay_v1/catalog/angled_03/grid/connection_spec.yaml').read_text())
    monkeypatch.setattr(selector,'read_catalog',lambda _: {'angled_03':other})
    def forbidden(*a,**k):raise AssertionError('Paint-overlapping departure must be diagnosed before planning')
    monkeypatch.setattr(selector,'connect',forbidden)
    result=select('unused',p,tmp_path/'selection',target='angled_03',strict_paint=True)
    assert result['status']=='blocked' and result['target_requested']=='angled_03'
    assert 'START_ON_PAINT' in result['attempts'][0]['reason'] and '37,40' in result['attempts'][0]['reason']
    assert result['command_transmission'] is False


def test_failed_route_replay_tries_next_route_without_changing_selected_bay(tmp_path,monkeypatch):
    import parking_rl.morai_target_select as selector
    import shutil
    s=snapshot();p=tmp_path/'snapshot.json';p.write_text(json.dumps(s))
    monkeypatch.setattr(selector,'read_catalog',lambda _: {'angled_01':spec()})
    monkeypatch.setattr(selector,'occupied',lambda *a:False)
    template=json.loads((BASE/'target_01_connector_003.json').read_text());template['alternatives']=[copy.deepcopy(template)]
    monkeypatch.setattr(selector,'connect',lambda *a,**k:copy.deepcopy(template))
    calls=[]
    def simulated_replay(spec_path,snapshot_path,output,**kwargs):
        root=Path(output);root.mkdir();calls.append(str(spec_path))
        report=json.loads((BASE/'target_01_replay_001/report.json').read_text())
        if len(calls)==1:
            report['clean_connected_success']=False;report['result']['line_crossings']=2
        (root/'report.json').write_text(json.dumps(report))
        shutil.copyfile(BASE/'target_01_replay_001/trajectory.json',root/'trajectory.json')
        return report
    monkeypatch.setattr(selector,'replay',simulated_replay)
    result=select('unused',p,tmp_path/'selection',target='angled_01')
    assert len(calls)==2 and result['status']=='ready' and result['target_id']=='angled_01'
    assert [r['status'] for r in result['attempts'][0]['routes']]==['rejected','ready']
    assert result['command_transmission'] is False


def test_default_keeps_initial_paint_penalty_without_hiding_contacts(tmp_path,monkeypatch):
    import parking_rl.morai_target_select as selector
    p=Path('rear_parking/reports/morai_run_xgngXJ/snapshot.json')
    other=yaml.safe_load(Path('rear_parking/reports/morai_multibay_v1/catalog/angled_03/grid/connection_spec.yaml').read_text())
    monkeypatch.setattr(selector,'read_catalog',lambda _: {'angled_03':other})
    monkeypatch.setattr(selector,'occupied',lambda *a:False)
    attempted=[]
    def unavailable(*a,**k):attempted.append(k['random_seed']);raise RuntimeError('No geometric route')
    monkeypatch.setattr(selector,'connect',unavailable)
    result=select('unused',p,tmp_path/'selection',target='angled_03')
    assert result['attempts'][0]['initial_paint_ids']==[37,40]
    assert attempted==[8172,2026]
    assert result['command_transmission'] is False


def test_setup_connector_failure_is_not_reported_as_ppo_failure(tmp_path,monkeypatch):
    import parking_rl.morai_target_select as selector
    s=snapshot();p=tmp_path/'snapshot.json';p.write_text(json.dumps(s))
    profile=dict(spec(),control_strategy='positioning_then_ppo')
    monkeypatch.setattr(selector,'read_catalog',lambda _: {'angled_01':profile})
    monkeypatch.setattr(selector,'occupied',lambda *a:False)
    def unavailable(*a,**k):raise RuntimeError('No collision-free exact connector')
    monkeypatch.setattr(selector,'connect',unavailable)
    monkeypatch.setattr(selector,'replay',lambda *a,**k:pytest.fail('PPO replay must not run without a setup route'))
    result=select('unused',p,tmp_path/'selection',target='angled_01')
    assert result['status']=='blocked' and result['command_transmission'] is False
    assert 'NO_SETUP_ROUTE' in result['attempts'][0]['reason']
    assert len(result['attempts'][0]['routes'])==2
