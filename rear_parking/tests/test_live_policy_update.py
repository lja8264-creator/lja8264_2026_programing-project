import copy,json
from pathlib import Path
import numpy as np
import pytest
import yaml
from parking_rl.direct_live import prepare,DirectTrialController
from parking_rl.action_codec import encode
from parking_rl.providers import observation_contract

ROOT=Path('rear_parking/reports/morai_policy_update_v8/retained_68')
SNAPSHOT=Path('rear_parking/reports/rviz_parking_Hn4dD3/selector/click_42152606084098/snapshot.json')

@pytest.fixture
def new_controller(tmp_path):
    if not (ROOT/'policy/metadata.json').exists() or not SNAPSHOT.exists():pytest.skip('Frozen model comparison artifacts unavailable')
    out=tmp_path/'prepared'
    report,actor=prepare(ROOT/'runtime.yaml',ROOT/'policy',SNAPSHOT,'bay_29',out,online=True,keep_actor=True)
    control=DirectTrialController(out/'report.json',out/'trajectory.json',actor=actor)
    try:yield control
    finally:control.close()


def test_real_latest_schema_and_categorical_action_conversion(new_controller):
    c=new_controller;assert c.rear.size==68
    obs=c.env.observation();assert obs.shape==(68,)
    raw=c.rear.predict(obs);assert raw.shape==(2,) and np.all(raw==np.round(raw))
    c.action=encode(c.env.config,[.3,-.8]);_,steer,speed=c.env.command_targets(c.action)
    command=c.command()
    assert command['steer']==pytest.approx(steer) and command['speed']==pytest.approx(speed)
    assert command['speed']<-.05 and command['policy_speed_cap_mps']<=.5
    assert command['raw_policy_action']==c.action.tolist()


def test_control_history_and_stopped_time_use_measured_state(new_controller,monkeypatch):
    c=new_controller
    from test_direct_live import observed
    state,tel=observed(c);c.observe(state,tel,[],100.02,[.02,.02])
    seen=[]
    def predict(obs):seen.append(obs.copy());return encode(c.env.config,[.3,-.8])
    monkeypatch.setattr(c.rear,'predict',predict)
    command=c.decision(1.)
    names=observation_contract(c.env.config)[1]
    assert np.allclose(c.env.last_action,[command['steer']/c.c['max_steer'],command['policy_target_speed_mps']/c.c['max_speed']])
    state['header']['stamp']['nanosec']=100_000_000;tel['stamp_sec']=100.1
    c.observe(state,tel,[],100.12,[.02,.02]);c.decision(1.5)
    assert seen[1][names.index('last_target_speed/max')]==pytest.approx(command['policy_target_speed_mps']/c.c['max_speed'])
    assert seen[1][names.index('stopped_time/5')]==pytest.approx(.1/5)


def test_categorical_success_requests_zero_speed_not_first_bin(new_controller,monkeypatch):
    c=new_controller;c.hold=c.env.sim['success_hold'];monkeypatch.setattr(c.env,'success_geometry',lambda:True)
    result=c.decision(1.)
    assert c.phase=='success' and result['speed']==0.
    assert result['normalized_action'][1]==0.


def test_policy_action_contract_mismatch_is_rejected_before_loading(tmp_path):
    if not (ROOT/'runtime.yaml').exists():pytest.skip('Frozen model unavailable')
    c=yaml.safe_load((ROOT/'runtime.yaml').read_text());c['simulation']['action_speed_scale']='vehicle_max'
    path=tmp_path/'bad.yaml';path.write_text(yaml.safe_dump(c))
    with pytest.raises(ValueError,match='contract differs'):
        prepare(path,ROOT/'policy',SNAPSHOT,'bay_29',tmp_path/'prepared',online=True)


def test_deployment_resolver_verifies_selected_files(tmp_path):
    from parking_rl.policy_deployment import digest,resolve_deployment
    root=tmp_path;catalog=root/'catalog.yaml';catalog.write_text('catalog')
    runtime=root/'runtime.yaml';runtime.write_text('runtime')
    bundle=root/'policy';bundle.mkdir();(bundle/'model.zip').write_bytes(b'preserved model')
    manifest=dict(format=1,catalog_sha256=digest(catalog),targets={'bay':dict(policy='new')},policies={'new':dict(bundle='policy',config='runtime.yaml',config_sha256=digest(runtime),sha256={'model.zip':digest(bundle/'model.zip')})})
    (root/'deployment.json').write_text(json.dumps(manifest))
    assert resolve_deployment(catalog,root,'bay')==(runtime,bundle)
    (bundle/'model.zip').write_bytes(b'changed')
    with pytest.raises(ValueError,match='file changed'):resolve_deployment(catalog,root,'bay')
