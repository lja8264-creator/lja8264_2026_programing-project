import copy
import json
from pathlib import Path
import pytest
import yaml
from parking_rl.env import load_config
from parking_rl.morai_approach_probe import validate_start,run
from parking_rl.cli import replay

ROOT=Path(__file__).resolve().parents[1]


def test_probe_rejects_current_side_facing_pose_instead_of_reusing_known_path():
    c=load_config(ROOT/'configs/front_tracking_v3/config.yaml')
    state=dict(c['front_handoff']['start_reference']);state['yaw']+=1.
    bay=next(b for b in c['layout']['bays'] if b['id']=='angled_10')
    with pytest.raises(ValueError,match='coverage'):validate_start(state,c,bay['yaw'],'angled_10')


def test_measured_response_connection_uses_continuous_physics_and_exact_replay(tmp_path):
    spec=yaml.safe_load((ROOT/'configs/morai_connection_v1.yaml').read_text())
    manifest=json.loads(Path(spec['cases']).read_text());manifest['cases']=manifest['cases'][:1]
    cases=tmp_path/'cases.json';cases.write_text(json.dumps(manifest));spec['cases']=str(cases)
    path=tmp_path/'spec.yaml';path.write_text(yaml.safe_dump(spec));out=run(path,tmp_path/'report.json',tmp_path/'replays')
    assert out['handoffs']==1 and out['aggregate']['clean_success_rate']==1
    assert not out['command_transmission'] and not out['active_ready']
    assert out['episodes'][0]['elapsed']>80
    trace=tmp_path/'replays'/f"{manifest['cases'][0]['name']}.json"
    result=replay(trace,headless=True)
    assert result['reason']=='success' and result['max_state_error']==0


def test_grid_cannot_certify_a_different_scene(tmp_path):
    spec=yaml.safe_load((ROOT/'configs/morai_connection_v1.yaml').read_text())
    grid=json.loads(Path(spec['handoff_grid']).read_text());grid['scene_sha256']='wrong'
    path=tmp_path/'grid.json';path.write_text(json.dumps(grid));spec['handoff_grid']=str(path)
    s=tmp_path/'spec.yaml';s.write_text(yaml.safe_dump(spec))
    with pytest.raises(ValueError,match='scene'):run(s,tmp_path/'report.json')
