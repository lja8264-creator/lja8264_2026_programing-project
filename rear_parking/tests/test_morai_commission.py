import copy
import hashlib
import json
from pathlib import Path
import pytest
from parking_rl.morai_commission import compare_paint,verify_snapshot
from parking_rl.env import load_config

ROOT=Path(__file__).resolve().parents[1]


def test_deployment_hashes_detect_normalization_swap(tmp_path):
    (tmp_path/'policy').mkdir();files={}
    for name in ('model.zip','vecnormalize.pkl','config.yaml','metadata.json'):
        (tmp_path/'policy'/name).write_bytes(name.encode());files[name]=hashlib.sha256(name.encode()).hexdigest()
    (tmp_path/'manifest.json').write_text(json.dumps(dict(files=files)))
    verify_snapshot(tmp_path)
    (tmp_path/'policy/vecnormalize.pkl').write_bytes(b'different statistics')
    with pytest.raises(ValueError,match='vecnormalize'):verify_snapshot(tmp_path)


def test_live_rviz_paint_compares_in_world_frame_and_checks_width():
    c=load_config(ROOT/'deployments/morai_rear_candidate_v1/policy/config.yaml')
    snapshot=json.loads((ROOT/'reports/rviz_parking_snapshot.json').read_text())
    r=compare_paint(c,snapshot)
    assert r['geometry_matches'] and r['maximum_endpoint_error_m']<1e-8
    changed=copy.deepcopy(snapshot)
    marker=next(m for m in changed['topics']['/parking/paint_map'] if m['ns']=='static_parking_layout_parking_paint')
    marker['scale'][0]+=.01
    assert not compare_paint(c,changed)['geometry_matches']
