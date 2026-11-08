import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.adapt_dynamics import build
from parking_rl.env import load_config,ParkingEnv
from parking_rl.aisle_starts import valid_aisle_start,valid_start_distance
from parking_rl.learning import fingerprint

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'runs/parking_far_curriculum_ongoing/round_003/final'
CANDIDATE=ROOT/'reports/morai_calibration_v2/second_order_002/report.json'


def test_adaptation_preserves_contract_and_keeps_full_episode_splits_separate(tmp_path):
    if not SOURCE.exists() or not CANDIDATE.exists():pytest.skip('Local experimental source not present')
    cfg=build(SOURCE,CANDIDATE,tmp_path/'config');old=load_config(SOURCE/'config.yaml')
    assert fingerprint(old)==fingerprint(cfg) and cfg['reward']==old['reward']
    assert cfg['training']['freeze_obs_normalization'] and cfg['simulation']['horizon']==old['simulation']['horizon']
    assert cfg['vehicle']['longitudinal_model']=='second_order_v1'
    dev=json.loads((tmp_path/'config/validation.json').read_text());held=json.loads((tmp_path/'config/held_out.json').read_text())
    assert dev['split']=='validation' and held['split']=='held_out'
    assert len(dev['cases'])==len(held['cases'])==24
    assert not set(x['seed'] for x in dev['cases'])&set(x['seed'] for x in held['cases'])
    assert not cfg['auto_training']['held_out']
    e=ParkingEnv(cfg)
    try:
        for case in dev['cases']+held['cases']:
            obs,_=e.reset(seed=case['seed'],options=case['options'])
            assert obs.shape==(45,) and np.isfinite(obs).all()
            assert valid_aisle_start(e.state,cfg) and valid_start_distance(e.state,e.bay,cfg)
        for seed in range(20):
            e.reset(seed=65000000+seed)
            assert valid_aisle_start(e.state,cfg) and valid_start_distance(e.state,e.bay,cfg)
    finally:e.close()


def test_adaptation_rejects_geometry_change_before_creating_experiment(tmp_path):
    if not SOURCE.exists() or not CANDIDATE.exists():pytest.skip('Local experimental source not present')
    report=json.loads(CANDIDATE.read_text());report['candidate_vehicle']['wheelbase']+=.1
    path=tmp_path/'bad.json';path.write_text(json.dumps(report))
    with pytest.raises(ValueError,match='Geometry'):build(SOURCE,path,tmp_path/'bad_config')
    assert not (tmp_path/'bad_config').exists()
