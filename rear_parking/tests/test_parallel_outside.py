import copy
import json
from pathlib import Path
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.aisle_starts import valid_aisle_start,start_distances
from parking_rl.geometry import box,intersects
from parking_rl.model import footprint

ROOT=Path(__file__).resolve().parents[1]


def config():return load_config(ROOT/'configs/parallel_compact_outside.yaml')


def test_outside_config_cannot_promote_back_to_inside_starts():
    c=config();old=load_config(ROOT/'configs/parallel_compact_v1/config.yaml')
    assert c['vehicle']==old['vehicle'] and c['reward']==old['reward'] and c['training']==old['training']
    assert c['simulation']['parallel_start_outside'] and c['simulation']['parallel_curriculum_band'] is None
    assert len(c['auto_training']['profiles'])==1
    for profile in c['auto_training']['profiles']:
        assert profile['simulation']['parallel_start_outside'] and profile['simulation']['parallel_curriculum_band'] is None
    assert all('curriculum_starts' not in b for b in c['layout']['bays'])


def test_whole_body_outside_all_bays_on_both_sides_and_rotated_place():
    c=config();e=ParkingEnv(c)
    try:
        for index in (11,12,13):
            for seed in range(30):
                _,info=e.reset(seed=seed,options=dict(stage=3,bay_index=index))
                assert info['start_kind']=='aisle' and valid_aisle_start(e.state,c)
                body=footprint(e.state,e.c)
                assert not any(intersects(body,box(b)) for b in c['layout']['reference_bays'])
                distance,gap=start_distances(e.state,e.bay,e.c)
                assert 9.5<=distance<=11.5 and gap>=.15
                assert not e._collision() and not e._outside() and not e.success_geometry()
        e.reset(seed=0,options=dict(stage=3,bay_index=5))
        assert e.errors()[0]>=9.5
    finally:e.close()


def test_explicit_inside_state_and_conflicting_curriculum_rejected():
    c=config();e=ParkingEnv(c)
    try:
        e.reset(seed=0,options=dict(bay_index=11))
        state=dict(x=float(e.goal[0]),y=float(e.goal[1]),yaw=float(e.goal[2]),gear=-1)
        with pytest.raises(ValueError,match='Requested start'):e.reset(options=dict(bay_index=11,state=state))
        e.sim['parallel_curriculum_band']='finish'
        with pytest.raises(ValueError,match='Outside-only'):e.reset(options=dict(bay_index=11))
    finally:e.close()


def test_fixed_validation_also_uses_outside_parallel_starts():
    c=config();e=ParkingEnv(c)
    try:
        cases=json.loads(Path(c['auto_training']['profiles'][0]['validation']).read_text())['cases']
        assert len(cases)==24
        for case in cases:
            _,info=e.reset(seed=case['seed'],options=case['options']|dict(stage=3))
            assert valid_aisle_start(e.state,c)
            if info['parking_style']=='parallel':assert e.errors()[0]>=9.5
    finally:e.close()
