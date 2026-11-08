import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.aisle_starts import start_distances,valid_aisle_start,valid_start_distance

ROOT=Path(__file__).resolve().parents[1]


def far_config():
    c=load_config(ROOT/'configs/auto_parking_far.yaml');p=c['auto_training']['profiles'][0]
    c['simulation']['aisle_start'].update(p['aisle_start']);c['simulation'].update(p['simulation'])
    return c


def test_random_starts_are_all_far_with_whole_body_gap():
    c=far_config();e=ParkingEnv(c)
    try:
        for seed in range(40):
            _,info=e.reset(seed=seed)
            distance,gap=start_distances(e.state,e.bay,e.c)
            assert info['start_kind']=='aisle' and 7.5<=distance<=11.5 and gap>=2.5
            assert valid_aisle_start(e.state,c) and not e._collision() and not e._outside()
        a=e.reset(seed=101);b=e.reset(seed=101)
        assert np.array_equal(a[0],b[0]) and a[1]==b[1]
    finally:e.close()


def test_impossible_distance_does_not_fall_back_to_near_start():
    c=far_config();c['simulation']['aisle_start']['goal_distance_m']=[1000.,2000.]
    e=ParkingEnv(c)
    try:
        with pytest.raises(RuntimeError,match='No valid start'):e.reset(seed=11)
    finally:e.close()


def test_explicit_near_retention_stays_replayable():
    c=far_config();e=ParkingEnv(c)
    old=json.loads((ROOT/'configs/validation_paint_v2_profile_0.json').read_text())
    case=next(r for r in old['cases'] if r['stage']==3)
    try:
        e.reset(seed=case['seed'],options=case['options']|dict(stage=3))
        assert valid_aisle_start(e.state,c) and not valid_start_distance(e.state,e.bay,c)
    finally:e.close()


def test_all_far_validation_profiles_are_valid_separate_and_cover_bays_gears():
    base=far_config();seen=set();old=json.loads((ROOT/'configs/validation_paint_v2_profile_0.json').read_text())
    old_seeds={r['seed'] for r in old['cases']}
    for p in base['auto_training']['profiles']:
        c=copy.deepcopy(base);c['simulation']['aisle_start'].update(p['aisle_start']);e=ParkingEnv(c)
        manifest=json.loads(Path(p['validation']).read_text());cases=manifest['cases']
        assert manifest['split']=='validation' and len(cases)==22
        assert {(r['options']['bay_index'],r['options']['state']['gear']) for r in cases}=={(i,g) for i in range(11) for g in (-1,1)}
        try:
            for r in cases:
                assert r['seed'] not in seen|old_seeds;seen.add(r['seed'])
                e.reset(seed=r['seed'],options=r['options']|dict(stage=3))
                assert valid_start_distance(e.state,e.bay,c) and valid_aisle_start(e.state,c)
        finally:e.close()


def test_viewer_waits_when_launcher_job_precedes_first_controller_status(tmp_path):
    import threading
    from parking_rl.live_view import wait_for_run
    (tmp_path/'controller_job.json').write_text('{}')
    run=tmp_path/'round_001'
    def initialize():
        (run/'initial').mkdir(parents=True)
        (run/'initial/metadata.json').write_text('{}')
        (tmp_path/'latest_run.json').write_text(json.dumps(dict(run=str(run))))
    timer=threading.Timer(.05,initialize);timer.start()
    try:assert wait_for_run(tmp_path,timeout=2)==run
    finally:timer.join()
