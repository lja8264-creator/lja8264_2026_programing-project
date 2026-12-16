import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import load_config,ParkingEnv
from parking_rl.aisle_starts import valid_aisle_start,valid_start_distance,start_distances
from parking_rl.bootstrap import profile_config,demonstration_start
from parking_rl.learning import summarize
from parking_rl.auto_train import selection_better,retention_not_worse,meaningfully_worse

ROOT=Path(__file__).resolve().parents[1]


def config():return load_config(ROOT/'configs/auto_parking_far_curriculum.yaml')


def test_aligned_random_starts_keep_far_distance_and_small_lateral_heading():
    from parking_rl.geometry import rotation,wrap
    from parking_rl.aisle_starts import entrance
    c=profile_config(config());e=ParkingEnv(c);ids=set()
    try:
        for seed in range(60):
            _,info=e.reset(seed=seed);ids.add(info['target_id'])
            d,g=start_distances(e.state,e.bay,e.c)
            local=(e.state.pose()[:2]-entrance(e.bay))@rotation(e.bay['yaw'])
            assert 7.5<=d<=11.5 and g>=2.5 and abs(local[1])<=.5
            assert abs(wrap(e.state.yaw-e.bay['yaw']))<=np.deg2rad(3)+1e-9
            assert valid_aisle_start(e.state,c) and info['start_kind']=='aisle'
        assert ids==set(c['simulation']['aisle_start']['target_ids'])
    finally:e.close()


def test_far_curriculum_validation_is_valid_and_separate_from_existing_broad_cases():
    c=config();seen=set();old=json.loads((ROOT/'configs/validation_far_profile_0.json').read_text())
    signatures={json.dumps(r['options']['state'],sort_keys=True) for r in old['cases']}
    for p in c['auto_training']['profiles']:
        cc=copy.deepcopy(c);cc['simulation']['aisle_start'].update(p['aisle_start']);e=ParkingEnv(cc)
        cases=json.loads(Path(p['validation']).read_text())['cases']
        assert len(cases)==2*len(p['aisle_start']['target_ids'])
        try:
            for r in cases:
                assert r['seed'] not in seen;seen.add(r['seed'])
                assert json.dumps(r['options']['state'],sort_keys=True) not in signatures
                e.reset(seed=r['seed'],options=r['options']|dict(stage=3))
                assert valid_start_distance(e.state,e.bay,cc) and valid_aisle_start(e.state,cc)
        finally:e.close()


def test_recovery_demo_starts_far_and_invalid_kind_fails():
    c=profile_config(config());e=ParkingEnv(c)
    try:
        _,info=demonstration_start(e,12000009,'recovery')
        assert info['start_kind']=='aisle' and e.errors()[0]>=7.5
        with pytest.raises(ValueError,match='kind'):demonstration_start(e,0,'made_up')
    finally:e.close()


def test_clean_model_selection_and_retention_protect_both_objectives():
    old=dict(clean_success_rate=.6,success_rate=.7,line_violation_rate=.2,mean_position_error=.2)
    dirty=dict(old,success_rate=.9,line_violation_rate=.5)
    assert not selection_better(dirty,old,'clean_success_rate')
    assert selection_better(dict(old,clean_success_rate=.7),old,'clean_success_rate')
    r=lambda value:dict(aggregate=dict(success_rate=value))
    assert retention_not_worse(r(.75),r(.875),.125)
    assert not retention_not_worse(r(.5),r(.875),.125)
    assert meaningfully_worse(dict(old,clean_success_rate=.3),old,r(.8),r(.8),dict(selection_metric='clean_success_rate'))


def test_teacher_brakes_cleanly_in_tight_bays_with_actual_actuator_lag():
    from types import SimpleNamespace
    from parking_rl.control_probe import ReferencePolicy
    c=profile_config(config());b=c['bootstrap'];e=ParkingEnv(c)
    teacher=ReferencePolicy(SimpleNamespace(policy=None),None,c['vehicle'],b['teacher_stop_position'],
        b['teacher_stop_angle'],b['teacher_min_creep_speed'],b['teacher_approach_gain'])
    try:
        for index in (8,9,10):
            obs,_=demonstration_start(e,14000000+index*100,'aisle',bay_index=index)
            for _ in range(164):
                action,_=teacher.predict(obs);obs,_,term,trunc,info=e.step(action)
                if term or trunc:break
            assert info['reason']=='success' and info['line_crossings']==0
    finally:e.close()
