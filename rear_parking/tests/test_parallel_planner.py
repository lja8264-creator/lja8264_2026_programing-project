import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.bootstrap import profile_config,exclusions
from parking_rl.aisle_starts import valid_aisle_start,apply_start_profile
from parking_rl.geometry import rotation
from parking_rl.model import State,footprint
from parking_rl.parallel_planner import ParallelPlanner,PlannedParallelReference
from parking_rl.parallel_parking import DemonstrationRestart

ROOT=Path(__file__).resolve().parents[1]


def config():return load_config(ROOT/'configs/parallel_clean_v1/config.yaml')


def plan():return json.loads((ROOT/'configs/parallel_clean_v1/reference_plan.json').read_text())


def test_vectorized_planner_checks_match_actual_collision_and_paint_geometry():
    e=ParkingEnv(config());e.reset(seed=17,options=dict(bay_index=11));p=ParallelPlanner(e)
    rng=np.random.default_rng(73);poses=np.column_stack([rng.uniform(-1,10,50),rng.uniform(-.5,5,50),rng.uniform(-.9,.9,50)])
    predicted=p.valid(poses)
    try:
        for pose,result in zip(poses,predicted):
            xy=e.goal[:2]+rotation(e.goal[2])@pose[:2];e.state=State(x=float(xy[0]),y=float(xy[1]),yaw=float(pose[2]+e.goal[2]))
            expected=not (e._collision(padding=p.margin) or e._outside() or e.paint.contact_ids(footprint(e.state,e.c),padding=p.margin))
            assert result==expected
    finally:e.close()


def test_explicit_paint_cost_mode_keeps_physical_collision_checks():
    e=ParkingEnv(config());e.reset(seed=17,options=dict(bay_index=11))
    hard=ParallelPlanner(e);soft=ParallelPlanner(e,paint_mode='penalize')
    rng=np.random.default_rng(73);poses=np.column_stack([rng.uniform(-1,10,50),rng.uniform(-.5,5,50),rng.uniform(-.9,.9,50)])
    predicted=soft.valid(poses)
    try:
        assert np.any(predicted & ~hard.valid(poses))
        for pose,result in zip(poses,predicted):
            xy=e.goal[:2]+rotation(e.goal[2])@pose[:2]
            e.state=State(x=float(xy[0]),y=float(xy[1]),yaw=float(pose[2]+e.goal[2]))
            assert result==(not (e._collision(padding=soft.margin) or e._outside()))
    finally:e.close()


def test_planned_reference_really_completes_all_three_places_without_lines():
    c=profile_config(config());e=ParkingEnv(c)
    try:
        for index in (11,12,13):
            obs,info=e.reset(seed=34000000+index,options=dict(bay_index=index))
            assert e.start_kind=='aisle' and valid_aisle_start(e.state,c) and e.errors()[0]>=9.5
            reference=PlannedParallelReference(e.c,plan(),side=e.bay['road_side'])
            for _ in range(365):
                action,_=reference.predict(obs);obs,_,term,trunc,info=e.step(action)
                assert not info['line_touched']
                if term or trunc:break
            assert info['reason']=='success' and info['line_crossings']==0
            assert 80<info['elapsed']<180 and info['gear_switches']>1
            assert e.success_geometry()
    finally:e.close()


def test_planned_restart_reproduces_a_training_command_without_validation(tmp_path):
    c=profile_config(config());e=ParkingEnv(c);observations=[];commands=[]
    try:
        obs,_=e.reset(seed=34000444,options=dict(bay_index=11));reference=PlannedParallelReference(e.c,plan(),side=1.)
        for _ in range(14):
            observations.append(obs.copy());action,_=reference.predict(obs);commands.append(action.copy());obs,*_=e.step(action)
    finally:e.close()
    import yaml
    (tmp_path/'config.yaml').write_text(yaml.safe_dump(c))
    (tmp_path/'dataset.json').write_text(json.dumps(dict(splits=dict(train=dict(episodes=[dict(parking_style='parallel',target_id='parallel_right_01')])))))
    np.savez(tmp_path/'train.npz',observations=observations,episode_ids=np.zeros(len(observations),int))
    oracle=DemonstrationRestart(tmp_path,c['vehicle']);restored,meta=oracle.restart(observations[10],1.)
    assert meta['normalized_distance']==pytest.approx(0.)
    actual,_=restored.predict(observations[10]);assert np.allclose(actual,commands[10])


def test_nested_manifests_and_per_bay_ranges_are_applied(tmp_path):
    nested=tmp_path/'nested';nested.mkdir();(nested/'validation.json').write_text(json.dumps(dict(split='validation',cases=[dict(seed=123,options={})])))
    assert exclusions(tmp_path)[0]=={123}
    c=config();profile=c['auto_training']['profiles'][0];original=copy.deepcopy(c)
    apply_start_profile(c,profile)
    assert c['vehicle']==original['vehicle'] and c['reward']==original['reward']
    assert c['simulation']['parallel_start_outside'] and c['simulation']['parallel_curriculum_band'] is None
    assert c['layout']['bays'][11]['start_rules']['road_offset_m']==profile['bay_start_rules']['parallel_right_01']['road_offset_m']
    with pytest.raises(ValueError,match='Unknown bay'):apply_start_profile(c,dict(bay_start_rules={'missing':{}}))
