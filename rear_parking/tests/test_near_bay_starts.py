import json
import math
from collections import Counter
from pathlib import Path
import numpy as np
import pytest
from shapely.geometry import Polygon
from shapely.affinity import translate
from gymnasium.utils.env_checker import check_env
from parking_rl.env import ParkingEnv,load_config
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.model import State,footprint
from parking_rl.geometry import wrap
from parking_rl.near_bay_starts import free_aisle,BUCKETS
from parking_rl.learning import load_policy,train
from parking_rl.live_view import TrainingReplay

ROOT=Path('rear_parking/configs/ppo_near_bay_v5')


@pytest.fixture(scope='module')
def near_config():return load_config(ROOT/'config.yaml')


def splits(c):
    return [c['direct_ppo']['training_starts'],
        [r['options'] for r in json.loads((ROOT/'validation.json').read_text())['cases']],
        [r['options'] for r in json.loads((ROOT/'held_out.json').read_text())['cases']]]


def test_every_selectable_bay_has_balanced_independent_local_starts(near_config):
    c=near_config;train_rows,valid,held=splits(c)
    indices={i for i,b in enumerate(c['layout']['bays']) if b['id'] in c['direct_ppo']['target_ids']}
    assert len(indices)==21
    assert Counter(r['bay_index'] for r in train_rows)==dict.fromkeys(indices,48)
    assert Counter(r['bay_index'] for r in valid)==Counter(r['bay_index'] for r in held)==dict.fromkeys(indices,6)
    for i in indices:
        assert Counter(r['start_kind'] for r in train_rows if r['bay_index']==i)=={
            'near_bay_before':16,'near_bay_alongside':16,'near_bay_past':16}
    signatures=lambda rows:{json.dumps(r['state'],sort_keys=True) for r in rows}
    assert not signatures(train_rows)&(signatures(valid)|signatures(held))
    assert not signatures(valid)&signatures(held)


def test_all_handoffs_are_reachable_by_forward_search_without_entering_any_bay(near_config):
    c=near_config;allowed=free_aisle(c);vehicle=c['vehicle']
    offset=(vehicle['front']-vehicle['rear'])/2
    for rows in splits(c):
        for row in rows:
            bay=c['layout']['bays'][row['bay_index']];state=State(**row['state'])
            assert state.gear==1 and state.speed==0. and state.steer==0.
            lane=c['handoff_starts']['lanes'][bay['id']]
            assert abs(wrap(state.yaw-lane['yaw']))<=math.radians(8)+1e-9
            body=Polygon(footprint(state,vehicle))
            # Independent geometric construction: hull of current and 2m-back bodies.
            earlier=translate(body,xoff=-2*math.cos(state.yaw),yoff=-2*math.sin(state.yaw))
            swept=body.union(earlier).convex_hull.buffer(.12)
            assert allowed.covers(swept)
            goal=np.array([bay['x'],bay['y']])-offset*np.array([math.cos(bay['yaw']),math.sin(bay['yaw'])])
            assert 3.<=np.linalg.norm(state.pose()[:2]-goal)<=10.
            center=state.pose()[:2]+offset*np.array([math.cos(state.yaw),math.sin(state.yaw)])
            along=float((center-lane['portal'])@np.asarray(lane['axis']))
            low,high=BUCKETS[row['start_kind'].removeprefix('near_bay_')]
            assert low-1e-8<=along<=high+1e-8


def test_near_bay_task_has_no_entrance_gate_and_still_requires_reverse_parking(near_config):
    c=near_config;e=DirectParkingEnv(c)
    assert 'forward_entry' not in c['simulation'] and not c['observation'].get('forward_entry')
    try:
        seen=set()
        for row in c['direct_ppo']['training_starts']:
            if row['bay_index'] in seen:continue
            seen.add(row['bay_index']);obs,info=e.reset(options=row)
            assert obs.shape==(61,) and e.entry_complete and not e._outside()
            assert e.state.gear==1
            _,_,_,_,info=e.step([0.,-1.])
            assert info['reason']!='forward_entry_violation'
            e.state=State(*e.goal,gear=-1)
            assert not e._outside() and e.success_geometry()
            e.state.gear=1;assert not e.success_geometry()
        check_env(e,skip_render_check=True)
    finally:e.close()


def test_parking_actor_and_statistics_are_preserved_during_handoff_adaptation(near_config):
    c=near_config;source=Path(c['direct_ppo']['source_bundle'])
    previous=load_config(source/'config.yaml')
    old,on=load_policy(source,previous);new,nn=load_policy(ROOT/'warm_start',c)
    try:
        raw=np.random.default_rng(55).uniform(-1.,1.,(16,61)).astype('float32')
        np.testing.assert_array_equal(old.predict(on.normalize_obs(raw),deterministic=True)[0],
                                      new.predict(nn.normalize_obs(raw),deterministic=True)[0])
        np.testing.assert_array_equal(on.obs_rms.mean,nn.obs_rms.mean)
        assert not nn.training
    finally:on.close();nn.close()


def test_training_and_live_replay_use_the_new_local_handoffs(near_config,tmp_path):
    import copy
    c=copy.deepcopy(near_config)
    c['training'].update(n_steps=16,batch_size=8,n_epochs=1,checkpoint_every=1000,eval_every=1000,stop_file=str(tmp_path/'STOP'))
    c['simulation']['horizon']=1.
    result=train(c,tmp_path/'run',16,ROOT/'validation.json',ROOT/'warm_start',env_factory=DirectParkingEnv)
    assert result['environment_steps']==16
    checked=TrainingReplay(tmp_path/'run');latest=TrainingReplay(tmp_path/'run')
    try:
        checked.poll();latest.poll();assert checked.follow()
        assert checked.current['start_kind'].startswith('near_bay_') and checked.max_verified_error<1e-8
        assert latest.follow(logged_state=True)
        np.testing.assert_array_equal(checked.env.state.pose(),latest.env.state.pose())
        assert checked.env.entry_complete and latest.env.entry_complete
    finally:checked.close();latest.close()
