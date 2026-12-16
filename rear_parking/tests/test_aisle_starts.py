import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.aisle_starts import entrance,valid_aisle_start
from parking_rl.geometry import wrap
from parking_rl.manual import ManualSession
from parking_rl.cli import replay


ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def aisle_config():return load_config(ROOT/'configs/training_rviz_20261107_03_aisle.yaml')


def test_varied_aisle_poses_all_bays_and_gears(aisle_config):
    e=ParkingEnv(aisle_config);states=[];gears=set();directions=set()
    for index,bay in enumerate(aisle_config['layout']['bays']):
        for seed in range(4):
            _,info=e.reset(seed=index*100+seed,options={'bay_index':index,'start_mode':'aisle'})
            assert info['start_kind']=='aisle' and valid_aisle_start(e.state,aisle_config)
            assert e.state.speed==0 and not e._collision() and not e._outside()
            assert np.linalg.norm(e.state.pose()[:2]-e.goal[:2])>1.
            states.append(e.state.pose());gears.add(e.state.gear)
            directions.add(int(math.cos(wrap(e.state.yaw-bay['aisle_heading']))>0))
    assert gears=={-1,1} and directions=={0,1}
    assert np.ptp(np.array(states)[:,0])>10 and np.ptp(np.array(states)[:,1])>10
    e.close()


def test_seed_reproducible_and_explicit_invalid_pose_rejected(aisle_config):
    e=ParkingEnv(aisle_config)
    first=e.reset(seed=515,options={'start_mode':'aisle'})
    second=e.reset(seed=515,options={'start_mode':'aisle'})
    assert np.array_equal(first[0],second[0]) and first[1]==second[1]
    b=aisle_config['layout']['bays'][0]
    with pytest.raises(ValueError):e.reset(options={'bay_index':0,'state':dict(x=b['x'],y=b['y'],yaw=b['yaw']), 'start_kind':'aisle'})
    e.close()


def test_mixture_retains_easy_examples(aisle_config):
    e=ParkingEnv(aisle_config);counts={'aisle':0,'curriculum':0}
    for seed in range(80):
        _,info=e.reset(seed=seed);counts[info['start_kind']]+=1
        if info['start_kind']=='curriculum':
            assert info['target_id']==aisle_config['layout']['bays'][0]['id']
            assert e.errors()[0]<=2.01 and e.errors()[1]<=.021
    assert 40<=counts['aisle']<=70 and counts['curriculum']>0
    e.close()


def test_missing_aisle_geometry_is_not_replaced_with_easy_start(config):
    config['layout'].pop('aisle_polygons',None);config['simulation']['start_mode']='aisle'
    with pytest.raises(ValueError,match='aisle polygons'):ParkingEnv(config).reset(seed=3)


def test_manual_new_start_record_and_replay(aisle_config,tmp_path,monkeypatch):
    monkeypatch.setenv('SDL_VIDEODRIVER','dummy')
    s=ManualSession(aisle_config,3,tmp_path/'manual.json','angled_09','aisle')
    try:
        s.reset();s.env.clock=SimpleNamespace(tick=lambda fps:None);first=s.env.state.pose().copy()
        s.advance([0,0]);s.new_start();assert not np.array_equal(first,s.env.state.pose())
        s.advance([0,0]);s.save()
    finally:s.env.close()
    assert replay(tmp_path/'manual.json',True)['max_state_error']==0.
