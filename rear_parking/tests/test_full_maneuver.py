import copy
import math
from pathlib import Path
import json
import numpy as np
import pytest
pytest.importorskip('shapely')
from shapely.geometry import Point
from parking_rl.env import load_config,ParkingEnv
from parking_rl.aisle_starts import apply_start_profile,valid_aisle_start,valid_start_distance
from parking_rl.drivable import DrivableRegion
from parking_rl.geometry import wrap,rectangle
from parking_rl.model import State,footprint

ROOT=Path(__file__).resolve().parents[1]


def config():return load_config(ROOT/'configs/full_maneuver_v1/config.yaml')


def test_full_starts_are_outside_forward_gear_and_have_real_heading_difference():
    original=config()
    for profile in original['auto_training']['profiles']:
        c=apply_start_profile(copy.deepcopy(original),profile);e=ParkingEnv(c)
        try:
            cases=json.loads(Path(profile['validation']).read_text())['cases']
            assert len(cases)==6
            for case in cases:
                obs,info=e.reset(seed=case['seed'],options=case['options']|dict(stage=3))
                assert obs.shape==(45,) and e.state.gear==1 and info['start_kind']=='aisle'
                assert valid_aisle_start(e.state,c) and valid_start_distance(e.state,e.bay,c)
                assert not e._collision() and not e._outside() and not e.success_geometry()
                angle=abs(math.degrees(wrap(e.state.yaw-e.goal[2])))
                if profile['name']=='turn_15_30':assert 15<=angle<=30
                if profile['name']=='turn_30_60':assert 30<=angle<=60
                if profile['name']=='turn_75_105':assert 75<=angle<=105
                if profile['name']=='front_facing':assert angle>165
            for seed in range(12):
                e.reset(seed=45000000+seed)
                assert valid_aisle_start(e.state,c) and e.state.gear==1 and e.errors()[0]>=9.5
        finally:e.close()


def test_drivable_checks_entire_body_including_holes_and_allows_polygon_seams():
    c=config();body=footprint(State(),c['vehicle'])
    c['simulation']['drivable_margin_m']=0.
    c['layout']['aisle_polygons']=[rectangle(-2,0,0,2.3,2.,6.).tolist(),rectangle(2.4,0,0,2.,1.7,6.).tolist()]
    bay=dict(polygon=rectangle(20,0,0,2.,2.,3.).tolist());region=DrivableRegion(c,bay)
    assert all(region.region.covers(Point(point)) for point in body)
    assert not region.covers(body)  # Gap between the axles is not detected by corner-only checks.
    c['layout']['aisle_polygons']=[rectangle(-1,0,0,1.,1.,4.).tolist()]
    bay=dict(polygon=rectangle(2,0,0,2.,2.,4.).tolist());region=DrivableRegion(c,bay)
    assert region.covers(body)  # Straddling the aisle/target seam is valid.
    assert not region.covers(body,padding=1.)


def test_swept_envelope_stops_before_leaving_allowed_road(config):
    c=copy.deepcopy(config);c['simulation'].update(maneuver_drivable=True,drivable_margin_m=.02,bounds=[-20,20,-20,20])
    c['layout']['aisle_polygons']=[rectangle(0,0,0,10.,10.,20.).tolist()]
    c['layout']['bays'][0]=dict(id='target',x=0.,y=0.,yaw=0.,depth=5.2,width=2.6,polygon=rectangle(0,0,0,2.6,2.6,2.6).tolist())
    c['layout']['obstacles']=[]
    e=ParkingEnv(c)
    try:
        e.reset(options=dict(stage=1,bay_index=0,state=dict(x=6.38,y=0.,yaw=0.,speed=1.,gear=1)))
        _,_,terminated,truncated,info=e.step([0.,1./c['vehicle']['max_speed']])
        assert terminated and not truncated and info['reason']=='out_of_bounds'
        assert footprint(e.state,e.c)[:,0].max()<=10.
    finally:e.close()


def test_invalid_direction_configuration_rejected_instead_of_guessing():
    c=config();c['simulation']['aisle_start']['heading_mode']='aisle';c['layout']['bays'][5].pop('aisle_heading')
    e=ParkingEnv(c)
    try:
        with pytest.raises(ValueError,match='explicitly configured aisle heading'):e.reset(options=dict(bay_index=5))
        e.sim['aisle_start'].update(heading_mode='goal_offset',heading_offsets_rad=[[0,float('nan')]])
        with pytest.raises(ValueError,match='heading offset'):e.reset(options=dict(bay_index=6))
    finally:e.close()


def test_front_is_in_training_resets_now_and_explicit_replays_are_unchanged():
    c=load_config(ROOT/'configs/front_mixed_v1/config.yaml');e=ParkingEnv(c);front=rear=0
    try:
        for seed in range(51000000,51000080):
            e.reset(seed=seed)
            angle=abs(math.degrees(wrap(e.state.yaw-e.goal[2])))
            if angle>150:front+=1
            else:
                assert 15-1e-6<=angle<=30+1e-6
                rear+=1
            assert e.state.gear==1 and e.state.speed==0.
            assert valid_aisle_start(e.state,c) and valid_start_distance(e.state,e.bay,c)
        assert front>=20 and rear>=20
        initial=e.initial_state.copy();index=next(i for i,b in enumerate(c['layout']['bays']) if b['id']==e.bay['id'])
        e.reset(seed=42,options=dict(state=initial,bay_index=index,start_kind='aisle'))
        assert e.initial_state==initial
        e.sim['aisle_start']['approach_choices'][0]['weight']=float('nan')
        with pytest.raises(ValueError,match='approach weights'):e.reset(seed=1)
    finally:e.close()
