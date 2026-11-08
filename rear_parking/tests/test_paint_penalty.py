import copy
import csv
import math
from pathlib import Path
import numpy as np
import pytest
from parking_rl.env import ParkingEnv,load_config
from parking_rl.geometry import intersects
from parking_rl.model import State,footprint
from parking_rl.paint import PaintLines,remove_opening
from parking_rl.learning import train


def configured(config,lines):
    c=copy.deepcopy(config)
    c['layout'].update(obstacles=[],bays=[dict(id='test',x=0.,y=0.,yaw=0.,width=2.,depth=5.)],paint_lines=lines)
    c['simulation'].update(stage=1,bounds=[-50,50,-50,50],horizon=10.)
    c['reward'].update(line_contact=-2.,line_entry=-1.)
    c['line_rules']=dict(enabled=True,kinds=['parking_paint'],exclude_target_entrance=True,entrance_tolerance_m=.08)
    return c


def line(a,b,width=.09,kind='parking_paint'):
    return dict(points=[a,b],width=width,kind=kind)


def test_continuous_contact_entry_duration_and_reset(config):
    c=configured(config,[line([0,-4],[0,4])]);e=ParkingEnv(c)
    try:
        e.reset(options={'state':dict(x=0.,gear=1)})
        for step in range(2):
            _,reward,term,trunc,info=e.step([0,0]);terms=info['reward_terms']
            assert terms['line_contact']==pytest.approx(-.2)
            assert terms['line_entry']==(-1. if step==0 else 0.)
            assert info['line_crossings']==1 and info['line_touched'] and not term and not trunc
            assert sum(terms.values())==pytest.approx(reward)
        e.state.x=10.;e.step([0,0]);e.state.x=0.
        info=e.step([0,0])[-1];assert info['line_crossings']==2
        e.reset(options={'state':dict(x=10.)})
        assert e.line_crossings==0 and e.line_contact_seconds==0
        info=e.step([0,0])[-1]
        assert not info['line_touched'] and info['reward_terms']['line_entry']==0
    finally:e.close()


def test_rotated_body_corner_contacts_without_center_crossing(config):
    c=configured(config,[]);body=footprint(State(yaw=.6),c['vehicle']);corner=body[0]
    c['layout']['paint_lines']=[line(corner+[-.03,0],corner+[.03,0],width=.02)]
    p=PaintLines(c,c['layout']['bays'][0])
    assert p.contact_ids(body)==[0]
    assert p.contact_ids(footprint(State(x=-20.),c['vehicle']))==[]


def test_vectorized_contact_matches_rectangle_sat(config):
    c=configured(config,[line([-5,-3],[5,3]),line([-5,4],[5,4]),line([3,-5],[3,5])])
    p=PaintLines(c,c['layout']['bays'][0]);rng=np.random.default_rng(33)
    for _ in range(60):
        body=footprint(State(x=rng.uniform(-8,8),y=rng.uniform(-8,8),yaw=rng.uniform(-math.pi,math.pi)),c['vehicle'])
        for padding in (0.,.05):
            expected=sorted({int(i) for i,poly in zip(p.ids,p.polygons) if intersects(body,poly,padding)})
            assert p.contact_ids(body,padding)==expected


def test_only_target_opening_is_clipped_from_long_shared_line(config):
    c=configured(config,[line([2.5,-4],[2.5,4]),line([-2.5,1],[2.5,1])])
    p=PaintLines(c,c['layout']['bays'][0])
    tiny=dict(front=.1,rear=.1,width=.2)
    assert p.contact_ids(footprint(State(x=2.5,y=0),tiny))==[]
    assert p.contact_ids(footprint(State(x=2.5,y=2),tiny))==[0]
    assert p.contact_ids(footprint(State(x=0,y=1),tiny))==[1]
    # A transverse line crossing the entrance remains a penalized line.
    a=np.array([1.,0.]);b=np.array([4.,0.])
    assert len(remove_opening(a,b,(np.array([2.5,-1.]),np.array([2.5,1.])),.08))==1


def test_thin_line_crossing_between_clear_endpoints(config):
    c=configured(config,[line([5,-2],[5,2],width=.001)])
    c['vehicle'].update(front=.15,rear=.05,width=.2,wheelbase=.1,max_speed=10.,max_steer=.2)
    c['simulation'].update(dt=1.,sub_dt=1.,sweep_resolution=.03)
    e=ParkingEnv(c)
    try:
        e.reset(options={'state':dict(x=0.,speed=10.,gear=1)})
        assert not e.paint.contact_ids(footprint(e.state,e.c))
        info=e.step([0,1])[-1]
        assert not e.paint.contact_ids(footprint(e.state,e.c))
        assert info['line_touched'] and info['line_crossings']==1
        assert info['reward_terms']['line_entry']==-1 and info['reward_terms']['line_contact']<0
        assert info['reason']=='running'  # reward only; no solid-wall termination
    finally:e.close()


def test_disabled_rule_and_kind_filter(config):
    c=configured(config,[line([0,-4],[0,4],kind='access_hatching')])
    assert PaintLines(c,c['layout']['bays'][0]).contact_ids(footprint(State(),c['vehicle']))==[]
    c['line_rules']['kinds'].append('access_hatching')
    assert PaintLines(c,c['layout']['bays'][0]).contact_ids(footprint(State(),c['vehicle']))==[0]
    c.pop('line_rules')
    assert PaintLines(c,c['layout']['bays'][0]).contact_ids(footprint(State(),c['vehicle']))==[]
    c['reward']['line_contact']=1.
    with pytest.raises(ValueError,match='nonpositive'):PaintLines(c,c['layout']['bays'][0])


def test_ppo_logs_both_line_reward_terms(config,tmp_path):
    c=configured(config,[line([-20,0],[20,0],width=20)])
    c['simulation']['horizon']=.2
    c['training'].update(n_steps=16,batch_size=8,n_epochs=1,checkpoint_every=16,eval_every=100,curriculum=False)
    manifest=tmp_path/'validation.json';manifest.write_text('{"split":"validation","cases":[]}')
    result=train(c,tmp_path/'train',32,manifest)
    assert result['environment_steps']==32
    with (tmp_path/'train/reward_terms.csv').open() as f:rows=list(csv.DictReader(f))
    assert any(float(row['line_entry'])<0 for row in rows)
    assert all(float(row['line_contact'])<0 for row in rows)
    assert (tmp_path/'train/final/model.zip').exists()


def test_all_real_rviz_goal_footprints_clear_penalty_lines():
    c=load_config(Path(__file__).parents[1]/'configs/auto_aisle_lines.yaml');e=ParkingEnv(c)
    try:
        for index in range(len(c['layout']['bays'])):
            e.reset(seed=0,options={'bay_index':index,'start_mode':'aisle'})
            e.state.x,e.state.y,e.state.yaw=e.goal
            assert e.paint.contact_ids(footprint(e.state,e.c))==[]
    finally:e.close()
