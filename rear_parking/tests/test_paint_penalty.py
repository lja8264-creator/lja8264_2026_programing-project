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


def test_block_position_on_line_contact_is_opt_in_and_preserves_reward_sum(config):
    # Paint strip along y=1.05 so the car at y=0.25 touches the line while y=0.0 stays clear.
    lines=[line([-4.,1.05],[4.,1.05],width=.10)]
    c_default=configured(config,lines)
    c_blocked=copy.deepcopy(c_default)
    c_blocked['reward']['block_position_on_line_contact']=True

    e_def=ParkingEnv(c_default);e_blk=ParkingEnv(c_blocked)
    try:
        e_def.reset(options={'state':dict(x=1.5,y=.25,yaw=0.,speed=-.6,gear=-1)})
        e_blk.reset(options={'state':dict(x=1.5,y=.25,yaw=0.,speed=-.6,gear=-1)})
        _,r_def,_,_,info_def=e_def.step([0.,-.5])
        _,r_blk,_,_,info_blk=e_blk.step([0.,-.5])
        assert info_def['line_touched'] and info_blk['line_touched']
        assert info_def['reward_terms']['position']>0.
        assert info_blk['reward_terms']['position']==0.
        assert sum(info_blk['reward_terms'].values())==pytest.approx(r_blk)
        assert r_blk==pytest.approx(r_def-info_def['reward_terms']['position'])

        # Retreating away from goal while touching line keeps its negative position delta (no free retreat exploit).
        e_blk.reset(options={'state':dict(x=1.0,y=.25,yaw=0.,speed=.6,gear=1)})
        _,r_retreat,_,_,info_retreat=e_blk.step([0.,.5])
        assert info_retreat['line_touched']
        assert info_retreat['reward_terms']['position']<0.
        assert sum(info_retreat['reward_terms'].values())==pytest.approx(r_retreat)

        # Clean step (y=0.0, clear of y=1.05 line) earns full positive position_progress.
        e_blk.reset(options={'state':dict(x=1.5,y=0.,yaw=0.,speed=-.6,gear=-1)})
        _,r_clean,_,_,info_clean=e_blk.step([0.,-.5])
        assert not info_clean['line_touched']
        assert info_clean['reward_terms']['position']>0.
        assert sum(info_clean['reward_terms'].values())==pytest.approx(r_clean)
    finally:
        e_def.close();e_blk.close()

    bad=copy.deepcopy(c_default)
    bad['reward']['block_position_on_line_contact']='yes'
    with pytest.raises(ValueError):
        ParkingEnv(bad)


def test_near_bay_pose_shaping_telescopes_and_penalizes_overrotation(config,tmp_path):
    c=configured(config,[])
    ms=0.8*c['vehicle']['max_steer']
    # Default config omits near_bay_pose term completely.
    e0=ParkingEnv(c)
    try:
        e0.reset(options={'state':dict(x=1.0,y=0.,yaw=.2,gear=-1)})
        assert 'near_bay_pose' not in e0.step([0.,0.])[4]['reward_terms']
    finally:
        e0.close()

    c['reward']['near_bay_pose_shaping']=dict(
        inner_distance_m=2.5,
        outer_distance_m=5.0,
        angle_weight=1.5,
        lateral_weight=1.0,
        max_angle_deg=40.,
        max_lateral_m=.7,
        exclude_parallel=True,
    )
    e=ParkingEnv(c)
    try:
        # 1) Over-rotating inside bay (yaw: -0.02 rad -> larger magnitude with full steer in reverse) loses near_bay_pose.
        e.reset(options={'state':dict(x=0.5,y=0.,yaw=-.02,speed=-.6,steer=ms,gear=-1)})
        _,r_over,_,_,info_over=e.step([1.,-.5])
        assert info_over['reward_terms']['near_bay_pose']<0.
        assert sum(info_over['reward_terms'].values())==pytest.approx(r_over)

        # 2) Counter-steering in D to straighten yaw (yaw: -0.30 rad -> closer to 0) gains near_bay_pose immediately.
        e.reset(options={'state':dict(x=0.2,y=.2,yaw=-.30,speed=.6,steer=ms,gear=1)})
        _,r_fix,_,_,info_fix=e.step([1.,.5])
        assert info_fix['reward_terms']['near_bay_pose']>0.
        assert sum(info_fix['reward_terms'].values())==pytest.approx(r_fix)

        # 3) Exact telescoping over an arbitrary trajectory returning to the exact initial pose => net near_bay_pose == 0.
        e.reset(options={'state':dict(x=1.0,y=.15,yaw=.18,speed=0.,steer=0.,gear=1)})
        start_pose=(e.state.x,e.state.y,e.state.yaw)
        total_shaping=0.
        for act in ([.8,.5],[-.6,.4],[-.5,-.5],[.7,-.4]):
            _,rw,_,_,inf=e.step(act)
            assert sum(inf['reward_terms'].values())==pytest.approx(rw)
            total_shaping+=inf['reward_terms']['near_bay_pose']
        before_last=e._near_bay_potential()
        e.state.x,e.state.y,e.state.yaw=start_pose
        total_shaping+=(e._near_bay_potential()-before_last)
        assert total_shaping==pytest.approx(0.,abs=1e-9)

        # 4) Far outside outer_distance_m (>= 5.0m from goal): zero shaping.
        e.reset(options={'state':dict(x=10.,y=0.,yaw=.4,speed=-.5,steer=ms,gear=-1)})
        assert e.step([.5,-.5])[4]['reward_terms']['near_bay_pose']==0.
    finally:
        e.close()

    # Parallel exclusion and CSV logging check:
    c_par=copy.deepcopy(c)
    c_par['layout']['bays'][0]['parking_style']='parallel'
    ep=ParkingEnv(c_par)
    try:
        ep.reset(options={'state':dict(x=.5,y=.2,yaw=.3,speed=-.5,steer=ms,gear=-1)})
        assert ep.step([.8,-.5])[4]['reward_terms']['near_bay_pose']==0.
    finally:
        ep.close()

    c['simulation']['horizon']=.4
    c['training'].update(n_steps=16,batch_size=8,n_epochs=1,checkpoint_every=16,eval_every=100,curriculum=False)
    manifest=tmp_path/'val.json';manifest.write_text('{"split":"validation","cases":[]}')
    res=train(c,tmp_path/'train_nb',32,manifest)
    assert res['environment_steps']==32
    with (tmp_path/'train_nb/reward_terms.csv').open() as f:
        rows=list(csv.DictReader(f))
    assert 'near_bay_pose' in rows[0]

    for bad_shaping in (dict(inner_distance_m=4.,outer_distance_m=3.,angle_weight=1.),
                        dict(inner_distance_m=2.,outer_distance_m=4.,angle_weight=0.,lateral_weight=0.)):
        bad=copy.deepcopy(c)
        bad['reward']['near_bay_pose_shaping']=bad_shaping
        with pytest.raises(ValueError):
            ParkingEnv(bad)


def test_clean_success_bonus_and_dirty_success_scale_are_opt_in_and_differentiate_clean_finish(config):
    c=configured(config,[])
    c['layout']['bays']=[dict(id='test',x=0.,y=0.,yaw=0.,width=2.5,depth=5.2)]
    c['simulation'].update(dt=.2,sub_dt=.05,success_hold=.2)
    c['centering']=dict(enabled=True)
    c['reward'].update(success=100.,centered_success=20.,clean_success_bonus=35.,dirty_success_scale=0.65)
    goal_pose=dict(x=float(-((c['vehicle']['front']-c['vehicle']['rear'])/2)),y=0.,yaw=0.,speed=0.,steer=0.,gear=-1)

    e=ParkingEnv(c)
    try:
        # Clean park (line_crossings == 0, line_contact_seconds == 0): gets full success + bonus + full centered_success
        e.reset(options={'state':goal_pose})
        _,_,term_clean,_,info_clean=e.step([0.,0.])
        assert term_clean and info_clean['reason']=='success'
        assert info_clean['reward_terms']['success']==pytest.approx(135.)
        assert info_clean['reward_terms']['centered_success']==pytest.approx(20.*info_clean['center_quality'])

        # Dirty park (prior line crossing recorded): scaled by dirty_success_scale, no clean_success_bonus
        e.reset(options={'state':goal_pose})
        e.line_crossings=1
        _,_,term_dirty,_,info_dirty=e.step([0.,0.])
        assert term_dirty and info_dirty['reason']=='success'
        assert info_dirty['reward_terms']['success']==pytest.approx(65.)
        assert info_dirty['reward_terms']['centered_success']==pytest.approx(20.*0.65*info_dirty['center_quality'])
    finally:
        e.close()

    for bad_kw in (dict(clean_success_bonus=-1.),dict(dirty_success_scale=1.2),dict(dirty_success_scale=-.1)):
        bad=copy.deepcopy(c)
        bad['reward'].update(bad_kw)
        with pytest.raises(ValueError):
            ParkingEnv(bad)


def test_hold_progress_weight_is_opt_in_and_strictly_telescopes(config):
    c=configured(config,[])
    c['layout']['bays']=[dict(id='test',x=0.,y=0.,yaw=0.,width=2.5,depth=5.2)]
    c['simulation'].update(dt=.2,sub_dt=.05,success_hold=.6)
    goal_pose=dict(x=float(-((c['vehicle']['front']-c['vehicle']['rear'])/2)),y=0.,yaw=0.,speed=0.,steer=0.,gear=-1)

    e0=ParkingEnv(c)
    try:
        e0.reset(options={'state':goal_pose})
        assert 'hold_progress' not in e0.step([0.,0.])[4]['reward_terms']
    finally:
        e0.close()

    c['reward']['hold_progress_weight']=30.
    e=ParkingEnv(c)
    try:
        e.reset(options={'state':goal_pose})
        # Step 1: holds 0.2s (< 0.6s) => immediate +6.0 hold_progress
        _,r1,term1,_,info1=e.step([0.,0.])
        assert not term1 and info1['reward_terms']['hold_progress']==pytest.approx(6.0)
        assert sum(info1['reward_terms'].values())==pytest.approx(r1)
        # Step 2: accelerate in reverse out of stop => speed > success_speed => hold resets to 0.0 => -6.0 (net 0.0!)
        _,r2,term2,_,info2=e.step([0.,-1.])
        assert not term2 and info2['reward_terms']['hold_progress']==pytest.approx(-6.0)
        assert info1['reward_terms']['hold_progress']+info2['reward_terms']['hold_progress']==pytest.approx(0.)
    finally:
        e.close()
