import copy
import csv
import math
from pathlib import Path
import numpy as np
import pytest
from parking_rl.centering import Centering
from parking_rl.env import ParkingEnv,load_config
from parking_rl.geometry import box,rotation
from parking_rl.model import State,footprint
from parking_rl.learning import train,load_policy,evaluate


def configured(config,yaw=0.):
    c=copy.deepcopy(config)
    bay=dict(id='center_test',x=0.,y=0.,yaw=yaw,width=3.,depth=6.,boundary_line_width=.09,entrance_edge=3)
    bay['polygon']=box(bay).tolist()
    c['layout'].update(bays=[bay],obstacles=[],paint_lines=[])
    c['simulation'].update(stage=1,bounds=[-40,40,-40,40],horizon=3.,start_mode='curriculum')
    c['centering']=dict(enabled=True,lateral_scale_m=.15)
    c['reward'].update(center_progress=4.,centered_success=20.)
    return c


def parked_state(c,lateral=0.,gear=-1):
    bay=c['layout']['bays'][0];offset=(c['vehicle']['front']-c['vehicle']['rear'])/2
    xy=np.array([bay['x'],bay['y']])+rotation(bay['yaw'])@[-offset,lateral]
    return dict(x=float(xy[0]),y=float(xy[1]),yaw=bay['yaw'],gear=gear)


@pytest.mark.parametrize('yaw',[0.,.7,-2.])
def test_center_measures_equal_clearance_in_target_frame(config,yaw):
    c=configured(config,yaw);measure=Centering(c,c['layout']['bays'][0])
    centered=measure.measure(footprint(State(**parked_state(c)),c['vehicle']))
    assert centered['center_error_m']==pytest.approx(0.,abs=1e-12)
    assert centered['left_clearance_m']==pytest.approx((3.-c['vehicle']['width'])/2-.045)
    assert centered['left_clearance_m']==pytest.approx(centered['right_clearance_m'])
    for offset in (-.15,.15):
        result=measure.measure(footprint(State(**parked_state(c,offset)),c['vehicle']))
        assert result['center_error_m']==pytest.approx(.15)
        assert result['center_quality']==pytest.approx(math.exp(-.5))


def test_centered_completion_has_more_bonus_once(config):
    c=configured(config);results=[]
    for offset in (0.,.15):
        e=ParkingEnv(c);e.reset(options={'state':parked_state(c,offset)})
        bonuses=[]
        try:
            for _ in range(6):
                _,reward,term,trunc,info=e.step([0,0]);bonuses.append(info['reward_terms']['centered_success'])
                assert sum(info['reward_terms'].values())==pytest.approx(reward)
            assert term and not trunc and info['reason']=='success'
            assert bonuses[:-1]==[0.]*5
            assert info['reward_terms']['success']==100.
            results.append(sum(bonuses))
            with pytest.raises(RuntimeError):e.step([0,0])
        finally:e.close()
    assert results[0]==pytest.approx(20.)
    assert results[1]==pytest.approx(20*math.exp(-.5)) and results[0]>results[1]


@pytest.mark.parametrize('yaw',[0.,1.5707963267948966,3.141592653589793])
def test_parallel_side_entry_still_measures_vehicle_lateral_center(config,yaw):
    c=configured(config,yaw);bay=c['layout']['bays'][0]
    bay.update(entrance_edge=0,centering_edges=[0,2])
    measure=Centering(c,bay)
    centered=measure.measure(footprint(State(**parked_state(c)),c['vehicle']))
    assert centered['center_error_m']==pytest.approx(0.,abs=1e-12)
    assert centered['left_clearance_m']==pytest.approx((3.-c['vehicle']['width'])/2-.045)
    for shift in (-.15,.15):
        body=footprint(State(**parked_state(c,shift)),c['vehicle'])
        assert measure.measure(body)['center_error_m']==pytest.approx(abs(shift))
    state=State(**parked_state(c));state.x+=.1*math.cos(yaw);state.y+=.1*math.sin(yaw)
    assert measure.measure(footprint(state,c['vehicle']))['center_error_m']==pytest.approx(0.,abs=1e-12)


def test_stationary_and_closed_centering_cycle_cannot_farm_progress(config):
    c=configured(config);e=ParkingEnv(c)
    try:
        e.reset(options={'state':parked_state(c,.25,gear=1)})
        for _ in range(3):
            _,reward,_,_,info=e.step([0,0])
            assert info['reward_terms']['center_progress']==0 and info['reward_terms']['centered_success']==0
            assert reward<0
        initial=e.center_metrics['center_quality'];progress=[]
        for offset in (.1,0.,-.1,.25):
            e.state.y=offset
            info=e.step([0,0])[-1];progress.append(info['reward_terms']['center_progress'])
        assert max(progress)>0 and min(progress)<0
        assert sum(progress)==pytest.approx(4*(e.center_metrics['center_quality']-initial),abs=1e-12)
        assert sum(progress)==pytest.approx(0.,abs=1e-12)
    finally:e.close()


def test_centerline_outside_partial_body_wrong_heading_and_moving_no_completion_bonus(config):
    c=configured(config);e=ParkingEnv(c)
    try:
        for state in (dict(x=6.,y=0.,yaw=0.,gear=-1),dict(x=0.,y=0.,yaw=0.,gear=-1)):
            e.reset(options={'state':state})
            assert e.center_metrics['center_error_m']==0 and e.center_metrics['center_quality']==0
            info=e.step([0,0])[-1]
            assert info['reward_terms']['centered_success']==0 and info['reward_terms']['center_progress']==0
        for values in (dict(yaw=.2),dict(speed=.3),dict(gear=1)):
            e.reset(options={'state':parked_state(c)|values})
            info=e.step([0,0])[-1]
            assert info['reason']!='success' and info['reward_terms']['centered_success']==0
    finally:e.close()


def test_actual_skewed_rviz_boundaries_not_axis_aligned_box():
    c=load_config(Path(__file__).parents[1]/'configs/auto_aisle_centered.yaml');e=ParkingEnv(c)
    try:
        for index in range(len(c['layout']['bays'])):
            e.reset(seed=0,options={'bay_index':index,'start_mode':'aisle'})
            e.state.x,e.state.y,e.state.yaw=e.goal
            metrics=e.centering.measure(footprint(e.state,e.c))
            assert metrics['center_error_m']==pytest.approx(abs(metrics['left_clearance_m']-metrics['right_clearance_m'])/2)
            assert metrics['left_clearance_m']>0 and metrics['right_clearance_m']>0
            assert 0.<metrics['center_quality']<=1.
    finally:e.close()


def test_old_config_disables_bonus_and_invalid_scale_rejected(config):
    c=configured(config);c.pop('centering');measure=Centering(c,c['layout']['bays'][0])
    assert measure.measure(footprint(State(**parked_state(c)),c['vehicle']))['center_quality']==0
    c['centering']=dict(enabled=True,lateral_scale_m=0.)
    with pytest.raises(ValueError,match='scale'):Centering(c,c['layout']['bays'][0])


def test_ppo_and_frozen_evaluation_record_centering(config,tmp_path):
    c=configured(config);c['simulation']['horizon']=.2
    c['training'].update(n_steps=16,batch_size=8,n_epochs=1,checkpoint_every=16,eval_every=100,curriculum=False)
    manifest=tmp_path/'validation.json';manifest.write_text('{"split":"validation","cases":[]}')
    report=train(c,tmp_path/'train',32,manifest);assert report['environment_steps']==32
    with (tmp_path/'train/reward_terms.csv').open() as stream:rows=list(csv.DictReader(stream))
    assert all(key in rows[0] for key in ('center_progress','centered_success','center_error_m','left_clearance_m','right_clearance_m'))
    model,norm=load_policy(tmp_path/'train/final',c)
    cases=[dict(name='parked',stage=1,seed=12,options={'state':parked_state(c)})]
    try:
        result=evaluate(None,c,cases,norm=None)
        assert result['episodes'][0]['center_error_m']==0.
        assert result['aggregate']['mean_center_error_m']==0.
    finally:
        if norm:norm.close()
