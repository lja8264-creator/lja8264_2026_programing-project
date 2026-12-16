import copy
import numpy as np
import pytest
pytest.importorskip('shapely')
from parking_rl.env import ParkingEnv
from parking_rl.generalization_env import GeneralizationParkingEnv
from parking_rl.boundary_clearance import proximity_cost
from parking_rl.drivable import DrivableRegion
from parking_rl.geometry import rectangle
from parking_rl.model import footprint


def configured(config):
    c=copy.deepcopy(config)
    c['simulation'].update(maneuver_drivable=True,drivable_margin_m=.12,bounds=[-20,20,-20,20],horizon=30.)
    c['layout']['aisle_polygons']=[rectangle(0,0,0,10.,10.,20.).tolist()]
    c['layout']['bays']=[dict(id='angled_01',x=0.,y=0.,yaw=0.,depth=5.2,width=2.6,
        polygon=rectangle(0,0,0,2.6,2.6,2.6).tolist())]
    c['layout']['obstacles']=[]
    c['generalization_training']=dict(position_jitter_m=.1,yaw_jitter_deg=1.)
    c['direct_ppo']=dict(training_starts=[])
    c['boundary_clearance_training']=dict(schema='parking_boundary_clearance_v1',target_ids=['angled_01'],
        soft_margin_m=.12,penalty_rate=-.25)
    # Side boundary is 5cm from the body, so forward motion is parallel to it.
    start=dict(stage=1,bay_index=0,state=dict(x=0.,y=10.-c['vehicle']['width']/2-.05,
        yaw=0.,speed=0.,steer=0.,gear=1))
    return c,start


def test_inside_clearance_band_costs_reward_without_ending_the_attempt(config):
    c,start=configured(config);e=GeneralizationParkingEnv(c)
    try:
        e.reset(seed=1,options=start)
        assert not e.drivable.covers(footprint(e.state,e.c))
        assert e.drivable.covers(footprint(e.state,e.c),margin=0.)
        x=e.state.x
        for _ in range(4):
            _,_,term,trunc,info=e.step(np.array([0.,.4],np.float32))
            assert not term and not trunc and info['reason']=='running'
            assert info['reward_terms']['boundary_clearance']<0
            assert info['boundary_clearance_m']==pytest.approx(.05)
            assert not e._outside()
        assert e.state.x>x
        assert info['boundary_near_seconds']>0
    finally:e.close()


def test_swept_check_still_stops_before_actual_boundary_exit(config):
    c,start=configured(config);start['state'].update(x=10.-c['vehicle']['front']-.005,y=0.,speed=.5)
    e=GeneralizationParkingEnv(c)
    try:
        e.reset(seed=1,options=start)
        _,_,term,trunc,info=e.step(np.array([0.,1.],np.float32))
        assert term and not trunc and info['reason']=='out_of_bounds'
        assert footprint(e.state,e.c)[:,0].max()<=10.
    finally:e.close()


def test_actual_body_outside_is_not_accepted_as_a_reset(config):
    c,start=configured(config);start['state']['y']+=.06;e=GeneralizationParkingEnv(c)
    try:
        with pytest.raises(ValueError,match='invalid/colliding/outside'):e.reset(options=start)
    finally:e.close()


def test_obstacle_collision_still_ends_the_attempt(config):
    c,start=configured(config);start['state'].update(y=0.,speed=.5)
    c['layout']['obstacles']=[dict(x=3.9,y=0.,yaw=0.,width=1.9,depth=.3)]
    e=GeneralizationParkingEnv(c)
    try:
        e.reset(seed=1,options=start)
        for _ in range(30):
            _,_,term,trunc,info=e.step(np.array([0.,1.],np.float32))
            if term or trunc:break
        assert term and not trunc and info['reason']=='collision'
    finally:e.close()


def test_other_parking_bay_stays_forbidden(config):
    c,start=configured(config);start['state'].update(y=0.,speed=.5)
    c['simulation']['exclude_other_bays']=True
    c['layout']['bays'].append(dict(id='other',x=5.,y=0.,yaw=0.,width=2.,depth=2.,
        polygon=[[4.,-1.],[6.,-1.],[6.,1.],[4.,1.]]))
    e=GeneralizationParkingEnv(c)
    try:
        e.reset(seed=1,options=start)
        for _ in range(30):
            _,_,term,trunc,info=e.step(np.array([0.,1.],np.float32))
            s=e.drivable.shapely
            assert s.Polygon(footprint(e.state,e.c)).disjoint(s.Polygon(c['layout']['bays'][1]['polygon']))
            if term or trunc:break
        assert term and not trunc and info['reason']=='out_of_bounds'
    finally:e.close()


def test_non_target_and_legacy_environment_keep_original_margin(config):
    c,start=configured(config)
    c['layout']['bays'].append(dict(c['layout']['bays'][0],id='other'))
    start['bay_index']=1;e=GeneralizationParkingEnv(c);legacy=ParkingEnv(c)
    try:
        with pytest.raises(ValueError,match='invalid/colliding/outside'):e.reset(options=start)
        start['bay_index']=0
        with pytest.raises(ValueError,match='invalid/colliding/outside'):legacy.reset(options=start)
    finally:e.close();legacy.close()


def test_clearance_cost_scales_with_time_and_proximity():
    rule=dict(soft_margin_m=.12,penalty_rate=-.25)
    assert proximity_cost(.12,1.,rule)==0
    assert proximity_cost(.24,1.,rule)==0
    assert proximity_cost(.06,2.,rule)==pytest.approx(2*proximity_cost(.06,1.,rule))
    assert proximity_cost(.02,1.,rule)<proximity_cost(.06,1.,rule)<0


def test_zero_margin_override_still_detects_holes_in_whole_body(config):
    c,start=configured(config)
    c['layout']['aisle_polygons']=[rectangle(-2.,0.,0.,2.3,2.,6.).tolist(),
        rectangle(2.4,0.,0.,2.,1.7,6.).tolist()]
    bay=dict(polygon=rectangle(20.,0.,0.,2.,2.,3.).tolist());region=DrivableRegion(c,bay)
    from parking_rl.model import State
    body=footprint(State(),c['vehicle'])
    assert not region.covers(body,margin=0.)


@pytest.mark.parametrize('key,value',[('soft_margin_m',0.),('soft_margin_m',float('nan')),
    ('penalty_rate',.25),('target_ids',['missing'])])
def test_invalid_training_rule_rejected(config,key,value):
    c,_=configured(config);c['boundary_clearance_training'][key]=value
    with pytest.raises(ValueError):GeneralizationParkingEnv(c)
