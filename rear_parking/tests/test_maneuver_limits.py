import copy
import hashlib
import json
import math
import numpy as np
import pytest
import yaml
from parking_rl.action_codec import encode
from parking_rl.env import ParkingEnv
from parking_rl.geometry import rotation
from parking_rl.maneuver_limits import ManeuverMonitor,SCHEMA,validate_limits
from parking_rl.maneuver_limit_project import build
from parking_rl.learning import fingerprint


def rule(config=None):
    names=[b['id']for b in config['layout']['bays']] if config else ['target']
    return dict(schema=SCHEMA,bounds_by_target={k:[-2.,2.,-2.,2.]for k in names},
        margin_m=.1,start_margin_m=.2,penalty_grace_s=1.,outside_timeout_s=4.,
        no_progress_s=4.,position_progress_m=.1,angle_progress_rad=math.radians(5.),
        away_tolerance_m=.25,penalty_per_m_s=-1.,termination_penalty=-30.)


def body(x=0.,y=0.):
    return np.array([[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]])+[x,y]


def monitor(**kwargs):
    return ManeuverMonitor(rule(),'target',[0.,0.,0.],body(),kwargs.get('distance',0.),kwargs.get('angle',0.))


def test_target_frame_and_start_envelope_are_translation_rotation_invariant():
    a=monitor();yaw=1.3;offset=np.array([12.,-7.]);turn=rotation(yaw)
    b=ManeuverMonitor(rule(),'target',[*offset,yaw],body()@turn.T+offset,0.,0.)
    x=a.update(body(3.),3.,0.,.5);y=b.update(body(3.)@turn.T+offset,3.,0.,.5)
    assert x.excess_m==pytest.approx(y.excess_m)
    assert x.outside_s==y.outside_s
    c=ManeuverMonitor(rule(),'target',[0.,0.,0.],body(20.),20.,0.)
    assert c.update(body(20.),20.,0.,.5).excess_m==0.


def test_required_forward_motion_inside_workspace_is_not_penalized_or_terminated():
    m=monitor()
    for _ in range(30):
        s=m.update(body(1.5),1.5,0.,.5)
        assert s.excess_m==0. and s.penalty==0. and not s.departure


def test_penalty_grace_and_clock_are_independent_of_decision_interval():
    for dt in [.1,.5,1.]:
        m=monitor();penalty=0.
        for _ in range(round(10/dt)):
            s=m.update(body(3.),3.,0.,dt);penalty+=s.penalty
        assert penalty==pytest.approx(-9.)
        assert s.departure and s.outside_s==pytest.approx(10.)


def test_transient_excursion_and_return_reset_continuous_outside_time():
    m=monitor()
    for _ in range(7):assert not m.update(body(3.),3.,0.,.5).departure
    assert m.update(body(),0.,0.,.5).outside_s==0.
    assert not m.update(body(3.),3.,0.,.5).departure


def test_real_orientation_improvement_defers_termination_but_oscillation_does_not():
    m=monitor(angle=1.)
    for i in range(8):
        assert not m.update(body(3.),3.,1.-.1*(i+1),.5).departure
    for _ in range(7):assert not m.update(body(3.),3.,.2,.5).departure
    assert m.update(body(3.),3.,.2,.5).departure
    m=monitor(distance=2.,angle=.3)
    for i in range(8):s=m.update(body(3.),3.+.02*(i%2),.3+.02*(i%2),.5)
    assert s.departure


def test_invalid_inputs_and_existing_terminal_events_never_add_excursion_failure():
    m=monitor()
    for _ in range(20):
        s=m.update(body(3.),3.,0.,.5,eligible=False)
        assert s.penalty==0. and not s.departure and s.outside_s==0.


def open_config(config):
    c=copy.deepcopy(config);c['simulation'].update(bounds=[-100.,100.,-100.,100.],
        maneuver_drivable=False,horizon=40.,dt=.5,command_speed_cap_mps=.5)
    c.get('observation',{}).pop('drivable_rays',None)
    c['layout']['obstacles']=[]
    c['layout']['bays']=[dict(id='target',x=0.,y=0.,yaw=0.,width=100.,depth=100.)]
    c['training_maneuver_limits']=rule(c)
    c['training_maneuver_limits']['start_margin_m']=1.5
    return c


def test_real_gym_ends_runaway_and_reset_clears_monitor_without_forcing_actions(config):
    c=open_config(config);env=ParkingEnv(c)
    options=dict(stage=3,bay_index=0,state=dict(x=6.,y=0.,yaw=0.,speed=0.,steer=0.,gear=1))
    try:
        env.reset(seed=4,options=options)
        for _ in range(80):
            _,reward,term,trunc,info=env.step(encode(c,[0.,1.]))
            if term or trunc:break
        assert term and not trunc and info['reason']=='maneuver_departure'
        assert info['reward_terms']['maneuver_departure']==-30.
        assert info['reward_terms']['out_of_bounds']==0.
        assert info['state']['speed']>0. and env.last_action[1]>0.
        assert reward==pytest.approx(sum(info['reward_terms'].values()))
        env.reset(seed=4,options=options)
        assert env.maneuver_monitor.outside_s==0.
        assert env.maneuver_monitor.no_progress_s==0.
    finally:env.close()


def test_success_and_unchanged_trajectory_are_preserved(config):
    c=open_config(config)
    c['training_maneuver_limits']['bounds_by_target']['target']=[-100.,100.,-100.,100.]
    old=copy.deepcopy(c);old.pop('training_maneuver_limits');a=ParkingEnv(c);b=ParkingEnv(old)
    options=dict(stage=3,bay_index=0,state=dict(x=6.,y=0.,yaw=0.,speed=0.,steer=0.,gear=1))
    try:
        a.reset(seed=8,options=options);b.reset(seed=8,options=options)
        for command in [[0.,-.5]]*6+[[.3,.2]]*6+[[0.,0.]]*4:
            x=a.step(encode(c,command));y=b.step(encode(old,command))
            np.testing.assert_array_equal(x[0],y[0]);assert x[1:4]==y[1:4]
            assert x[4]['state']==y[4]['state']
        options['state'].update(x=float(a.goal[0]),gear=-1)
        a.reset(options=options)
        for _ in range(3):
            _,_,term,_,info=a.step(encode(c,[0.,0.]))
            if term:break
        assert term and info['reason']=='success'
        assert info['reward_terms']['maneuver_departure']==0.
    finally:a.close();b.close()


@pytest.mark.parametrize('key,value', [('outside_timeout_s',0.),('penalty_grace_s',4.),
    ('termination_penalty',1.),('position_progress_m',float('nan'))])
def test_invalid_rules_are_rejected_before_training(config,key,value):
    config['training_maneuver_limits']=rule(config)
    config['training_maneuver_limits'][key]=value
    with pytest.raises(ValueError,match='maneuver|Maneuver'):validate_limits(config)


def test_workspace_fit_uses_only_train_and_keeps_vehicle_and_action_contract(config,tmp_path):
    c=copy.deepcopy(config);prototype=copy.deepcopy(c['layout']['bays'][0])
    c['layout']['bays']=[dict(prototype,id='ordinary'),dict(prototype,id='parallel',parking_style='parallel'),
                       dict(prototype,id='fallback')]
    source=tmp_path/'config.yaml';source.write_text(yaml.safe_dump(c))
    data=tmp_path/'data';data.mkdir()
    obs=np.zeros((2,9),np.float32);obs[:,0]=[-2./12,-3./12];obs[:,3]=1.
    np.savez_compressed(data/'train.npz',observations=obs,episode_ids=[3,7])
    episodes=[dict(id=i,split='train',npz_episode_id=eid,accepted=True,
                   result=dict(reason='success',line_crossings=0,target_id=target))
              for i,(eid,target)in enumerate([(3,'ordinary'),(7,'parallel')])]
    # No dev.npz exists: fitting must not read it or inspect validation poses.
    episodes.append(dict(id=9,split='dev',accepted=False,result={'target_id':'unknown'}))
    (data/'dataset.json').write_text(json.dumps(dict(preprocessing=fingerprint(c),episodes=episodes,
        splits={'train':{'sha256':hashlib.sha256((data/'train.npz').read_bytes()).hexdigest()}})))
    fitted=build(source,[data],tmp_path/'project')
    assert fingerprint(fitted)==fingerprint(c)
    assert fitted['vehicle']==c['vehicle'] and fitted['layout']==c['layout']
    assert fitted['maneuver_limits_provenance']['train_episodes']==2
    assert fitted['maneuver_limits_provenance']['bounds_sources']['fallback']=='ordinary_train_fallback'
    assert fitted['training_maneuver_limits']['termination_penalty']==c['reward']['out_of_bounds']
