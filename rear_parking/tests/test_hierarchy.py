import json
import math
from pathlib import Path
import numpy as np
import pytest
pytest.importorskip('shapely')
from parking_rl.hierarchy import HandoffGate,ConnectedController,ApproachEnv,approach_observation
from parking_rl.env import load_config
from parking_rl.geometry import rotation

ROOT=Path(__file__).resolve().parents[1]


def bank():return dict(target_id='test',local_pose=[3.,.1,.02],position_tolerance_m=.04,yaw_tolerance_rad=.013,
    stop_speed_mps=.01,steer_tolerance_rad=.03,stop_hold_s=.5,max_age_s=.5,max_position_sigma_m=.1,max_yaw_sigma_rad=.03)


def observation(b):
    o=np.zeros(61,np.float32);p=np.asarray(b['local_pose']);o[:2]=(-p[:2]@rotation(p[2]))/12
    o[2:4]=[math.sin(-p[2]),math.cos(-p[2])];o[8]=-1;o[25]=1
    return o


def test_gate_requires_stop_settling_validity_uncertainty_and_empirical_pose(config):
    b=bank();g=HandoffGate(b,config['vehicle']);o=observation(b)
    assert not g.update(o,'test',.25)
    assert not g.update(o,'test',.25)
    assert g.update(o,'test',.25)
    for index,value in [(6,.2),(7,.2),(25,0),(26,.2),(27,.2),(28,.2),(0,.9)]:
        g.reset();bad=o.copy();bad[index]=value
        assert not g.update(bad,'test',1.) and g.held==0
    assert not g.update(o,'other',1.)
    o[0]=np.nan;assert not g.update(o,'test',1.)


def test_one_way_controller_switch_and_invalid_input_stops(config):
    class Rear:
        calls=0
        def predict(self,obs):self.calls+=1;return np.array([.1,-.2],np.float32)
    class Approach:
        def predict(self,obs,deterministic):
            assert obs.shape==(65,);return np.array([.2,.1]),None
    b=bank();o=observation(b);rear=Rear();p=ConnectedController(Approach(),rear,b,config['vehicle'])
    p.predict(o,'test',.25);assert p.phase=='approach'
    p.predict(o,'test',.25);assert p.phase=='approach'
    p.predict(o,'test',.25);assert p.phase=='rear' and p.switches==1
    o[0]=.7;p.predict(o,'test',.5);assert p.switches==1 and rear.calls==2
    o[25]=0;np.testing.assert_array_equal(p.predict(o,'test',.5),[0,0]);assert rear.calls==2


def test_approach_wrapper_real_transfer_keeps_rear_frozen_and_episode_continuous():
    from gymnasium.utils.env_checker import check_env
    cfg=load_config(ROOT/'configs/hierarchy_v1/config.yaml')
    cert=ROOT/'reports/hierarchy_v1/certificate/bank.json'
    rear=ROOT/'runs/parking_far_curriculum_ongoing/round_003/final'
    if not cert.exists():pytest.skip('Physical certificate not available')
    e=ApproachEnv(cfg,cert,rear)
    try:
        check_env(e,skip_render_check=True)
        r=json.loads((ROOT/'reports/full_maneuver_v1/probe_front_v3/trajectory.json').read_text())
        o,info=e.reset(seed=r['seed'],options=r['options']);assert o.shape==(65,)
        count=e.rear.norm.obs_rms.count;weights={k:v.clone() for k,v in e.rear.model.policy.state_dict().items()}
        for row in r['steps'][:80]:
            o,reward,t,u,info=e.step(row['action']);assert not(t or u)
        for _ in range(24):
            o,reward,t,u,info=e.step([0,0])
            if t or u:break
        assert t and not u and info['handoff'] and info['is_success'] and info['line_crossings']==0
        assert e.base.steps>80 and e.base.elapsed>40 and e.rear.norm.obs_rms.count==count
        assert all(np.array_equal(v.numpy(),weights[k].numpy()) for k,v in e.rear.model.policy.state_dict().items())
        with pytest.raises(RuntimeError):e.step([0,0])
        e.reset(seed=42);assert not e.finished and not e.switched
    finally:e.close()


def test_approach_training_checkpoint_and_frozen_inference_use_saved_preprocessing(tmp_path):
    import copy
    from parking_rl.hierarchy import train_approach,FrozenApproach,digest
    cfg=load_config(ROOT/'configs/hierarchy_v1/config.yaml');cfg['training'].update(n_steps=8,batch_size=8,n_epochs=1)
    cert=ROOT/'reports/hierarchy_v1/certificate_v3/bank.json';rear=ROOT/'runs/parking_far_curriculum_ongoing/round_003/final'
    if not cert.exists():pytest.skip('Physical certificate not available')
    before=[digest(rear/'model.zip'),digest(rear/'vecnormalize.pkl')]
    train_approach(cfg,cert,rear,tmp_path/'model',steps=8)
    report=json.loads((tmp_path/'model/benchmark.json').read_text());assert report['environment_steps']==8
    model=FrozenApproach(tmp_path/'model',cfg,cert,rear)
    e=ApproachEnv(cfg,cert,rear)
    try:
        obs,_=e.reset(seed=63);count=model.norm.obs_rms.count
        a,_=model.predict(obs);assert a.shape==(2,) and np.isfinite(a).all() and model.norm.obs_rms.count==count
        wrong=copy.deepcopy(cfg);wrong['observation']['control_history']=True
        with pytest.raises(ValueError,match='preprocessing'):FrozenApproach(tmp_path/'model',wrong,cert,rear)
    finally:e.close();model.close()
    assert before==[digest(rear/'model.zip'),digest(rear/'vecnormalize.pkl')]
