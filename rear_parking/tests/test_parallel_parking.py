import copy
import csv
import json
from pathlib import Path
import numpy as np
from parking_rl.env import load_config,ParkingEnv
from parking_rl.geometry import rotation
from parking_rl.aisle_starts import valid_aisle_start,valid_start_distance
from parking_rl.learning import train,load_policy,fingerprint
from parking_rl.live_view import TrainingReplay
from parking_rl.parallel_parking import ParallelReference

ROOT=Path(__file__).resolve().parents[1]


def config():return load_config(ROOT/'configs/auto_mixed_parallel.yaml')


def test_parallel_layouts_are_explicit_examples_with_real_collision_shapes():
    c=config();e=ParkingEnv(c)
    assert c['layout']['morai_connectable'] is False
    assert len(c['layout']['synthetic_regions'])==3
    try:
        for index in (11,12,13):
            _,info=e.reset(seed=700+index,options=dict(stage=3,bay_index=index,start_mode='aisle'))
            assert info['parking_style']=='parallel' and len(e.obstacles)==3
            assert valid_aisle_start(e.state,c) and valid_start_distance(e.state,e.bay,c)
            assert not e._collision() and not e._outside()
            front=e.obstacle_items[0];e.state.x=front['x'];e.state.y=front['y'];e.state.yaw=front['yaw']
            assert e._collision()
    finally:e.close()


def test_episode_bounds_restore_and_far_synthetic_cars_do_not_appear_in_rviz():
    c=config();e=ParkingEnv(c)
    try:
        e.reset(seed=10,options=dict(bay_index=11,start_mode='aisle'));assert e.sim['bounds']!=e.base_bounds
        e.reset(seed=11,options=dict(bay_index=5,start_mode='aisle'))
        assert e.sim['bounds']==e.base_bounds and e.obstacles==[]
        assert e.info('running',{})['parking_style']=='rviz_rear'
        assert fingerprint(c)==fingerprint(load_config(ROOT/'configs/auto_parking_longer_distance.yaml'))
    finally:e.close()


def test_rotating_and_translating_layout_preserves_numeric_observations_and_dynamics():
    c=config();envs=[ParkingEnv(c),ParkingEnv(c)];observations=[]
    try:
        for e,index in zip(envs,(11,12)):
            bay=c['layout']['bays'][index];xy=np.array([bay['x'],bay['y']])+rotation(bay['yaw'])@np.array([8.5,2.8])
            state=dict(x=float(xy[0]),y=float(xy[1]),yaw=bay['yaw'],speed=0.,steer=0.,gear=-1)
            observations.append(e.reset(seed=0,options=dict(stage=3,bay_index=index,state=state,start_kind='aisle'))[0])
        assert np.allclose(*observations,atol=1e-6)
        for _ in range(6):
            a=envs[0].step([-.3,-.2]);b=envs[1].step([-.3,-.2])
            assert np.allclose(a[0],b[0],atol=1e-6) and abs(a[1]-b[1])<1e-6
    finally:
        for e in envs:e.close()


def test_weighted_training_samples_both_styles_and_all_parallel_places():
    c=config();e=ParkingEnv(c);counts={'parallel':0,'rviz_rear':0};places=set()
    try:
        for seed in range(60):
            _,info=e.reset(seed=seed);counts[info['parking_style']]+=1;places.add(info['target_id'])
        assert 15<=counts['parallel']<=45 and counts['rviz_rear']>0
        assert {'parallel_right_01','parallel_rotated_02','parallel_left_03'}<=places
    finally:e.close()


def test_parallel_reference_uses_reverse_forward_and_stops_inside_without_contact():
    c=config();e=ParkingEnv(c)
    try:
        for index,variation in ((11,0),(12,0),(13,1)):
            obs,_=e.reset(seed=19800000+index*100+variation,options=dict(stage=3,bay_index=index,start_mode='aisle'))
            teacher=ParallelReference(e.c)
            for _ in range(164):
                action,_=teacher.predict(obs);obs,_,term,trunc,info=e.step(action)
                if term or trunc:break
            assert info['reason']=='success' and info['line_crossings']==0 and info['gear_switches']>=2
            assert e.state.gear==-1 and e.success_geometry()
    finally:e.close()


def test_mixed_training_logs_replay_and_frozen_normalization(tmp_path):
    c=config();c['simulation']['horizon']=.5
    c['training'].update(n_steps=8,batch_size=8,n_epochs=1,eval_every=100000,checkpoint_every=100000,
                         freeze_obs_normalization=False)
    validation=ROOT/'configs/validation_mixed_parallel.json';first=tmp_path/'first';second=tmp_path/'second'
    train(c,first,16,validation)
    starts=[json.loads(x) for x in (first/'start_states.jsonl').read_text().splitlines()]
    assert {x['parking_style'] for x in starts}=={'parallel','rviz_rear'}
    replay=TrainingReplay(first)
    try:replay.poll();assert replay.follow() and replay.max_verified_error<1e-6
    finally:replay.close()
    model,before=load_policy(first/'final',c);mean=before.obs_rms.mean.copy();count=before.obs_rms.count
    c['training']['freeze_obs_normalization']=True;train(c,second,8,validation,resume=first/'final')
    resumed,after=load_policy(second/'final',c)
    try:
        assert resumed.num_timesteps==24 and after.obs_rms.count==count
        assert np.array_equal(after.obs_rms.mean,mean)
    finally:before.close();after.close()


def test_training_oracle_restart_keeps_phase_at_a_demonstrated_state(tmp_path):
    from parking_rl.parallel_parking import DemonstrationRestart
    c=config();e=ParkingEnv(c);observations=[];phases=[]
    try:
        obs,_=e.reset(seed=19801100,options=dict(stage=3,bay_index=11,start_mode='aisle'))
        teacher=ParallelReference(e.c)
        for _ in range(164):
            observations.append(obs.copy());action,_=teacher.predict(obs);phases.append(teacher.phase)
            obs,_,term,trunc,info=e.step(action)
            if term or trunc:break
        np.savez(tmp_path/'train.npz',observations=np.array(observations),episode_ids=np.zeros(len(observations),np.int64))
        (tmp_path/'dataset.json').write_text(json.dumps(dict(splits=dict(train=dict(episodes=[dict(parking_style='parallel')])))))
        oracle=DemonstrationRestart(tmp_path,e.c);index=len(observations)//2
        restarted,metadata=oracle.restart(observations[index],1.)
        assert metadata['normalized_distance']==0. and restarted.phase==phases[index]
        assert metadata['source_training_sample']==index
    finally:e.close()


def test_manual_mode_selects_only_startable_targets_not_occupied_neighbors(tmp_path,monkeypatch):
    from parking_rl.manual import ManualSession
    monkeypatch.setenv('SDL_VIDEODRIVER','dummy')
    c=config();session=ManualSession(c,3,tmp_path/'manual.json',start_mode='aisle')
    try:
        assert {b['id'] for b in session.config['layout']['bays']}==set(c['simulation']['aisle_start']['target_ids'])
        session.reset();assert session.env.errors()[0]>=9.5
    finally:session.env.close()


def test_parallel_curriculum_starts_are_safe_unfinished_and_not_zero_action_success():
    c=load_config(ROOT/'configs/auto_mixed_parallel_curriculum.yaml');e=ParkingEnv(c)
    try:
        for index in (11,12,13):
            for seed in range(4):
                _,info=e.reset(seed=seed,options=dict(stage=3,bay_index=index))
                assert info['start_kind']=='parallel_curriculum'
                assert .30<=e.errors()[0]<=.75 and not e.success_geometry()
                assert not e._collision() and not e._outside()
                for _ in range(10):
                    _,_,term,trunc,info=e.step([0.,0.])
                    assert info['reason']!='success'
                    if term or trunc:break
        e.reset(seed=0,options=dict(stage=3,bay_index=11,parallel_full_start=True))
        assert e.errors()[0]>=9.5 and e.start_kind=='aisle'
        e.reset(seed=0,options=dict(stage=3,bay_index=5))
        assert e.errors()[0]>=9.5 and e.start_kind=='aisle'
    finally:e.close()


def test_parallel_curriculum_validation_uses_other_full_rollouts_than_training_bank():
    c=load_config(ROOT/'configs/auto_mixed_parallel_curriculum.yaml')
    train_states={json.dumps(row['state'],sort_keys=True) for b in c['layout']['bays']
                  for rows in b.get('curriculum_starts',{}).values() for row in rows}
    e=ParkingEnv(c)
    try:
        for profile in c['auto_training']['profiles']:
            cases=json.loads(Path(profile['validation']).read_text())['cases']
            assert len(cases)==24
            for case in cases:
                assert json.dumps(case['options']['state'],sort_keys=True) not in train_states
                e.reset(seed=case['seed'],options=case['options']|dict(stage=3))
                assert not e._collision() and not e._outside() and not e.success_geometry()
    finally:e.close()
