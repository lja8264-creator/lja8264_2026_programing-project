import copy
import csv
import json
from collections import Counter
import numpy as np
import pytest
from parking_rl.auto_train import apply_profile
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.env import ParkingEnv
from parking_rl.learning import train


def rehearsal_config(config,tmp_path):
    c=copy.deepcopy(config);bay=c['layout']['bays'][0]
    c['layout']['bays']=[dict(copy.deepcopy(bay),id=name,parking_style=style)
        for name,style in [('parallel_a','parallel'),('ordinary_a','rviz_rear'),('ordinary_b','rviz_rear')]]
    c['layout']['obstacles']=[];c['simulation'].update(bounds=[-100.,100.,-100.,100.],aisle_start={})
    starts=[dict(stage=3,bay_index=i,start_kind='before',state=dict(x=6.,y=0.,yaw=0.,speed=0.,steer=0.,gear=1))for i in range(3)]
    primary=tmp_path/'primary.json';primary.write_text(json.dumps({'starts':starts[:1]}))
    replay=tmp_path/'ordinary.json';replay.write_text(json.dumps({'starts':starts[1:]}))
    c['training_rehearsal']={'start_bank':str(replay),'target_ids':['ordinary_a','ordinary_b']}
    c['direct_ppo']={'training_starts':starts,'balanced_scenarios':True}
    profile={'name':'focus','target_ids':['parallel_a'],'start_bank':str(primary)}
    apply_profile(c,profile)
    return c,profile,starts


def test_rehearsal_is_training_data_while_validation_targets_stay_focused(config,tmp_path):
    c,profile,starts=rehearsal_config(config,tmp_path)
    assert profile['target_ids']==['parallel_a']
    assert set(c['direct_ppo']['target_ids'])=={'parallel_a','ordinary_a','ordinary_b'}
    assert len(c['direct_ppo']['training_starts'])==3
    assert c['direct_ppo']['training_starts']==starts


def test_eight_workers_split_evenly_and_cover_all_pool_targets(config,tmp_path):
    c,_,_=rehearsal_config(config,tmp_path);roles=[];seen={}
    for i in range(8):
        env=DirectParkingEnv(c);env.set_worker_index(i,8);targets=set()
        try:
            for j in range(6):
                _,info=env.reset(seed=93 if j==0 else None);targets.add(info['target_id'])
                assert info['training_pool']==('parallel_focus'if i<4 else'ordinary_parking')
            roles.append(info['training_pool']);seen[i]=targets
        finally:env.close()
    assert Counter(roles)=={'parallel_focus':4,'ordinary_parking':4}
    assert all(seen[i]=={'parallel_a'}for i in range(4))
    assert all(seen[i]=={'ordinary_a','ordinary_b'}for i in range(4,8))


def test_single_worker_alternates_focus_and_ordinary_episodes(config,tmp_path):
    c,_,_=rehearsal_config(config,tmp_path);env=DirectParkingEnv(c);env.set_worker_index(0,1)
    try:
        roles=[]
        for i in range(8):roles.append(env.reset(seed=1 if i==0 else None)[1]['training_pool'])
        assert roles==['parallel_focus','ordinary_parking']*4
    finally:env.close()


def test_short_rounds_rotate_starting_bays_instead_of_repeating_a_small_subset(config,tmp_path):
    c,_,_=rehearsal_config(config,tmp_path);prototype=copy.deepcopy(c['layout']['bays'][1])
    names=['ordinary_'+str(i)for i in range(17)]
    c['layout']['bays']=c['layout']['bays'][:1]+[dict(copy.deepcopy(prototype),id=name)for name in names]
    template=copy.deepcopy(c['direct_ppo']['training_starts'][0])
    c['direct_ppo']['training_starts']=[dict(copy.deepcopy(template),bay_index=i)for i in range(18)]
    c['direct_ppo']['scenario_worker_pools'][1]['target_ids']=names
    seen=set()
    for offset in range(5):
        c['direct_ppo']['scenario_round_offset']=offset
        for i in range(4,8):
            env=DirectParkingEnv(c);env.set_worker_index(i,8)
            try:seen.add(env.reset(seed=3)[1]['target_id'])
            finally:env.close()
    assert seen==set(names)


def test_explicit_validation_start_ignores_worker_role_and_keeps_physics(config,tmp_path):
    c,_,starts=rehearsal_config(config,tmp_path);env=DirectParkingEnv(c);ordinary=ParkingEnv(c);env.set_worker_index(7,8)
    try:
        x,info=env.reset(seed=5,options=starts[0]);y,_=ordinary.reset(seed=5,options=starts[0])
        assert info['target_id']=='parallel_a'and info['training_pool']=='validation'
        np.testing.assert_array_equal(x,y)
        a=env.step([0.,-.2]);b=ordinary.step([0.,-.2])
        np.testing.assert_array_equal(a[0],b[0]);assert a[1:4]==b[1:4]and a[4]['state']==b[4]['state']
    finally:env.close();ordinary.close()


def test_final_mixed_profile_does_not_duplicate_ordinary_starts(config,tmp_path):
    c,_,starts=rehearsal_config(config,tmp_path);bank=tmp_path/'mixed.json';bank.write_text(json.dumps({'starts':starts}))
    profile={'target_ids':['parallel_a','ordinary_a','ordinary_b'],'start_bank':str(bank)}
    apply_profile(c,profile)
    assert len(c['direct_ppo']['training_starts'])==3
    assert c['direct_ppo']['scenario_worker_pools'][0]['target_ids']==['parallel_a']


def test_wrong_rehearsal_target_set_is_rejected(config,tmp_path):
    c,profile,_=rehearsal_config(config,tmp_path);c['training_rehearsal']['target_ids']=['ordinary_a']
    with pytest.raises(ValueError,match='does not match'):apply_profile(c,profile)


def test_real_ppo_rollout_records_ordinary_and_parallel_steps(config,tmp_path):
    c,_,_=rehearsal_config(config,tmp_path)
    c['training'].update(num_envs=2,n_steps=16,batch_size=16,n_epochs=1,eval_every=1000,
        checkpoint_every=1000,stop_file=str(tmp_path/'STOP'))
    c['simulation']['horizon']=.5
    result=train(c,tmp_path/'run',32,'rear_parking/configs/validation.json',env_factory=DirectParkingEnv)
    assert result['environment_steps']==32
    roles=Counter()
    for folder in [tmp_path/'run',tmp_path/'run/workers/env_001']:
        rows=list(csv.DictReader((folder/'reward_terms.csv').open()))
        roles.update(row['training_pool']for row in rows)
    assert roles=={'parallel_focus':16,'ordinary_parking':16}
