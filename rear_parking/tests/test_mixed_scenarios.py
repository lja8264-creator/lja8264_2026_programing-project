import copy
import csv
import json
from pathlib import Path
from parking_rl.env import load_config
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.parking_curriculum import mixed_case_settings,continuous_settings
from parking_rl.learning import train

PROJECT=Path('rear_parking/configs/ppo_parking_curriculum_v6')


def mixed():return mixed_case_settings(continuous_settings(load_config(PROJECT/'config.yaml')))


def test_mixed_mode_reuses_all_validated_bays_and_three_start_groups():
    c=mixed();assert len(c['auto_training']['profiles'])==1
    assert len(c['direct_ppo']['target_ids'])==21 and len(c['direct_ppo']['training_starts'])==1008
    assert c['auto_training']['max_rounds'] is None and c['auto_training']['resume_strategy']=='latest'
    assert c['auto_training']['steps_per_round']==32768
    e=DirectParkingEnv(c)
    try:
        groups=e.scenario_groups();assert len(groups)==63
        assert len({g[0]['bay_index'] for g in groups[:8]})==8
        assert len({g[0]['start_kind'] for g in groups[:8]})==3
    finally:e.close()


def test_worker_round_robin_covers_every_bay_and_pose_without_losing_seed_reproducibility():
    c=mixed();e=DirectParkingEnv(c);e.set_worker_index(0,8);seen=set()
    try:
        for i in range(63):
            _,info=e.reset(seed=77 if i==0 else None);seen.add((info['target_id'],info['start_kind']))
            assert info['initial_state']['gear']==1 and info['initial_state']['speed']==0.
        assert len(seen)==63
        a,info_a=e.reset(seed=77);b,info_b=e.reset(seed=77)
        assert (a==b).all() and info_a['initial_state']==info_b['initial_state']
    finally:e.close()


def test_parallel_workers_start_in_different_realistic_scenarios(tmp_path):
    c=mixed();c.pop('auto_training');c['simulation']['horizon']=.5
    c['training'].update(num_envs=2,n_steps=8,batch_size=8,n_epochs=1,eval_every=1000,
        checkpoint_every=1000,stop_file=str(tmp_path/'STOP'))
    report=train(c,tmp_path/'run',16,PROJECT/'all_twenty_one/validation.json',PROJECT/'warm_start',env_factory=DirectParkingEnv)
    assert report['environment_steps']==16
    a=json.loads((tmp_path/'run/start_states.jsonl').read_text().splitlines()[0])
    b=json.loads((tmp_path/'run/workers/env_001/start_states.jsonl').read_text().splitlines()[0])
    assert a['target_id']!=b['target_id'] and a['start_kind']!=b['start_kind']


def test_resuming_same_mixed_task_preserves_validation_history():
    c=mixed();c['auto_training'].update(resume_promotion_streak=1,resume_zero_success_rounds=9)
    mixed_case_settings(c,reset_progress=False)
    assert c['auto_training']['resume_promotion_streak']==1 and c['auto_training']['resume_zero_success_rounds']==9
