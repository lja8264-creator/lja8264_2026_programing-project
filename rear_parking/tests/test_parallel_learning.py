import copy
import csv
import json
from pathlib import Path
import pytest
import numpy as np
from parking_rl.env import load_config
from parking_rl.learning import train,fixed_cases
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.live_view import TrainingReplay
from parking_rl.parallel_evaluation import evaluate_bundle

PROJECT=Path('rear_parking/configs/ppo_parking_curriculum_v6')


def test_parallel_rollouts_count_all_envs_and_keep_each_replay_separate(tmp_path):
    c=load_config(PROJECT/'config.yaml');c.pop('auto_training')
    c['simulation']['horizon']=.5
    c['training'].update(num_envs=2,n_steps=8,batch_size=8,n_epochs=1,eval_every=1000,
        checkpoint_every=16,stop_file=str(tmp_path/'STOP'))
    report=train(c,tmp_path/'first',32,PROJECT/'one_bay_narrow/validation.json',
                 PROJECT/'warm_start',env_factory=DirectParkingEnv)
    assert report['num_envs']==2 and report['environment_steps']==32
    assert report['total_rollout_steps']==16 and report['per_env_action_steps']==[16,16]
    all_steps=[];states=[]
    for worker in (0,1):
        directory=tmp_path/'first' if worker==0 else tmp_path/'first/workers/env_001'
        rows=list(csv.DictReader((directory/'reward_terms.csv').open()))
        starts=[json.loads(line) for line in (directory/'start_states.jsonl').read_text().splitlines()]
        assert len(rows)==16 and len(starts)==16
        assert {int(row['env_id']) for row in rows}=={worker}
        all_steps.extend(int(row['global_step']) for row in rows)
        states.append([row['state'] for row in starts])
        replay=TrainingReplay(tmp_path/'first',env_id=worker)
        try:
            replay.poll();assert replay.follow() and replay.max_verified_error<1e-8
            pose=replay.env.state.pose().copy()
            assert replay.follow(logged_state=True)
            np.testing.assert_array_equal(pose,replay.env.state.pose())
            assert replay.capture_slow_replay()
        finally:replay.close()
    assert sorted(all_steps)==list(range(report['initial_timesteps']+1,report['final_timesteps']+1))
    assert states[0]!=states[1]
    with (tmp_path/'first/episodes.csv.monitor.csv').open() as stream:
        episodes=list(csv.DictReader(line for line in stream if not line.startswith('#')))
    assert len(episodes)==32
    second=train(c,tmp_path/'second',16,PROJECT/'one_bay_narrow/validation.json',
                 tmp_path/'first/final',env_factory=DirectParkingEnv)
    assert second['initial_timesteps']==report['final_timesteps'] and second['environment_steps']==16


@pytest.mark.parametrize('deterministic',[True,False])
def test_parallel_evaluation_matches_serial_case_order_and_exact_metrics(tmp_path,deterministic):
    c=load_config(PROJECT/'config.yaml');c['simulation']['horizon']=1.
    cases=fixed_cases(PROJECT/'one_bay_narrow/validation.json')[:4]
    serial=evaluate_bundle(PROJECT/'warm_start',c,cases,workers=1,deterministic=deterministic)
    parallel=evaluate_bundle(PROJECT/'warm_start',c,cases,workers=2,
        deterministic=deterministic,progress_file=tmp_path/'progress.json')
    for key in serial:assert parallel[key]==serial[key]
    progress=json.loads((tmp_path/'progress.json').read_text())
    assert progress['completed']==progress['total']==4 and progress['workers']==2


def test_parallel_evaluation_errors_are_not_counted_as_success(tmp_path):
    c=load_config(PROJECT/'config.yaml');c['simulation']['horizon']=.5
    cases=copy.deepcopy(fixed_cases(PROJECT/'one_bay_narrow/validation.json')[:2])
    cases[0]['options']['state']['x']=10000.
    with pytest.raises(ValueError,match='invalid/colliding/outside'):
        evaluate_bundle(PROJECT/'warm_start',c,cases,workers=2)
