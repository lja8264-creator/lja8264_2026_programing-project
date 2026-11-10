import csv
import json
import os
from pathlib import Path
import numpy as np
import pytest
import yaml
from parking_rl.env import ParkingEnv
from parking_rl.live_view import LineTail,TrainingReplay,wait_for_run,learner_status


def recorded_run(config,tmp_path,full_pose=False):
    config['simulation']['horizon']=.3
    (tmp_path/'initial').mkdir();(tmp_path/'initial/config.yaml').write_text(yaml.safe_dump(config))
    env=ParkingEnv(config);env.reset(seed=123);start=env.initial_state
    (tmp_path/'start_states.jsonl').write_text(json.dumps(dict(step=1,target_id=env.bay['id'],state=start,start_kind='curriculum'))+'\n')
    with (tmp_path/'reward_terms.csv').open('w') as stream:
        fields=['step','action_steer','action_speed','actual_speed','actual_steer','actual_gear','reason']
        if full_pose:fields+=['actual_x','actual_y','actual_yaw','elapsed','gear_switches','line_contact_seconds','line_crossings','line_hit_ids']
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for i in range(3):
            _,_,_,_,info=env.step([.2,-.5]);s=env.state
            row=dict(step=i+1,action_steer=.2,action_speed=-.5,actual_speed=s.speed,
                     actual_steer=s.steer,actual_gear=s.gear,reason=info['reason'])
            if full_pose:row.update(actual_x=s.x,actual_y=s.y,actual_yaw=s.yaw,
                **{key:info[key] for key in ('elapsed','gear_switches','line_contact_seconds','line_crossings')},line_hit_ids=json.dumps(info['line_hit_ids']))
            writer.writerow(row)
    env.close();return tmp_path


def test_only_complete_log_lines_are_consumed(tmp_path):
    path=tmp_path/'data';path.write_text('first\npartial');tail=LineTail(path)
    try:
        assert tail.read()==['first\n']
        with path.open('a') as f:f.write(' rest\n')
        assert tail.read()==['partial rest\n']
    finally:tail.close()


def test_actual_commands_reconstruct_state_and_slow_replay(config,tmp_path):
    run=recorded_run(config,tmp_path);r=TrainingReplay(run)
    try:
        r.poll();assert r.follow() and r.cursor==3
        assert r.max_verified_error<1e-8
        pose=r.env.state.pose().copy()
        assert r.capture_slow_replay()
        for _ in range(3):r.advance_slow()
        assert np.allclose(pose,r.env.state.pose())
    finally:r.close()


def test_mismatched_state_is_not_presented_as_training(config,tmp_path):
    run=recorded_run(config,tmp_path);r=TrainingReplay(run)
    try:
        r.poll();r.rows[0]['actual_speed']='10'
        with pytest.raises(ValueError,match='mismatch'):r.follow()
    finally:r.close()


def test_auto_view_waits_for_complete_initial_bundle(tmp_path,monkeypatch):
    root=tmp_path/'auto';root.mkdir();run=root/'round_001'
    (root/'auto_status.json').write_text('{"phase":"validating_baseline"}')
    def initialize(_):
        (run/'initial').mkdir(parents=True)
        (run/'initial/metadata.json').write_text('{}')
        (root/'latest_run.json').write_text(json.dumps({'run':str(run)}))
    monkeypatch.setattr('parking_rl.live_view.time.sleep',initialize)
    assert wait_for_run(root,1.)==run


def test_auto_view_does_not_wait_for_stopped_controller(tmp_path):
    (tmp_path/'auto_status.json').write_text('{"phase":"stopped"}')
    with pytest.raises(RuntimeError,match='stopped'):wait_for_run(tmp_path,1.)


def test_view_waits_even_before_any_launcher_files_exist(tmp_path,monkeypatch):
    run=tmp_path/'round_001'
    def initialize(_):
        (run/'initial').mkdir(parents=True)
        (run/'initial/metadata.json').write_text('{}')
        (tmp_path/'latest_run.json').write_text(json.dumps(dict(run=str(run))))
    monkeypatch.setattr('parking_rl.live_view.time.sleep',initialize)
    assert wait_for_run(tmp_path,1.)==run


@pytest.mark.parametrize('phase,training,label',[
    ('training',True,'TRAINING - round 2'),('validating',False,'VALIDATING'),
    ('needs_review',False,'no validation improvement'),('stopped',False,'stop requested'),
    ('failed',False,'controller error')])
def test_view_labels_actual_controller_phase(tmp_path,phase,training,label):
    (tmp_path/'auto_status.json').write_text(json.dumps(dict(phase=phase,pid=os.getpid(),active_round=2)))
    state=learner_status(tmp_path,tmp_path/'round_002')
    assert state['training'] is training and label in state['label']


def test_dead_controller_never_displayed_as_training(tmp_path):
    (tmp_path/'auto_status.json').write_text(json.dumps(dict(phase='training',pid=999999999)))
    state=learner_status(tmp_path,tmp_path/'round_002')
    assert state['training'] is False and state['phase']=='process_exited'


def test_parallel_validation_reports_completed_cases(tmp_path):
    (tmp_path/'auto_status.json').write_text(json.dumps(dict(phase='validating',pid=os.getpid(),active_round=2)))
    (tmp_path/'evaluation_progress.json').write_text(json.dumps(dict(completed=17,total=100,workers=4)))
    state=learner_status(tmp_path,tmp_path/'round_002')
    assert state['training'] is False and '17/100' in state['label'] and '4 workers' in state['label']


def test_latest_full_state_display_and_independent_dynamics_check(config,tmp_path,monkeypatch):
    run=recorded_run(config,tmp_path,full_pose=True);fast=TrainingReplay(run);checked=TrainingReplay(run)
    try:
        fast.poll();checked.poll();assert checked.follow()
        def no_simulation(_):raise AssertionError('Latest-state display should not replay old physics')
        monkeypatch.setattr(fast,'step_row',no_simulation)
        assert fast.follow(logged_state=True) and fast.logged_state_mode
        assert np.array_equal(fast.env.state.pose(),checked.env.state.pose())
        assert fast.env.state.speed==checked.env.state.speed and fast.cursor==checked.cursor
        assert checked.max_verified_error<1e-8
    finally:fast.close();checked.close()
