import csv
import hashlib
import json
from pathlib import Path
import sqlite3
import numpy as np
import pytest
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
from parking_rl.dashboard import DashboardExporter,verify_dashboard
from parking_rl.learning import train


def source_root(tmp_path):
    source=tmp_path/'source';source.mkdir();(source/'controller_config.yaml').write_text('auto_training: {}\n')
    return source


def make_round(source,number,start,rewards,lengths=None,completed=None,evaluation=None):
    path=source/f'round_{number:03d}';(path/'initial').mkdir(parents=True)
    (path/'initial/metadata.json').write_text(json.dumps({'timesteps':start}))
    lengths=lengths or [1]*len(rewards)
    with (path/'episodes.csv.monitor.csv').open('w') as f:
        f.write('#{"t_start":1000.0}\nr,l,t\n')
        writer=csv.writer(f)
        for i,(reward,length) in enumerate(zip(rewards,lengths)):writer.writerow([reward,length,i+1.])
    if completed is not None:
        (path/'benchmark.json').write_text(json.dumps({'environment_steps':completed}))
    if evaluation is not None:
        (path/'auto_validation.json').write_text(json.dumps({'episodes':[{'reward':r} for r in evaluation]}))
    return path


def scalar_data(logdir,source,stream='train'):
    path=logdir/source.name/stream
    accumulator=EventAccumulator(str(path),size_guidance={'scalars':0});accumulator.Reload()
    assert accumulator.Tags()['scalars']==['reward_avg']
    return accumulator.Scalars('reward_avg')


def test_actual_last_50_mean_every_episode_and_only_one_tag(tmp_path):
    source=source_root(tmp_path);make_round(source,1,100,list(range(1,61)),completed=65)
    logs=tmp_path/'dashboard';exporter=DashboardExporter(source,logs)
    try:stats=exporter.scan()
    finally:exporter.close()
    points=scalar_data(logs,source)
    assert len(points)==60 and stats['train']['episodes']==60
    assert [p.step for p in points]==list(range(101,161))
    assert points[0].value==1 and points[48].value==25
    assert points[49].value==25.5 and points[50].value==26.5 and points[-1].value==35.5
    assert not (logs/source.name/'eval').exists()
    report=verify_dashboard(logs)
    assert report['streams']['train']['real_episodes']==60 and report['streams']['train']['source_rewards_verified']


@pytest.mark.parametrize('resumed_model_step',[165,120,200])
def test_resume_actual_steps_gap_and_rollback_audited(tmp_path,resumed_model_step):
    source=source_root(tmp_path)
    make_round(source,1,100,[10,20],lengths=[20,40],completed=65)
    make_round(source,2,resumed_model_step,[30,40],lengths=[3,2],completed=5)
    logs=tmp_path/'dashboard';exporter=DashboardExporter(source,logs)
    try:exporter.scan()
    finally:exporter.close()
    base=max(165,resumed_model_step)
    assert [p.step for p in scalar_data(logs,source)]==[120,160,base+3,base+5]
    with sqlite3.connect(logs/'reward_ledger.sqlite3') as db:
        assert db.execute("SELECT model_step FROM episodes WHERE source_id='round_002/monitor#1'").fetchone()[0]==resumed_model_step+3


def test_partial_line_live_append_and_process_restart_no_duplicates(tmp_path):
    source=source_root(tmp_path);run=make_round(source,1,10,[2])
    path=run/'episodes.csv.monitor.csv';logs=tmp_path/'dashboard'
    exporter=DashboardExporter(source,logs)
    try:
        exporter.scan()
        with path.open('a') as f:f.write('4,2,2.0')
        assert exporter.scan()['train']['points']==1
        with path.open('a') as f:f.write('\n')
        assert exporter.scan()['train']['points']==2
        exporter.scan()
    finally:exporter.close()
    files=list(logs.rglob('events.out.tfevents.*'))
    resumed=DashboardExporter(source,logs)
    try:assert resumed.scan()['train']['episodes']==2
    finally:resumed.close()
    assert list(logs.rglob('events.out.tfevents.*'))==files
    assert [p.step for p in scalar_data(logs,source)]==[11,13]
    with sqlite3.connect(logs/'reward_ledger.sqlite3') as db:assert db.execute('SELECT count(*) FROM episodes').fetchone()[0]==2


def test_evaluation_one_point_per_actual_checkpoint_separate_window(tmp_path):
    source=source_root(tmp_path)
    make_round(source,1,100,[-100],completed=10,evaluation=list(range(1,11)))
    make_round(source,2,110,[-200],completed=10,evaluation=list(range(11,61)))
    logs=tmp_path/'dashboard';exporter=DashboardExporter(source,logs)
    try:stats=exporter.scan()
    finally:exporter.close()
    train_points=scalar_data(logs,source);eval_points=scalar_data(logs,source,'eval')
    assert [p.step for p in train_points]==[101,111]
    assert [p.step for p in eval_points]==[110,120]
    assert [p.value for p in eval_points]==[5.5,35.5]
    assert stats['eval']['episodes']==60 and stats['eval']['points']==2
    assert train_points[-1].value==-150
    assert verify_dashboard(logs)['streams']['eval']['last_50_verified']


def test_duplicate_exporter_and_wrong_source_rejected(tmp_path):
    source=source_root(tmp_path);logs=tmp_path/'dashboard';first=DashboardExporter(source,logs)
    try:
        with pytest.raises(RuntimeError,match='already owns'):DashboardExporter(source,logs)
    finally:first.close()
    other=tmp_path/'other';other.mkdir()
    with pytest.raises(ValueError,match='different source'):DashboardExporter(other,logs)


def test_single_training_run_internal_validation_and_read_only_verifier(tmp_path):
    parent=source_root(tmp_path);source=make_round(parent,1,100,[-10],completed=10)
    results=[dict(timesteps=104,episodes=[{'reward':1},{'reward':2}]),
             dict(timesteps=110,episodes=[{'reward':3},{'reward':4}])]
    (source/'validation.json').write_text(json.dumps(results));logs=tmp_path/'dashboard'
    exporter=DashboardExporter(source,logs)
    try:
        exporter.scan()
        report=verify_dashboard(logs)  # verification does not claim the exporter lock
        assert report['streams']['eval']['real_episodes']==4
    finally:exporter.close()
    assert [p.step for p in scalar_data(logs,source,'eval')]==[104,110]


def test_changed_source_cannot_silently_overwrite_points(tmp_path):
    source=source_root(tmp_path);run=make_round(source,1,0,[2],completed=1);logs=tmp_path/'dashboard'
    exporter=DashboardExporter(source,logs)
    try:exporter.scan()
    finally:exporter.close()
    path=run/'episodes.csv.monitor.csv';path.write_text(path.read_text().replace('2,1,','3,1,'))
    restarted=DashboardExporter(source,logs)
    try:
        with pytest.raises(ValueError,match='episode changed'):restarted.scan()
    finally:restarted.close()
    assert scalar_data(logs,source)[0].value==2


def test_real_ppo_monitor_export_does_not_change_model_or_configuration(config,tmp_path):
    config['simulation']['horizon']=.2
    config['training'].update(n_steps=16,batch_size=8,n_epochs=1,eval_every=100,checkpoint_every=16,curriculum=False)
    validation=tmp_path/'validation.json';validation.write_text('{"split":"validation","cases":[]}')
    source=tmp_path/'real_train';train(config,source,32,validation)
    model=source/'final/model.zip';saved_config=source/'final/config.yaml'
    before=[hashlib.sha256(p.read_bytes()).hexdigest() for p in (model,saved_config)]
    with (source/'episodes.csv.monitor.csv').open() as f:
        next(f);rows=list(csv.DictReader(f))
    logs=tmp_path/'dashboard';exporter=DashboardExporter(source,logs)
    try:exporter.scan()
    finally:exporter.close()
    points=scalar_data(logs,source)
    expected=[np.mean([float(row['r']) for row in rows[max(0,i-49):i+1]]) for i in range(len(rows))]
    assert len(points)==len(rows)==16
    assert np.allclose([point.value for point in points],expected,atol=1e-5)
    assert [point.step for point in points]==np.cumsum([int(row['l']) for row in rows]).tolist()
    assert before==[hashlib.sha256(p.read_bytes()).hexdigest() for p in (model,saved_config)]
