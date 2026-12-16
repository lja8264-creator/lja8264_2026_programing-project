import copy
import json
from pathlib import Path
import numpy as np
import pytest
import torch
import yaml
from parking_rl.env import ParkingEnv
from parking_rl.learning import TrainingSession,train,evaluate
from parking_rl.generalization_env import GeneralizationParkingEnv
from parking_rl import auto_train
from parking_rl.live_grid import ReplayGrid


class CountingEnv(ParkingEnv):
    def __init__(self,*args,**kwargs):
        self.reset_calls=0
        super().__init__(*args,**kwargs)

    def reset(self,*args,**kwargs):
        self.reset_calls+=1
        return super().reset(*args,**kwargs)


def configured(config,tmp_path,horizon=100.):
    c=copy.deepcopy(config);c['simulation'].update(horizon=horizon,aisle_start={})
    c['training'].update(n_steps=8,batch_size=8,n_epochs=1,num_envs=1,seed=17,
        eval_every=100000,checkpoint_every=100000,curriculum=False)
    path=tmp_path/'validation.json';path.write_text(json.dumps(dict(split='validation',
        cases=[dict(name='probe',seed=88,stage=1,options={})])))
    return c,path


def test_round_boundary_keeps_parking_and_matches_uninterrupted_learning(config,tmp_path):
    c,manifest=configured(config,tmp_path);a=TrainingSession();b=TrainingSession()
    try:
        train(c,tmp_path/'a1',8,manifest,env_factory=CountingEnv,session=a)
        before=a.snapshots();assert a.base.get_attr('reset_calls')==[1]
        evaluation_c=copy.deepcopy(c);evaluation_c['simulation']['horizon']=.2
        with a.evaluation_guard(tmp_path/'eval_guard.json'):
            evaluate(None,evaluation_c,[dict(name='eval',seed=3,stage=1,options={})])
        assert a.snapshots()==before
        train(c,tmp_path/'a2',8,manifest,tmp_path/'a1/final',env_factory=CountingEnv,session=a)
        assert a.base.get_attr('reset_calls')==[1]
        state=json.loads((tmp_path/'a2/round_state.json').read_text())
        assert state['environment_reused'] and state['before']==state['at_training_start']==before
        starts=[json.loads(x) for x in (tmp_path/'a2/start_states.jsonl').read_text().splitlines()]
        assert starts[0]['continued_from_previous_round'] and starts[0]['carried_episode_step']==8
        grid=ReplayGrid(tmp_path/'a2')
        try:
            grid.update();assert grid.snapshot()[0]['ready']
            np.testing.assert_allclose(grid.replays[0].env.state.pose(),a.base.get_attr('state')[0].pose())
        finally:grid.close()
        train(c,tmp_path/'b',16,manifest,env_factory=CountingEnv,session=b)
        assert a.snapshots()==b.snapshots()
        assert all(torch.equal(value,b.model.policy.state_dict()[key]) for key,value in a.model.policy.state_dict().items())
    finally:a.close();b.close()


def test_real_timeout_still_resets_episode(config,tmp_path):
    c,manifest=configured(config,tmp_path,horizon=.3);session=TrainingSession()
    try:
        train(c,tmp_path/'one',8,manifest,env_factory=CountingEnv,session=session)
        assert session.base.get_attr('reset_calls')[0]>=3
    finally:session.close()


def test_dead_rollout_worker_does_not_leave_children_or_break_shutdown(config,tmp_path):
    c,manifest=configured(config,tmp_path)
    c['training'].update(num_envs=2,n_steps=8,batch_size=8)
    session=TrainingSession()
    try:
        train(c,tmp_path/'one',16,manifest,session=session)
        processes=session.base.venv.processes
        processes[0].terminate();processes[0].join(timeout=5.)
        session.close()
        assert session.closed and all(not process.is_alive()for process in processes)
        session.close()
    finally:session.close()


def test_persistent_controller_keeps_model_and_environment_through_evaluations(config,tmp_path,monkeypatch):
    c,manifest=configured(config,tmp_path)
    c['auto_training']=dict(max_rounds=3,steps_per_round=8,preserve_episode_across_rounds=True,
        resume_strategy='latest',rollback_after_bad_rounds=0,promotion_success=.8,
        retention_success=.6,promotion_checks=2,plateau_rounds=10,plateau_action='report',
        profiles=[dict(name='same',aisle_start={},validation=str(manifest))])
    # Real training; separate evaluation is checked by the continuity guard.
    metrics=dict(success_rate=0.,mean_position_error=4.,timeout_rate=1.)
    monkeypatch.setattr(auto_train,'evaluate',lambda *a,**k:dict(aggregate=metrics,stages={'1':metrics}))
    p=tmp_path/'config.yaml';p.write_text(yaml.safe_dump(c));root=tmp_path/'auto'
    auto_train.run_auto(p,root)
    states=[json.loads((root/f'round_{i:03d}/round_state.json').read_text()) for i in (1,2,3)]
    assert len({r['model_object_id'] for r in states})==len({r['environment_object_id'] for r in states})==1
    assert states[0]['after']==states[1]['before']==states[1]['at_training_start']
    assert states[1]['after']==states[2]['before']==states[2]['at_training_start']
    assert all(r['environments_unchanged'] for r in json.loads((root/'evaluation_continuity.json').read_text()))


def test_sampler_changes_wait_until_real_reset(config,tmp_path):
    c,manifest=configured(config,tmp_path);base=ParkingEnv(c)
    try:base.reset(seed=10);anchor=dict(stage=1,bay_index=0,state=base.initial_state,start_kind='anchor')
    finally:base.close()
    c['direct_ppo']=dict(training_starts=[anchor])
    c['generalization_training']=dict(position_jitter_m=.1,yaw_jitter_deg=1.,rehearsal_position_jitter_m=.1)
    env=GeneralizationParkingEnv(c)
    try:
        env.reset(seed=1);before=env.training_snapshot()
        rule=dict(c['generalization_training'],position_jitter_m=.2)
        env.queue_training_reset(dict(generalization_training=rule))
        assert env.training_snapshot()==before and env.config['generalization_training']!=rule
        env.reset();assert env.config['generalization_training']==rule
    finally:env.close()


def test_physical_settings_cannot_change_in_persistent_session(config,tmp_path):
    c,manifest=configured(config,tmp_path);session=TrainingSession()
    try:
        train(c,tmp_path/'one',8,manifest,session=session)
        changed=copy.deepcopy(c);changed['reward']['success']+=1
        with pytest.raises(ValueError,match='physical/reward change'):
            train(changed,tmp_path/'two',8,manifest,tmp_path/'one/final',session=session)
    finally:session.close()


def test_existing_rollback_preserves_active_parking(config,tmp_path):
    from parking_rl.learning import load_policy
    c,manifest=configured(config,tmp_path)
    # Frozen statistics make cached observations compatible with old policies.
    c['training']['vec_normalize']=False
    session=TrainingSession()
    try:
        train(c,tmp_path/'one',8,manifest,session=session)
        before=session.snapshots()
        train(c,tmp_path/'two',8,manifest,tmp_path/'one/initial',session=session)
        check=json.loads((tmp_path/'two/round_state.json').read_text())
        assert check['before']==check['at_training_start']==before
        original,_=load_policy(tmp_path/'one/initial',c);restored,_=load_policy(tmp_path/'two/initial',c)
        assert all(torch.equal(value,restored.policy.state_dict()[key]) for key,value in original.policy.state_dict().items())
        assert json.loads((tmp_path/'two/initial/metadata.json').read_text())['timesteps']==8
        assert (tmp_path/'two/weights_restored.json').exists()
    finally:session.close()


def test_opt_in_learning_rate_backoff_keeps_live_episodes_and_changes_optimizer(config,tmp_path):
    c,manifest=configured(config,tmp_path);c['training']['learning_rate']=3e-5
    c['training']['maneuver_retention']=dict(learning_rate_backoff=dict(minimum=3e-6))
    session=TrainingSession()
    try:
        train(c,tmp_path/'one',8,manifest,env_factory=CountingEnv,session=session)
        before=session.snapshots();changed=copy.deepcopy(c);changed['training']['learning_rate']=1.5e-5
        train(changed,tmp_path/'two',8,manifest,tmp_path/'one/final',env_factory=CountingEnv,session=session)
        state=json.loads((tmp_path/'two/round_state.json').read_text())
        assert state['at_training_start']==before
        assert session.base.get_attr('reset_calls')==[1]
        assert session.model.learning_rate==1.5e-5
        assert all(g['lr']==1.5e-5 for g in session.model.policy.optimizer.param_groups)
        raised=copy.deepcopy(changed);raised['training']['learning_rate']=3e-5
        with pytest.raises(ValueError,match='learning_rate'):
            train(raised,tmp_path/'three',8,manifest,tmp_path/'two/final',env_factory=CountingEnv,session=session)
    finally:session.close()
