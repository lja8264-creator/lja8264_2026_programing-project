import copy
import json
from pathlib import Path
import numpy as np
import pytest
from parking_rl.direct_ppo import DirectParkingEnv, build
from parking_rl.env import ParkingEnv, load_config
from parking_rl.learning import fingerprint, train


@pytest.fixture(scope='module')
def experiment(tmp_path_factory):
    root=tmp_path_factory.mktemp('direct_ppo')
    config=build('rear_parking/reports/ppo_direct_v1_snapshot.json',root/'config',count=12)
    return config,root


def test_contract_and_reward_unchanged_and_splits_independent(experiment):
    c,root=experiment;old=load_config(Path(c['direct_ppo']['source_bundle'])/'config.yaml')
    assert fingerprint(c)==fingerprint(old)
    assert len(fingerprint(c)['names'])==45
    assert c['vehicle']==old['vehicle'] and c['reward']==old['reward']
    assert c['direct_ppo']['live_deployment_accepted'] is False
    starts=c['direct_ppo']['training_starts']
    validation=json.loads((root/'config/validation.json').read_text())['cases']
    held=json.loads((root/'config/held_out.json').read_text())['cases']
    def states(rows):return {json.dumps(r['state'],sort_keys=True) for r in rows}
    assert not states(starts)&states([r['options'] for r in validation+held])
    assert not states([r['options'] for r in validation])&states([r['options'] for r in held])
    assert validation[0]['options']['start_kind']=='measured_direct_ppo'


def test_reset_seed_sequence_reproducible_without_repeating_every_episode(experiment):
    c,_=experiment;a=DirectParkingEnv(c);b=DirectParkingEnv(c)
    try:
        left=[];right=[]
        for i in range(8):
            a.reset(seed=93 if i==0 else None);b.reset(seed=93 if i==0 else None)
            left.append(a.initial_state);right.append(b.initial_state)
            assert a.start_kind==b.start_kind=='direct_ppo'
        assert left==right
        assert len({json.dumps(s,sort_keys=True) for s in left})>1
    finally:a.close();b.close()


def test_explicit_evaluation_start_and_ordinary_actuator_are_preserved(experiment):
    c,_=experiment;a=DirectParkingEnv(c);b=ParkingEnv(c)
    options=c['direct_ppo']['training_starts'][0]
    try:
        x,_=a.reset(seed=83,options=options);y,_=b.reset(seed=83,options=options)
        np.testing.assert_array_equal(x,y)
        for action in [[.5,-.3],[-.5,.3],[0.,0.]]:
            ra=a.step(np.array(action,np.float32));rb=b.step(np.array(action,np.float32))
            np.testing.assert_array_equal(ra[0],rb[0]);assert ra[1:4]==rb[1:4]
            assert ra[4]['state']==rb[4]['state']
            if ra[2] or ra[3]:break
    finally:a.close();b.close()


def test_gym_contract(experiment):
    from stable_baselines3.common.env_checker import check_env
    env=DirectParkingEnv(experiment[0])
    try:check_env(env,warn=True)
    finally:env.close()


def test_actual_sb3_resume_uses_direct_starts_and_frozen_normalization(experiment,tmp_path):
    c,root=experiment;c=copy.deepcopy(c)
    # Small real optimizer smoke test only; production settings remain untouched.
    c['training'].update(n_steps=32,batch_size=32,n_epochs=1)
    source=Path(c['direct_ppo']['source_bundle'])
    result=train(c,tmp_path/'run',32,root/'config/validation.json',source,env_factory=DirectParkingEnv)
    assert result['environment_steps']==32 and result['total_update_seconds']>0
    rows=[json.loads(line) for line in (tmp_path/'run/start_states.jsonl').read_text().splitlines()]
    assert rows and all(r['start_kind']=='direct_ppo' for r in rows)
    from parking_rl.learning import load_policy
    _,before=load_policy(source,c);_,after=load_policy(tmp_path/'run/final',c)
    try:
        assert before.obs_rms.count==after.obs_rms.count
        np.testing.assert_array_equal(before.obs_rms.mean,after.obs_rms.mean)
    finally:before.close();after.close()


def test_latest_bundle_skips_incomplete_checkpoint(tmp_path):
    from parking_rl.direct_ppo import latest_bundle
    for name,step in [('initial',4),('checkpoint_16',16)]:
        p=tmp_path/name;p.mkdir();(p/'metadata.json').write_text(json.dumps(dict(timesteps=step,normalization=True)))
        (p/'model.zip').touch()
    (tmp_path/'initial/vecnormalize.pkl').touch()
    assert latest_bundle(tmp_path)==tmp_path/'initial'
    (tmp_path/'checkpoint_16/vecnormalize.pkl').touch()
    assert latest_bundle(tmp_path)==tmp_path/'checkpoint_16'


def test_measured_preview_uses_only_real_ppo_actions(experiment,tmp_path,monkeypatch):
    from parking_rl.direct_ppo import preview
    import parking_rl.morai_connector as connector
    monkeypatch.setattr(connector,'connect',lambda *a,**k:pytest.fail('PPO preview must not call a geometric connector'))
    c,root=experiment
    report=preview(root/'config/config.yaml',c['direct_ppo']['source_bundle'],
        'rear_parking/reports/ppo_direct_v1_snapshot.json','angled_04',tmp_path/'preview')
    assert report['commands_sent'] is False and report['path_controller_used'] is False
    trajectory=json.loads(Path(report['trajectory']).read_text())
    assert trajectory['steps'] and all(row['controller']=='ppo' for row in trajectory['steps'])
    assert all(len(row['action'])==2 for row in trajectory['steps'])
