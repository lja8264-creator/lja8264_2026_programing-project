import copy
import json
from pathlib import Path
import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env
from parking_rl.env import ParkingEnv,load_config
from parking_rl.direct_ppo import DirectParkingEnv
from parking_rl.learning import load_policy,train
from parking_rl.live_view import TrainingReplay

ROOT=Path('rear_parking/configs/ppo_forward_entry_v3')


def entry_config(config):
    c=copy.deepcopy(config)
    c.setdefault('observation',{})['forward_entry']=True
    c['simulation']['forward_entry']=dict(xy=[5.,5.],yaw=0.,inside_m=1.,progress_reward=5.,violation_penalty=-30.)
    c['simulation']['bounds']=[-30.,30.,-30.,30.]
    return c


def start(env):
    return env.reset(seed=3,options=dict(stage=1,bay_index=0,state=dict(x=5.,y=5.,yaw=0.,gear=1)))


def test_reverse_before_entry_fails_without_moving_or_shifting(config):
    e=ParkingEnv(entry_config(config))
    try:
        obs,_=start(e);initial=e.state.to_dict()
        assert obs.shape==(33,) and obs[-4]==1.
        _,reward,term,trunc,info=e.step([0.,-1.])
        assert term and not trunc and reward==-30.
        assert info['reason']=='forward_entry_violation' and not info['entry_complete']
        assert e.state.to_dict()==initial and e.actuator.switches==0
    finally:e.close()


def test_forward_gate_requires_real_motion_then_allows_reverse(config):
    e=ParkingEnv(entry_config(config))
    try:
        start(e)
        for _ in range(100):
            obs,_,term,trunc,info=e.step([0.,.5])
            assert not(term or trunc)
            if info['entry_complete']:break
        assert info['entry_complete'] and info['entry_progress_m']>=1.
        assert obs[-4]==0. and info['maneuver_phase']=='parking'
        for _ in range(80):
            _,_,term,trunc,info=e.step([0.,-.5])
            assert info['reason']!='forward_entry_violation'
            if e.state.gear==-1 and e.state.speed<-.05:break
        assert e.state.gear==-1 and e.state.speed<-.05
    finally:e.close()


def test_reverse_start_and_already_inside_start_are_rejected(config):
    e=ParkingEnv(entry_config(config))
    try:
        for state in [dict(x=5.,y=5.,yaw=0.,gear=-1),dict(x=7.,y=5.,yaw=0.,gear=1),dict(x=5.,y=5.,yaw=3.14,gear=1)]:
            with pytest.raises(ValueError,match='Forward entry'):
                e.reset(options=dict(stage=1,bay_index=0,state=state))
    finally:e.close()


def test_real_entrance_starts_are_inward_in_D_and_splits_are_disjoint():
    c=load_config(ROOT/'config.yaml');e=DirectParkingEnv(c)
    train_rows=c['direct_ppo']['training_starts']
    valid=[r['options'] for r in json.loads((ROOT/'validation.json').read_text())['cases']]
    held=[r['options'] for r in json.loads((ROOT/'held_out.json').read_text())['cases']]
    signatures=lambda rows:{json.dumps(r['state'],sort_keys=True) for r in rows}
    assert not signatures(train_rows)&(signatures(valid)|signatures(held))
    assert not signatures(valid)&signatures(held)
    try:
        for row in train_rows+valid+held:
            obs,info=e.reset(options=row)
            assert obs.shape==(65,) and e.state.gear==1 and e.state.speed==0.
            assert 2.<info['entry_progress_m']<4. and not info['entry_complete']
            assert e.entry_heading_cos()>.99 and not e._outside()
        check_env(e,skip_render_check=True)
    finally:e.close()


def test_migration_preserves_actor_and_old_stats():
    c=load_config(ROOT/'config.yaml');source=Path(c['direct_ppo']['source_bundle'])
    old_c=load_config(source/'config.yaml')
    old,on=load_policy(source,old_c);new,nn=load_policy(ROOT/'warm_start',c)
    try:
        raw=np.random.default_rng(4).uniform(-1.,1.,(10,65)).astype('float32')
        a=old.predict(on.normalize_obs(raw[:,:61]),deterministic=True)[0]
        b=new.predict(nn.normalize_obs(raw),deterministic=True)[0]
        np.testing.assert_allclose(a,b,atol=1e-6)
        np.testing.assert_array_equal(on.obs_rms.mean,nn.obs_rms.mean[:61])
        assert not nn.training
        with pytest.raises(ValueError):load_policy(source,c)
    finally:on.close();nn.close()


def test_entry_training_logs_replay_with_exact_dynamics(tmp_path):
    c=load_config(ROOT/'config.yaml')
    c['training'].update(n_steps=16,batch_size=8,n_epochs=1,eval_every=1000,checkpoint_every=1000,stop_file=str(tmp_path/'STOP'))
    c['simulation']['horizon']=1.
    result=train(c,tmp_path/'run',16,ROOT/'validation.json',ROOT/'warm_start',env_factory=DirectParkingEnv)
    assert result['environment_steps']==16
    checked=TrainingReplay(tmp_path/'run');latest=TrainingReplay(tmp_path/'run')
    try:
        checked.poll();latest.poll()
        assert checked.follow() and checked.max_verified_error<1e-8
        assert latest.follow(logged_state=True)
        np.testing.assert_array_equal(checked.env.state.pose(),latest.env.state.pose())
        assert checked.env.entry_complete==latest.env.entry_complete
    finally:checked.close();latest.close()
