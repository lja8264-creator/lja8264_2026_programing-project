"""Historical knowledge transfer keeps coordinate/control and sampling contracts."""
import hashlib
import json
import numpy as np
import pytest
import torch
import yaml
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
from parking_rl.env import ParkingEnv
from parking_rl.learning import TimedPPO, fingerprint, save_bundle, load_policy
from parking_rl.parallel_tracking import canonical_pose
from parking_rl.parallel_transfer import mirrored_reference_observation, quantized_command
from parking_rl.action_codec import decode


@pytest.mark.parametrize('side', [-1, 1])
def test_mirrored_reference_uses_the_same_canonical_pose_without_mutating_input(side):
    obs=np.zeros(48);obs[:9]=[.4,-.2,np.sin(.3),np.cos(.3),.4,.5,.1,.2,1.]
    saved=obs.copy();actual=mirrored_reference_observation(obs,side)
    np.testing.assert_allclose(canonical_pose(actual,1),canonical_pose(obs,side))
    np.testing.assert_array_equal(obs,saved)
    assert actual[7]==side*obs[7] and actual[6]==obs[6] and actual[8]==obs[8]


@pytest.mark.parametrize('sign', [-1, 1])
def test_expert_creep_is_not_silently_rounded_into_actuator_deadband(sign):
    c={'vehicle':{'speed_deadband_mps':.05},'simulation':{'action_encoding':{
        'kind':'categorical_commands_v1','steering':[-1.,0.,1.],
        'speed':[-1.,-.2,-.1,0.,.1,.2,1.]}}}
    action=quantized_command(c,np.array([0.,sign*.05001/.35]),.35)
    physical=decode(c,action)[1]*.35
    assert np.sign(physical)==sign and abs(physical)>.05
    assert decode(c,quantized_command(c,np.zeros(2),.35))[1]==0.


def anchor_model(config,tmp_path,probabilities):
    c=config;c['training']['freeze_obs_normalization']=True
    base=DummyVecEnv([lambda:ParkingEnv(c)]);norm=VecNormalize(base,norm_reward=False);norm.training=False
    model=TimedPPO('MlpPolicy',norm,n_steps=8,batch_size=8,n_epochs=1,seed=72,
                   policy_kwargs={'net_arch':[16,16]})
    observations=np.repeat(base.reset(),16,axis=0);actions=np.zeros((16,2),np.float32)
    dataset=tmp_path/'dataset';dataset.mkdir()
    np.savez_compressed(dataset/'train.npz',observations=observations,actions=actions,sampling_weights=probabilities)
    (dataset/'dataset.json').write_text(json.dumps({'preprocessing':fingerprint(c)}))
    c['training']['demonstration_anchor']={'dataset':str(dataset),'sha256':hashlib.sha256((dataset/'train.npz').read_bytes()).hexdigest(),
        'steps':1,'batch_size':256,'coefficient':1.,'use_sampling_weights':True}
    return c,model,norm


def test_weighted_anchor_is_used_by_real_updates_and_not_embedded_in_checkpoint(config,tmp_path,monkeypatch):
    c,model,norm=anchor_model(config,tmp_path,np.r_[.985,np.full(15,.001)])
    sampled=[];original=torch.multinomial
    def capture(*args,**kwargs):
        result=original(*args,**kwargs);sampled.extend(result.tolist());return result
    monkeypatch.setattr(torch,'multinomial',capture)
    try:
        model.configure_demonstration_anchor(c,norm);model.learn(8)
        assert model._anchor_updates==1 and sampled and np.mean(np.array(sampled)==0)>.9
        assert np.isfinite(model._anchor_loss)
        save_bundle(model,c,tmp_path/'saved',norm)
        restored,check=load_policy(tmp_path/'saved',c)
        try:
            assert not hasattr(restored,'_anchor_sampling_weights')
            assert not hasattr(restored,'_anchor_x')
        finally:check.close()
    finally:norm.close()


@pytest.mark.parametrize('invalid', [np.ones(15),np.r_[-1.,np.ones(15)],np.r_[np.nan,np.ones(15)]])
def test_invalid_sampling_contract_rejected_before_training(config,tmp_path,invalid):
    c,model,norm=anchor_model(config,tmp_path,invalid)
    try:
        with pytest.raises(ValueError,match='sampling weights'):model.configure_demonstration_anchor(c,norm)
    finally:norm.close()


def test_pool_normalization_preserves_relative_events_without_amplifying_new_pool(config,tmp_path,monkeypatch):
    from parking_rl import learning
    c,model,norm=anchor_model(config,tmp_path,np.full(16,1/16))
    path=tmp_path/'dataset/train.npz'
    with np.load(path)as data:arrays={k:data[k].copy()for k in data.files}
    arrays['is_transferred']=np.r_[np.zeros(8,bool),np.ones(8,bool)]
    np.savez_compressed(path,**arrays)
    settings=c['training']['demonstration_anchor'];settings.update(
        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),normalize_event_weights_by_pool=True)
    events=np.r_[np.tile([1.,3.],4),np.tile([10.,30.],4)].astype(np.float32)
    monkeypatch.setattr(learning,'demonstration_weights',lambda *_:events.copy())
    try:
        model.configure_demonstration_anchor(c,norm)
        weights=model._anchor_weights.cpu().numpy()
        np.testing.assert_allclose(weights[:8],weights[8:])
        assert weights[:8].mean()==pytest.approx(1.)
        assert weights[1]/weights[0]==pytest.approx(3.)
        model.learn(8)
        assert model._anchor_updates==1 and np.isfinite(model._anchor_loss)
    finally:norm.close()


def test_pool_normalization_requires_explicit_pool_labels(config,tmp_path):
    c,model,norm=anchor_model(config,tmp_path,np.full(16,1/16))
    c['training']['demonstration_anchor']['normalize_event_weights_by_pool']=True
    try:
        with pytest.raises(ValueError,match='transfer sample labels'):
            model.configure_demonstration_anchor(c,norm)
    finally:norm.close()


def test_collection_preserves_sparse_source_ledger_and_split_local_episode_ids(config,tmp_path,monkeypatch):
    from parking_rl import parallel_transfer as module
    from parking_rl.providers import observation_contract
    original=tmp_path/'original';original.mkdir();teacher=tmp_path/'teacher';teacher.mkdir()
    (teacher/'model.zip').write_bytes(b'frozen teacher')
    options={'stage':3,'bay_index':0,'start_kind':'near_bay_before',
             'state':{'x':5.,'y':0.,'yaw':0.,'speed':0.,'steer':0.,'gear':1}}
    reserved=dict(options,state=dict(options['state'],x=100.))
    for name in ['validation','held_out']:
        (tmp_path/(name+'.json')).write_text(json.dumps({'split':name,'cases':[{'options':reserved}]}))
    (teacher/'validation.json').write_text((tmp_path/'validation.json').read_text())
    target=config['layout']['bays'][0]['id']
    config['recovery']={'dataset':str(original)}
    config['direct_ppo']={'training_starts':[options]}
    config['auto_training']={'profiles':[{'target_ids':[target],
        'validation':str(tmp_path/'validation.json'),'held_out':str(tmp_path/'held_out.json')}]}
    config['training']['demonstration_anchor']={'dataset':str(original)}
    size=len(observation_contract(config)[1]);description={'preprocessing':fingerprint(config),
        'episodes':[{'id':600,'split':'train','accepted':True,'options':options},
                    {'id':1600,'split':'dev','accepted':True,'options':options}], 'splits':{}}
    for split in ['train','dev']:
        path=original/(split+'.npz')
        np.savez_compressed(path,observations=np.zeros((2,size),np.float32),actions=np.ones((2,2),np.int64),
                            rewards=np.zeros(2,np.float32),episode_ids=np.zeros(2,np.int64))
        description['splits'][split]={'episodes':1,'samples':2,'targets':[target],
            'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
    (original/'dataset.json').write_text(json.dumps(description));cfg=tmp_path/'config.yaml';cfg.write_text(yaml.safe_dump(config))
    class Teacher:
        def __init__(self,*_):self.source={'path_tracking':{'plan':str(teacher/'reference.json')}};self.plan={}
        def close(self):pass
    def start(*args,**kwargs):return dict(options,state=dict(options['state'],x=kwargs['dx']))
    def replay(*args,**kwargs):
        return ({'reason':'success','target_id':target,'line_crossings':0,'start_index':0,'decisions':1},
                np.ones((1,size),np.float32),np.ones((1,2),np.int64),np.ones(1,np.float32))
    monkeypatch.setattr(module,'ParallelExpert',Teacher);monkeypatch.setattr(module,'inherited_start',start);monkeypatch.setattr(module,'replay_expert',replay)
    output=tmp_path/'merged';report=module.build_dataset(cfg,teacher,[{'target_id':target,'side':1,'dx':1.,'speed':.3}],output)
    assert report['episodes'][:2]==description['episodes']
    assert min(row['id']for row in report['episodes'][2:])>1600
    assert len({row['id']for row in report['episodes']})==len(report['episodes'])
    for split,count in [('train',6),('dev',2)]:
        with np.load(output/(split+'.npz'))as arrays:
            np.testing.assert_array_equal(arrays['episode_ids'][2:],np.arange(1,count+1))
            assert arrays['sampling_weights'][:2].sum()==pytest.approx(.5)
            assert arrays['sampling_weights'][2:].sum()==pytest.approx(.5)
    starts=json.loads((output/'starts.json').read_text())
    assert starts['original_starts']==1 and starts['transfer_starts']==6
