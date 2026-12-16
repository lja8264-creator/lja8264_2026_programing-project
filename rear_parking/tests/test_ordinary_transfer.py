import copy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
import yaml
from parking_rl import ordinary_transfer
from parking_rl.action_codec import decode
from parking_rl.learning import fingerprint
from parking_rl.ordinary_replay_mix import merge


def test_reference_uses_quantized_steering_cap_and_preserves_physical_speed():
    c={'vehicle':{'speed_deadband_mps':.05},'simulation':{'action_encoding':{
        'kind':'categorical_commands_v1','steering':[-1.,0.,1.],
        'speed':[-1.,-.5,-.25,0.,.25,.5,1.]}}}
    requested=[]
    def cap(steer):
        requested.append(steer)
        return .4 if steer else .8
    env=SimpleNamespace(config=c,c={'max_steer':.6,'max_speed':2.},
                        sim={'action_speed_scale':'command_cap'},command_speed_cap=cap)
    command=np.array([.8,-.1]);saved=command.copy()
    action=ordinary_transfer.reference_action(env,command)
    np.testing.assert_array_equal(command,saved)
    assert requested==[.6]
    assert decode(c,action)[1]*.4==pytest.approx(-.2)
    env.sim['action_speed_scale']='vehicle_max'
    with pytest.raises(ValueError,match='command-cap'):ordinary_transfer.reference_action(env,command)


def test_transfer_rejects_paint_crossing_and_keeps_original_split(tmp_path,monkeypatch):
    (tmp_path/'plan.json').write_text('{}')
    row=dict(id=42,split='dev',path=str(tmp_path),samples=999,result={'reason':'old_success'})
    calls=[]
    def replay(config,source,plan,speed):
        calls.append(speed)
        return dict(reason='success',line_crossings=1 if len(calls)==1 else 0,decisions=3),np.zeros((3,2)),np.zeros((3,2),int),np.zeros(3)
    monkeypatch.setattr(ordinary_transfer,'replay',replay)
    result,*_=ordinary_transfer.transfer_one({},row)
    assert len(calls)==2 and result['accepted'] and result['split']=='dev'
    assert result['samples']==3 and result['legacy_samples']==999
    assert result['legacy_result']=={'reason':'old_success'} and 'path'not in result
    assert row['samples']==999 and row['result']=={'reason':'old_success'}


def dataset(root,config,parallel):
    root.mkdir()
    metadata=dict(preprocessing=fingerprint(config),episodes=[],splits={})
    for split in ['train','dev']:
        ids=np.array([4,4,9]) if parallel else np.array([0,0,1])
        arrays=dict(observations=np.arange(6,dtype=np.float32).reshape(3,2),
                    actions=np.zeros((3,2),np.int64),rewards=np.zeros(3),episode_ids=ids)
        if parallel:
            arrays.update(scope_ids=np.array([False,True,True]),sampling_weights=np.array([.25,.5,.25]))
        np.savez_compressed(root/(split+'.npz'),**arrays)
        for eid,target in zip(np.unique(ids),['a','b']):
            metadata['episodes'].append(dict(id=len(metadata['episodes']),npz_episode_id=int(eid),
                                             split=split,result={'target_id':target}))
        metadata['splits'][split]={'sha256':hashlib.sha256((root/(split+'.npz')).read_bytes()).hexdigest()}
    (root/'dataset.json').write_text(json.dumps(metadata))
    return arrays


def test_merge_keeps_splits_sparse_ids_pool_balance_and_shared_yaml_anchors(config,tmp_path):
    c=copy.deepcopy(config)
    c['auto_training']={'profiles':[]}
    ordinary=tmp_path/'ordinary';parallel=tmp_path/'alignment'
    dataset(ordinary,c,False);original=dataset(parallel,c,True)
    anchor={'dataset':str(parallel),'steps':8}
    c['auto_training']['profiles']=[{'demonstration_anchor':anchor},{'demonstration_anchor':anchor}]
    source=tmp_path/'config.yaml';source.write_text(yaml.safe_dump(c))
    out=tmp_path/'merged';merged=merge(source,ordinary,out)
    assert len(list(out.glob('*/dataset.json')))==1
    assert all(p['demonstration_anchor']['steps']==8 for p in merged['auto_training']['profiles'])
    for split in ['train','dev']:
        with np.load(out/'alignment_and_ordinary'/(split+'.npz'))as data:
            np.testing.assert_array_equal(data['observations'][:3],original['observations'])
            np.testing.assert_array_equal(data['episode_ids'],[4,4,9,10,10,11])
            weights=data['sampling_weights'];pools=data['pool_ids']
            assert weights[pools==0].sum()==pytest.approx(.5)
            assert weights[pools==1].sum()==pytest.approx(.5)
            np.testing.assert_allclose(weights[:3],[.125,.25,.125])
            np.testing.assert_allclose(weights[3:],[.125,.125,.25])
        desc=json.loads((out/'alignment_and_ordinary/dataset.json').read_text())
        assert desc['splits'][split]['episodes']==4
        assert {r['npz_episode_id']for r in desc['episodes']if r['split']==split}=={4,9,10,11}
