import copy
import hashlib
import json
import numpy as np
from parking_rl import paced_demonstrations as pace


def test_faster_requires_clean_success_and_meaningful_time_reduction():
    old={'elapsed':100.}
    result=dict(reason='success',line_crossings=0,elapsed=85.)
    assert pace.faster(result,old)
    assert not pace.faster(dict(result,elapsed=86.),old)
    assert not pace.faster(dict(result,line_crossings=1),old)
    assert not pace.faster(dict(result,reason='out_of_bounds'),old)


def test_unsuccessful_speedup_keeps_original_labels_and_split(monkeypatch):
    row=dict(id=1,split='dev',source_path='preserved',accepted=True,
             result=dict(reason='success',line_crossings=0,elapsed=100.,speed=.2))
    old=copy.deepcopy(row)
    monkeypatch.setattr(pace,'transfer_one',lambda *args:({'accepted':False},None,None,None))
    kind,out,x,y,r=pace.collect_one(({},'ordinary',row))
    assert kind=='ordinary' and out['split']=='dev' and out['result']==old['result']
    assert out['pace_faster']is False and x is y is r is None
    assert row==old


def test_final_alignment_is_never_accelerated(monkeypatch):
    def forbidden(*args):raise AssertionError('Final alignment should not create a faster teacher')
    monkeypatch.setattr(pace,'ParallelExpert',forbidden)
    row=dict(id=1,scope='final_alignment',reason='success',elapsed=4.,speed=.2)
    _,out,x,y,r=pace.collect_one(({},'parallel',row))
    assert out['speed']==.2 and not out['pace_faster'] and x is y is r is None


def test_assembly_keeps_verified_fallback_and_parallel_scope_balance(config,tmp_path):
    source=tmp_path/'source';source.mkdir();out=tmp_path/'new';metadata={'episodes':[],'splits':{}}
    arrays=dict(observations=np.arange(36,dtype=np.float32).reshape(4,9),
                actions=np.array([[1,2],[3,4],[5,6],[7,8]],np.int64),
                rewards=np.arange(4,dtype=np.float32),episode_ids=np.array([3,3,5,5]))
    rows=[]
    for split in ['train','dev']:
        path=source/(split+'.npz');np.savez_compressed(path,**arrays)
        metadata['splits'][split]={'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
        for i,(eid,scope)in enumerate([(3,'whole_maneuver'),(5,'final_alignment')]):
            row=dict(id=len(rows),split=split,npz_episode_id=eid,scope=scope,accepted=True,
                     reason='success',line_crossings=0,elapsed=10.,pace_faster=i==0)
            rows.append((row,np.ones((3,9),np.float32)if i==0 else None,
                         np.ones((3,2),np.int64)if i==0 else None,
                         np.ones(3,np.float32)if i==0 else None))
    (source/'dataset.json').write_text(json.dumps(metadata))
    result=pace.assemble(config,'parallel',source,rows,out)
    for split in ['train','dev']:
        with np.load(out/(split+'.npz'))as d:
            np.testing.assert_array_equal(d['observations'][3:],arrays['observations'][2:])
            np.testing.assert_array_equal(d['actions'][3:],arrays['actions'][2:])
            np.testing.assert_array_equal(d['rewards'][3:],arrays['rewards'][2:])
            assert d['sampling_weights'][d['scope_ids']].sum()==.75
            assert d['sampling_weights'][~d['scope_ids']].sum()==.25
            assert len(set(d['episode_ids']))==2
        assert result['splits'][split]['faster_episodes']==1
        assert hashlib.sha256((source/(split+'.npz')).read_bytes()).hexdigest()==metadata['splits'][split]['sha256']
