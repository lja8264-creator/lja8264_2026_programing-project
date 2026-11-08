from types import SimpleNamespace
import numpy as np
import pytest
from parking_rl.tracking import SlotMemory,Detection,pixels_to_world


def detection(x,stamp,view=0.,complete=True,cov=.003):
    return Detection(np.array([x,0.,0.,5.5,2.8]),np.eye(5)*cov,stamp,np.array([view,0.,0.]),complete)


def test_stationary_repetition_does_not_make_usable():
    memory=SlotMemory();memory.set_context('map',1)
    for i in range(100):memory.update([detection(0,i+1)],i+1)
    estimate=memory.estimate(1,100,[0,0,0])
    assert estimate['state']=='CANDIDATE' and not estimate['valid']
    assert min(np.diag(estimate['covariance']))>0


def test_multi_view_memory_relative_outlier_and_expiry(tmp_path):
    m=SlotMemory();m.set_context('map',1)
    m.update([detection(0,1)],1);m.update([detection(.02,2,.6)],2)
    e=m.estimate(1,2,[1,0,0]);assert e['state']=='USABLE' and e['vacancy']=='UNKNOWN'
    assert e['relative_xy'][0]==pytest.approx(-.99,abs=.03)
    old=m.tracks[1].mean.copy()
    assert m.update([detection(.6,3,1.)],3)==[]
    assert np.array_equal(old,m.tracks[1].mean)
    assert m.estimate(1,10,[0,0,0])['state']=='REOBSERVE'
    m.save(tmp_path/'memory.json');new=SlotMemory();new.load(tmp_path/'memory.json','map',2)
    assert not new.estimate(1,10,[0,0,0])['valid']
    new.set_context('other_map',3);assert not new.tracks


def test_partial_never_defines_extent():
    m=SlotMemory();assert m.update([detection(0,1,complete=False)],1)==[]
    assert not m.tracks


def test_adjacent_association_ambiguity_duplicate_and_covariance():
    m=SlotMemory(association_radius=2.)
    m.update([detection(0,1,cov=.1),detection(3,1,cov=.1)],1)
    assert len(m.tracks)==2
    assert m.update([detection(1.5,2,cov=.2)],2)==[]
    m.update([detection(0,3,cov=.1),detection(3,3,cov=.1)],3)
    assert len(m.tracks)==2
    assert m.update([detection(0,3)],3)==[]
    invalid=detection(8,4);invalid.covariance[0,0]=-1
    assert m.update([invalid],4)==[]


def test_projection_timestamp_ground_and_vehicle_transform():
    # Down-looking rectified camera 1m above ground, translated world pose.
    pose=SimpleNamespace(stamp=10.,rotation=np.eye(3),position=np.array([5,2,0]))
    r=np.diag([1.,-1.,-1.]);k=np.array([[100.,0,50],[0,100,50],[0,0,1]])
    world=pixels_to_world([[50,50],[60,50]],k,r,[0,0,1],pose,10.)
    assert np.allclose(world,[[5,2,0],[5.1,2,0]])
    with pytest.raises(ValueError):pixels_to_world([[50,50]],k,r,[0,0,1],pose,11.)
    with pytest.raises(ValueError):pixels_to_world([[50,50]],k,r,[0,0,1],pose,10.,rectified=False)
    with pytest.raises(ValueError):pixels_to_world([[50,50]],k,np.eye(3),[0,0,1],pose,10.)
