"""Sparse distant returns, near-object separation and flat-road false positives."""
import numpy as np
from morai_lidar_perception.detection_core import Config,clusters,detect
PLANE=np.array([0.,0.,1.,0.])


def distant(x=30.,y=0.):
    return np.array([[x+dx,y,z] for dx in (-.35,.35) for z in (.4,1.4)])


def config():return Config(adaptive_clustering=True,x_max=50.)


def test_far_sparse_vertical_object_detected_near_threshold_unchanged():
    assert clusters(distant(),Config(),PLANE)==[]
    result=clusters(distant(),config(),PLANE)
    assert len(result)==1 and result[0]['point_count']==4
    assert clusters(distant(10),config(),PLANE)==[]


def test_flat_far_scrap_still_rejected_and_separate_objects_not_joined():
    flat=distant();flat[:,2]=.2
    assert clusters(flat,config(),PLANE)==[]
    result=clusters(np.vstack([distant(40,-1),distant(40,1)]),config(),PLANE)
    assert len(result)==2
    assert all(o['point_count']==4 for o in result)


def test_transition_is_symmetric_and_input_order_independent():
    p=np.vstack([distant(20.4),distant(32,3.)])
    a=clusters(p,config(),PLANE);b=clusters(p[::-1],config(),PLANE)
    assert len(a)==len(b)
    assert sorted(o['point_count'] for o in a)==sorted(o['point_count'] for o in b)


def test_object_beyond_old_front_crop_and_ring_spacing_recovers():
    x,y=np.meshgrid(np.linspace(4,49,115),np.linspace(-8,8,50))
    ground=np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
    p=np.vstack([ground,distant(45)])
    assert not detect(p,Config()).objects
    result=detect(p,config())
    assert result.valid,result.status
    assert len(result.objects)==1 and result.objects[0]['center'][0]>44

def ring(x,n=3,z=1.):
    return np.column_stack([x+np.linspace(0.,.6,n),np.zeros(n),np.full(n,z)])


def test_three_point_far_ring_detected_four_point_midrange_and_near_unchanged():
    result=clusters(ring(40),config(),PLANE)
    assert len(result)==1 and result[0]['point_count']==3
    assert clusters(ring(30),config(),PLANE)==[]
    assert len(clusters(ring(30,4),config(),PLANE))==1
    assert clusters(ring(10,5),config(),PLANE)==[]
    assert len(clusters(ring(10,6),config(),PLANE))==1


def test_very_far_sparse_ground_and_tiny_noise_still_rejected():
    assert clusters(ring(45,z=.2),config(),PLANE)==[]
    tiny=ring(45);tiny[:,0]=45+np.linspace(0,.05,3)
    assert clusters(tiny,config(),PLANE)==[]
    assert clusters(ring(45,2),config(),PLANE)==[]
    assert clusters(ring(45),Config(),PLANE)==[]


def test_two_separate_far_sparse_objects_and_full_pipeline():
    p=np.vstack([ring(45),ring(45)+[0,2,0]])
    assert len(clusters(p,config(),PLANE))==2
    x,y=np.meshgrid(np.linspace(4,49,115),np.linspace(-8,8,50))
    ground=np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
    result=detect(np.vstack([ground,ring(45)]),config())
    assert result.valid and len(result.objects)==1
    assert result.objects[0]['point_count']==3
