"""Geometric regression cases for ground, objects, noise and input limits."""
import numpy as np
import pytest
from morai_lidar_perception.detection_core import Config, apply_transform, detect


def scene(slope=0.):
    rng=np.random.default_rng(10)
    x,y=np.meshgrid(np.linspace(4,30,75),np.linspace(-8,8,50))
    ground=np.column_stack((x.ravel(),y.ravel(),slope*x.ravel()+rng.normal(0,.005,x.size)))
    objects=[]
    for cx,cy in ((10.,0.),(18.,5.)):
        points=rng.uniform((cx-.5,cy-.5,.25),(cx+.5,cy+.5,1.5),(500,3))
        points[:,2]+=slope*points[:,0];objects.append(points)
    return ground,np.vstack(objects)


def test_two_objects_ground_and_body_removal():
    config=Config();config.validate()
    ground,objects=scene()
    body=np.array([[1.,0.,1.],[2.,.5,.9]])
    points=np.vstack([ground,objects,body,[[np.nan,0,0],[200,0,1]]])
    result=detect(points,config)
    assert result.valid,result.status
    assert len(result.objects)==2
    assert len(result.ground)>2000
    assert result.objects[0]['center'][:2]==pytest.approx([10.,0.],abs=.1)
    assert result.objects[0]['distance_m']==pytest.approx(9.5,abs=.1)
    assert not np.any(result.filtered[:,0]>35)
    assert not np.any((result.obstacle_points[:,0]<3.5)&(abs(result.obstacle_points[:,1])<1.05))


def test_moderate_slope_is_ground():
    ground,objects=scene(.03)
    result=detect(np.vstack([ground,objects]),Config())
    assert result.valid,result.status
    assert len(result.objects)==2
    assert result.plane[2]>.99


def test_observed_ground_without_objects_is_valid():
    ground,_=scene()
    result=detect(ground,Config())
    assert result.valid and result.status=='OK' and not result.objects


def test_empty_or_unconfirmed_ground_is_not_clear():
    result=detect(np.empty((0,3)),Config())
    assert not result.valid and result.status=='GROUND_UNCERTAIN'
    rng=np.random.default_rng(5)
    wall=rng.uniform((10.,-2.,1.),(10.1,2.,3.),(500,3))
    result=detect(wall,Config())
    assert not result.valid and result.status=='GROUND_UNCERTAIN'


def test_overload_is_invalid_not_empty_clear():
    config=Config(max_input_points=10)
    result=detect(np.zeros((11,3)),config)
    assert not result.valid and result.status=='INPUT_OVERLOAD'


def test_extrinsic_rotation_translation():
    q=(0.,0.,np.sqrt(.5),np.sqrt(.5))
    points=apply_transform([[1.,0.,0.]],(1.,2.,3.),q)
    assert points[0]==pytest.approx([1.,3.,3.])
    with pytest.raises(ValueError):apply_transform([[1.,0.,0.]],(0,0,0),(0,0,0,0))


def test_invalid_parameters_rejected():
    with pytest.raises(ValueError):Config(voxel_size=0.).validate()
    with pytest.raises(ValueError):Config(x_min=5.,x_max=2.).validate()


def test_single_ring_obstacle_is_not_discarded():
    ground,_=scene()
    rng=np.random.default_rng(31)
    obstacle=rng.uniform((15.,-.5,1.),(16.,.5,1.),(200,3))
    result=detect(np.vstack([ground,obstacle]),Config())
    assert result.valid and len(result.objects)==1
    assert result.objects[0]['size'][2]==pytest.approx(0.)


def test_vehicle_reference_ground_offset_survives_small_stop_start_height_shift():
    rng=np.random.default_rng(123)
    x,y=np.meshgrid(np.linspace(4,30,75),np.linspace(-8,8,50))
    # Active vehicle-frame road is about -0.5m; suspension/pitch shifts can
    # move it below the old zero-centered +/-0.6m candidate band.
    road=np.column_stack([x.ravel(),y.ravel(),rng.normal(-.65,.003,x.size)])
    car=rng.uniform([9.5,-.5,-.25],[10.5,.5,.85],(500,3))
    result=detect(np.vstack([road,car]),Config(ground_z=-.5))
    assert result.valid,result.status
    assert len(result.objects)==1
    assert abs(result.plane[3]-.65)<.02
