import numpy as np
from morai_lidar_perception.detection_core import Config,clusters


def test_curb_does_not_connect_two_tall_objects():
    x=np.linspace(5,12,100)
    curb=np.column_stack([x,np.zeros(len(x)),np.full(len(x),.2)])
    z=np.linspace(.4,2,25)
    poles=[np.column_stack([np.full(len(z),x),np.zeros(len(z)),z]) for x in (6.,11.)]
    objects=clusters(np.vstack([curb,*poles]),Config(),np.array([0,0,1,0]))
    tall=[o for o in objects if o['size'][2]>.5]
    assert len(tall)==2
    assert all(o['size'][0]<1.3 for o in tall)


def test_overhead_points_do_not_join_lower_object_in_xy():
    rng=np.random.default_rng(3)
    lower=rng.uniform([8,0,.5],[9,1,1.5],(100,3))
    upper=lower+np.array([0,0,3.])
    objects=clusters(np.vstack([lower,upper]),Config(),np.array([0,0,1,0]))
    assert len(objects)==2
    assert all(o['size'][2]<1.1 for o in objects)


def test_short_curb_is_flagged_for_road_mask():
    x=np.linspace(5,5.8,15)
    points=np.column_stack([x,np.zeros(len(x)),np.full(len(x),.2)])
    objects=clusters(points,Config(),np.array([0,0,1,0]))
    assert len(objects)==1 and objects[0]['low_surface_candidate']
