import numpy as np
from morai_lidar_perception.detection_core import Config,detect


def test_rear_and_close_objects_outside_self_mask_are_retained():
    x,y=np.meshgrid(np.linspace(-30,30,100),np.linspace(-15,15,65))
    ground=np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
    rng=np.random.default_rng(42)
    rear=rng.uniform([-12.5,-.5,.4],[-11.5,.5,1.5],(300,3))
    close=rng.uniform([3.8,-.4,.4],[4.3,.4,1.5],(250,3))
    side=rng.uniform([9.5,13.5,.4],[10.5,14.5,1.5],(300,3))
    result=detect(np.vstack([ground,rear,close,side]),Config())
    assert result.valid,result.status
    centers=np.array([o['center'] for o in result.objects])
    assert np.any(centers[:,0]<-10)
    assert np.any((centers[:,0]>3.5)&(centers[:,0]<4.5))
    assert np.any(centers[:,1]>13)
