import numpy as np
from morai_lidar_perception.detection_core import Config,detect,local_ground_mask

def road():
    x,y=np.meshgrid(np.linspace(4,24,101),np.linspace(-9,9,91))
    return np.column_stack([x.ravel(),y.ravel(),.005*y.ravel()**2])

def test_crowned_road_removes_points_above_single_plane():
    p=road();mask=local_ground_mask(p,np.array([0.,0.,1.,0.]),Config())
    assert mask[p[:,2]>.2].mean()>.95

def test_curb_step_and_low_solid_object_not_absorbed():
    p=road();x,y=np.meshgrid(np.linspace(10,12,16),np.linspace(-1,1,16))
    top=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,.25)])
    all_points=np.vstack([p,top]);mask=local_ground_mask(all_points,np.array([0.,0.,1.,0.]),Config())
    assert not mask[len(p):].any()
    # An elevated adjacent pavement begins with a discrete 20cm step.
    x,y=np.meshgrid(np.linspace(4,24,101),np.linspace(10,13,16))
    curb=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,.6)])
    combined=np.vstack([p,curb]);mask=local_ground_mask(combined,np.array([0.,0.,1.,0.]),Config())
    assert not mask[len(p):].any()
