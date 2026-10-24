"""Obstacles must follow measured structure axes, independently of ego pose."""
import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from morai_lidar_perception.detection_core import (
    Config, apply_transform, box_parts, oriented_box, support_vertices,
)
from morai_lidar_perception.map_obstacle_view import global_box
from geometry_msgs.msg import TransformStamped


def wall(length=12.,width=.4,yaw=math.radians(30)):
    rng=np.random.default_rng(55)
    points=rng.uniform((-length/2,-width/2,0),(length/2,width/2,2),(1500,3))
    c,s=math.cos(yaw),math.sin(yaw)
    points[:,:2]=points[:,:2]@np.array([[c,s],[-s,c]])
    points[:,:2]+=[10.,4.]
    return points


def test_rotated_wall_has_measured_angle():
    points=wall();center,size,q=oriented_box(points)
    yaw=2*math.atan2(q[2],q[3])
    assert yaw==pytest.approx(math.radians(30),abs=math.radians(.5))
    assert size[0]==pytest.approx(12.,abs=.1)
    assert size[1]==pytest.approx(.4,abs=.02)
    assert size[0]>=size[1]


def test_map_box_is_invariant_to_vehicle_yaw_and_tilt():
    world=wall()
    reference=oriented_box(world)
    translation=np.array([3.,-2.,.5])
    for rpy in ([0,0,-75],[8,-10,40],[-6,12,130]):
        rotation=Rotation.from_euler('xyz',rpy,degrees=True)
        local=(world-translation)@rotation.as_matrix()
        support=support_vertices(local)
        recovered=apply_transform(support,translation,rotation.as_quat())
        center,size,q=oriented_box(recovered)
        assert center==pytest.approx(reference[0],abs=1e-4)
        assert size==pytest.approx(reference[1],abs=1e-4)
        assert q==pytest.approx(reference[2],abs=1e-5)
        assert q[:2]==pytest.approx([0,0])  # global buildings remain upright


def test_large_wall_is_partitioned_in_its_own_axes():
    parts=box_parts(wall(length=24),Config(max_box_extent=8.))
    assert len(parts)>=3
    for part in parts:
        _,size,_=oriented_box(part)
        assert max(size[:2])<8.2


def test_fallback_composes_local_box_heading():
    t=TransformStamped();t.transform.rotation.z=t.transform.rotation.w=math.sqrt(.5)
    angle=math.radians(30)
    _,_,q=global_box([0,0,0],[3,1,1],t,[0,0,math.sin(angle/2),math.cos(angle/2)])
    assert q==pytest.approx([0,0,math.sin(math.radians(120)/2),math.cos(math.radians(120)/2)])
