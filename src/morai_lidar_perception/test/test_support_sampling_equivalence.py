"""Skipping an unnecessary 3D hull must retain exact measured support."""
import numpy as np
import pytest
from scipy.spatial import ConvexHull,QhullError
from morai_lidar_perception.detection_core import grid_first_indices,support_vertices


def reference(points):
    if len(points)<=8:return points.copy()
    try:
        hull=ConvexHull(points,qhull_options='QJ').vertices
        samples=grid_first_indices(np.floor(points[:,:2]/.15).astype(int))
        return points[np.unique(np.r_[hull,samples])]
    except QhullError:return points.copy()


@pytest.mark.parametrize('kind',['unique_xy','wall','coplanar','collinear','duplicates'])
@pytest.mark.parametrize('seed',range(4))
def test_support_and_order_equal_original_for_sparse_and_degenerate_shapes(kind,seed):
    rng=np.random.default_rng(seed);points=rng.uniform(-10.,10.,(150,3))
    if kind=='unique_xy':points[:,:2]=np.c_[np.arange(len(points))*.2,np.zeros(len(points))]
    if kind=='wall':points[:,1]=0.
    if kind=='coplanar':points[:,2]=1.
    if kind=='collinear':points[:,1:]=0.
    if kind=='duplicates':points=np.vstack([points,points[:50]])
    np.testing.assert_array_equal(support_vertices(points),reference(points))
