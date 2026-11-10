from types import SimpleNamespace
import numpy as np
import pytest
from parking_rl.morai_connector import connect
from parking_rl.parallel_planner import ParallelPlanner
from parking_rl.geometry import wrap


def planner(clear=True):
    return SimpleNamespace(curvature_limit=.2,advance=ParallelPlanner.advance,
        valid=lambda poses: np.full(len(poses),clear,dtype=bool),paint_union=None,c={})


def test_exact_connector_reaches_goal_with_bounded_continuous_geometry():
    p=planner();initial=np.array([0.,0.,0.]);target=np.array([5.,2.,.4])
    result=connect(p,initial,target,maximum_seconds=2.)
    pose=initial.copy()
    for s in result['segments']:
        assert abs(s['curvature'])<=p.curvature_limit and s['distance']>0 and s['direction'] in [-1,1]
        pose=p.advance(pose,s['direction']*s['distance'],s['curvature'])
        np.testing.assert_allclose(pose,s['pose'],atol=1e-7)
    np.testing.assert_allclose(pose[:2],target[:2],atol=1e-5)
    assert abs(wrap(pose[2]-target[2]))<1e-5


def test_blocked_geometry_never_returns_a_connector():
    with pytest.raises(RuntimeError,match='No collision-free'):
        connect(planner(False),[0.,0.,0.],[5.,2.,.4],maximum_seconds=.1)
