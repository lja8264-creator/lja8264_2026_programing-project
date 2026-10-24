import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from morai_lidar_perception.motion_compensation import PoseHistory
from morai_lidar_perception.obstacle_tracking import ObstacleTracker


def test_deskew_recovers_static_wall_during_translation_and_turn():
    history=PoseHistory();base=1000.
    for dt in np.linspace(0,.3,31):
        history.add(base+dt,[10*dt,0,0],Rotation.from_euler('z',dt).as_quat())
    stamp=base+.2;offsets=np.linspace(-.1,0,400)
    world=np.column_stack([np.full(400,15.),np.linspace(-3,3,400),np.ones(400)])
    p,r=history.interpolate(stamp+offsets)
    raw=r.inv().apply(world-p)
    corrected=history.deskew(raw,offsets,stamp)
    pr,rr=history.interpolate(np.array([stamp]));expected=rr.inv().apply(world-pr)
    assert np.max(np.abs(corrected-expected))<1e-8
    assert np.max(np.abs(raw-expected))>.5


def test_deskew_rejects_extrapolation_gaps_and_wrong_units():
    h=PoseHistory();h.add(1.,[0,0,0],[0,0,0,1]);h.add(1.1,[0,0,0],[0,0,0,1])
    with pytest.raises(ValueError,match='COVERAGE'):h.deskew(np.zeros((2,3)),[-.1,0],1.2)
    with pytest.raises(ValueError,match='DURATION'):h.deskew(np.zeros((2,3)),[-100,0],1.1)
    h.add(1.5,[0,0,0],[0,0,0,1])
    with pytest.raises(ValueError,match='GAP'):h.deskew(np.zeros((2,3)),[-.1,0],1.4)


def measurement(x=10.,width=2.,yaw=0.):
    return dict(center=np.array([x,0.,1.]),size=np.array([4.,width,1.5]),yaw=yaw,support_points=None,structure=False)


def test_identity_survives_short_occlusion_and_distinguishes_neighbors():
    t=ObstacleTracker(min_hits=1,max_age=.6)
    first=t.update([measurement(10),measurement(15)],1.)
    ids=[v['id'] for v in first]
    t.update([],1.2)
    after=t.update([measurement(15.1),measurement(10.1)],1.4)
    assert {v['id'] for v in after}==set(ids)
    assert t.tracks[ids[0]]['measurement'][0]==pytest.approx(10.1)
    assert t.created==2 and t.matched==2


def test_multiframe_shape_rejects_one_frame_size_and_angle_outlier():
    t=ObstacleTracker(min_hits=1)
    for i in range(6):t.update([measurement()],1+i*.1)
    out=t.update([measurement(width=4.,yaw=np.deg2rad(25))],1.6)[0]
    assert out['size'][1]<2.05
    assert abs(out['yaw'])<.01


def test_thin_upright_geometry_uses_directionless_display_category():
    t=ObstacleTracker(min_hits=1)
    m=measurement();m['size']=np.array([.3,.25,2.])
    assert t.update([m],1.)[0]['pillar']


def test_vectorized_pose_interpolation_matches_scipy_slerp_including_quaternion_signs():
    from scipy.spatial.transform import Slerp
    rng=np.random.default_rng(29);h=PoseHistory();times=np.linspace(10.,11.,21)
    rotations=Rotation.from_euler('xyz',rng.normal(0,.3,(21,3)))
    quats=rotations.as_quat();quats[::2]*=-1
    positions=rng.normal(0,1,(21,3))
    for t,p,q in zip(times,positions,quats):h.add(t,p,q)
    queries=rng.uniform(10.,11.,2000);p,r=h.interpolate(queries)
    expected=Slerp(times,rotations)(queries)
    assert np.max((r.inv()*expected).magnitude())<1e-8
    for i in range(3):assert np.allclose(p[:,i],np.interp(queries,times,positions[:,i]))
