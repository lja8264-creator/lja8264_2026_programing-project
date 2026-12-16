"""Preserve scalar RANSAC candidates, ties and ground labels during batching."""
import math
import numpy as np
import pytest
from morai_lidar_perception.detection_core import Config,plane_distance,_ransac_ground,local_ground_mask

def original_ransac(points, config):
    """RANSAC only near expected ground height, constrained to upward planes."""
    low=points[np.abs(points[:,2]-config.ground_z)<=config.ground_height_tolerance]
    if len(low)<config.min_ground_points:return None
    rng=np.random.default_rng(42);best=None;best_count=0
    cosine=math.cos(math.radians(config.ground_max_tilt_deg))
    for _ in range(config.ransac_iterations):
        sample=low[rng.choice(len(low),3,replace=False)]
        normal=np.cross(sample[1]-sample[0],sample[2]-sample[0]);norm=np.linalg.norm(normal)
        if norm<1e-7:continue
        normal/=norm
        if normal[2]<0:normal=-normal
        if normal[2]<cosine:continue
        d=-float(np.dot(normal,sample[0]))
        if abs(-d/normal[2]-config.ground_z)>config.ground_height_tolerance:continue
        plane=np.r_[normal,d]
        mask=np.abs(plane_distance(low,plane))<=config.ground_distance
        count=int(mask.sum())
        if count>best_count:best_count=count;best=mask
    if best is None or best_count<max(config.min_ground_points,len(low)*config.min_ground_ratio):
        return None
    support=low[best]
    # Reject tiny horizontal tops instead of treating every flat patch as road.
    if np.any(np.ptp(support[:,:2],axis=0)<2.):return None
    center=support.mean(axis=0);_,vectors=np.linalg.eigh(np.cov((support-center).T))
    normal=vectors[:,0]
    if normal[2]<0:normal=-normal
    d=-float(np.dot(normal,center))
    if normal[2]<cosine or abs(-d/normal[2]-config.ground_z)>config.ground_height_tolerance:
        return None
    return np.r_[normal,d]


def original_ground_mask(points, plane, config):
    """Follow supported, smoothly connected lower road cells beyond one plane.

    A local surface must connect to confirmed RANSAC road support. Discrete
    curb/obstacle steps are rejected; high returns sharing a road cell remain.
    """
    from collections import deque
    cells,inverse,counts=np.unique(np.floor(points[:,:2]).astype(np.int64),
                                  axis=0,return_inverse=True,return_counts=True)
    floor=np.full(len(cells),np.inf)
    residual=np.full(len(cells),np.inf)
    np.minimum.at(floor,inverse,points[:,2])
    np.minimum.at(residual,inverse,plane_distance(points,plane))
    supported=counts>=2
    reached=supported & (np.abs(residual)<=config.ground_distance*.5)
    queue=deque(np.flatnonzero(reached).tolist())
    lookup={tuple(key):i for i,key in enumerate(cells)}
    while queue:
        i=queue.popleft()
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            j=lookup.get((cells[i,0]+dx,cells[i,1]+dy))
            if j is None or reached[j] or not supported[j]:continue
            if abs(floor[j]-floor[i])>.035+.06*math.hypot(dx,dy):continue
            reached[j]=True;queue.append(j)
    return reached[inverse] & (points[:,2]-floor[inverse]<=min(.10,config.ground_distance))



@pytest.mark.parametrize('iterations',[1,15,16,17,60,65])
@pytest.mark.parametrize('seed',range(6))
def test_batched_plane_is_identical_to_scalar_candidates(iterations,seed):
    rng=np.random.default_rng(190+seed)
    xy=rng.uniform([-15,-15],[60,15],(1800,2))
    z=-.5+.002*xy[:,0]+rng.normal(0,.015,len(xy))
    z[::4]+=.25;points=np.c_[xy,z];rng.shuffle(points)
    cfg=Config(ransac_iterations=iterations)
    expected=original_ransac(points,cfg);actual=_ransac_ground(points,cfg)
    if expected is None:assert actual is None
    else:np.testing.assert_array_equal(actual,expected)


@pytest.mark.parametrize('kind',['empty','collinear','sparse','height_boundary'])
def test_degenerate_candidate_sets_match(kind):
    points=np.zeros((200,3));points[:,0]=np.arange(200)*.1;points[:,2]=-.5
    if kind=='empty':points=points[:0]
    if kind=='sparse':points=points[:3]
    if kind=='height_boundary':points[:,2]=np.nextafter(.1,np.inf)
    assert original_ransac(points,Config()) is None
    assert _ransac_ground(points,Config()) is None


@pytest.mark.parametrize('seed',range(8))
def test_lexicographic_cells_preserve_connected_ground_mask(seed):
    rng=np.random.default_rng(seed);xy=rng.uniform(-25,25,(6000,2))
    z=-.5+rng.uniform(-.1,.6,len(xy));points=np.c_[xy,z]
    points=np.vstack([points,points[::7]])
    plane=np.array([0.,0.,1.,.5]);cfg=Config()
    np.testing.assert_array_equal(local_ground_mask(points,plane,cfg),original_ground_mask(points,plane,cfg))


def test_empty_local_ground_mask():
    points=np.empty((0,3));plane=np.array([0.,0.,1.,.5]);cfg=Config()
    np.testing.assert_array_equal(local_ground_mask(points,plane,cfg),original_ground_mask(points,plane,cfg))


@pytest.mark.parametrize('filename',[
    'cruise30_live_base_deskewed.npy','dense_ground_corrected_cloud.npy','profile_cloud.npy'])
def test_complete_recorded_detection_matches_original_ground_policy(monkeypatch,filename):
    from pathlib import Path
    from dataclasses import asdict
    import yaml
    import morai_lidar_perception.detection_core as core
    root=Path(__file__).resolve().parents[3];path=root/'verification'/filename
    if not path.exists():pytest.skip('Recorded cloud not present')
    settings=yaml.safe_load((root/'src/morai_lidar_perception/config/lidar.yaml').read_text())['lidar_obstacle_detector']['ros__parameters']
    cfg=Config(**{k:v for k,v in settings.items() if k in asdict(Config())});points=np.load(path)
    actual=core.detect(points,cfg)
    monkeypatch.setattr(core,'_ransac_ground',original_ransac)
    monkeypatch.setattr(core,'local_ground_mask',original_ground_mask)
    expected=core.detect(points,cfg)
    assert (actual.valid,actual.status)==(expected.valid,expected.status)
    for key in ['filtered','ground','obstacle_points','plane']:
        np.testing.assert_array_equal(getattr(actual,key),getattr(expected,key))
    assert len(actual.objects)==len(expected.objects)
    for a,b in zip(actual.objects,expected.objects):
        assert a.keys()==b.keys()
        for key in a:np.testing.assert_array_equal(a[key],b[key])

