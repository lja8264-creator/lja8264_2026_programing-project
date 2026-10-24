"""Extract observed wall segments; no filled rectangle across a building corner."""
import numpy as np


def wall_segments(points, distance=.16, min_span=1., max_lines=4):
    points=np.asarray(points,float)
    if points.ndim!=2 or points.shape[1]!=3 or len(points)<6:return []
    _,indices=np.unique(np.floor(points[:,:2]/.12).astype(int),axis=0,return_index=True)
    remaining=points[indices];rng=np.random.default_rng(19);segments=[]
    for _ in range(max_lines):
        if len(remaining)<6:break
        best=None
        for _ in range(50):
            a,b=remaining[rng.choice(len(remaining),2,replace=False),:2]
            v=b-a;length=np.linalg.norm(v)
            if length<.5:continue
            normal=np.array([-v[1],v[0]])/length
            mask=np.abs((remaining[:,:2]-a)@normal)<distance
            if mask.sum()>=6 and (best is None or mask.sum()>best.sum()):best=mask
        if best is None:break
        support=remaining[best];center=support[:,:2].mean(axis=0)
        _,vectors=np.linalg.eigh(np.cov((support[:,:2]-center).T));direction=vectors[:,-1]
        projection=(support[:,:2]-center)@direction
        if np.ptp(projection)<min_span:break
        start=center+direction*projection.min();end=center+direction*projection.max()
        # XY deduplication is only for line fitting. Recover vertical support
        # from all observations; otherwise a wall can collapse to a floor line.
        delta=points[:,:2]-center
        along=delta@direction
        normal=np.array([-direction[1],direction[0]])
        full=points[(np.abs(delta@normal)<distance)
                    &(along>=projection.min()-distance)&(along<=projection.max()+distance)]
        if len(full) and np.ptp(full[:,2])>=.35:
            segments.append((start,end,float(full[:,2].min()),float(full[:,2].max())))
        remaining=remaining[~best]
    return segments


def ground_surface_patch(points, ceiling=.1):
    """Extended, nearly planar low surface in the vehicle frame (display only)."""
    points=np.asarray(points,float)
    if len(points)<6 or np.median(points[:,2])>ceiling:return False
    # Small single-ring ground scraps have no stable plane normal: their
    # two smallest eigenvalues are both nearly zero. Test measured thickness
    # before fitting a plane, instead of requiring a 2m footprint.
    extent=np.ptp(points,axis=0)
    if (points[:,2].max()<=ceiling and extent[2]<=.04
            and max(extent[:2])>=.2):return True
    centered=points-points.mean(axis=0)
    values,vectors=np.linalg.eigh(centered.T@centered)
    # Inclined single-ring road fragments are rank-one, so their plane normal
    # is undefined. Use the observed line slope and transverse residual instead.
    axis=vectors[:,-1]
    if (values[1]<=max(values[2],1e-12)*.0025
            and abs(axis[2])<.15 and max(extent[:2])>=.2
            and points[:,2].max()<=ceiling):return True
    normal=vectors[:,0]
    if abs(normal[2])<.95:return False
    if np.quantile(np.abs(centered@normal),.95)>.055:return False
    return bool(np.max(np.ptp(points[:,:2],axis=0))>=2.)
