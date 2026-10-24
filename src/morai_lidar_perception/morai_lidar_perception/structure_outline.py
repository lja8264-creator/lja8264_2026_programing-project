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
        segments.append((start,end,float(support[:,2].min()),float(support[:,2].max())))
        remaining=remaining[~best]
    return segments
