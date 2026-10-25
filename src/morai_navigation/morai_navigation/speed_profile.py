"""Distance-based speed envelope; km/h externally, metres internally."""
import numpy as np

class SpeedProfile:
    def __init__(self, xy, cruise=50., corner=20., deceleration=2.):
        self.arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
        # Estimate curvature over a 6m neighbourhood to suppress point jitter.
        before=np.maximum(0.,self.arc-3.);after=np.minimum(self.arc[-1],self.arc+3.)
        p0=np.column_stack([np.interp(before,self.arc,xy[:,j]) for j in (0,1)])
        p1=np.column_stack([np.interp(after,self.arc,xy[:,j]) for j in (0,1)])
        heading=np.unwrap(np.arctan2((p1-p0)[:,1],(p1-p0)[:,0]))
        curvature=np.abs(np.gradient(heading,self.arc))
        self.corners=curvature>=.015  # radius roughly <=67m
        # Keep corner cap for 3m either side of detected curvature.
        detected=self.arc[self.corners]
        if len(detected):
            idx=np.searchsorted(detected,self.arc)
            distance=np.minimum(abs(self.arc-detected[np.clip(idx,0,len(detected)-1)]),
                                abs(self.arc-detected[np.clip(idx-1,0,len(detected)-1)]))
            self.corners=distance<=3.
        speed=np.where(self.corners,min(corner,cruise),cruise)/3.6
        speed[-1]=0.
        for i in range(len(speed)-2,-1,-1):
            speed[i]=min(speed[i],np.sqrt(speed[i+1]**2+2*deceleration*(self.arc[i+1]-self.arc[i])))
        self.speed_kmh=speed*3.6
    def at(self,progress):
        return float(np.interp(progress,self.arc,self.speed_kmh))


def local_speed_limit(xy, cruise, terminal=False, deceleration=2., lateral_acceleration=1.5):
    """Entry km/h limit for upcoming curvature and a real route destination."""
    xy=np.asarray(xy,float)
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    if len(xy)<3 or not np.isfinite(xy).all() or np.any(np.diff(arc)<=1e-6):
        raise ValueError('Invalid speed-profile geometry')
    before=np.maximum(0.,arc-1.5);after=np.minimum(arc[-1],arc+1.5)
    delta=np.column_stack([np.interp(after,arc,xy[:,j])-np.interp(before,arc,xy[:,j]) for j in (0,1)])
    heading=np.unwrap(np.arctan2(delta[:,1],delta[:,0]))
    curvature=np.abs(np.gradient(heading,arc))
    limits=np.minimum(cruise/3.6,np.sqrt(lateral_acceleration/np.maximum(curvature,1e-6)))
    if terminal:limits[-1]=0.
    return float(min(cruise,np.min(np.sqrt(limits**2+2*deceleration*arc))*3.6))
