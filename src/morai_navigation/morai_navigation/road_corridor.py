"""Fill small metadata cracks between explicitly permitted adjacent lanes.

Centerline tubes can leave centimetre-wide holes when their nominal widths do
not exactly equal the measured separation. Local quads join only the interiors
of parallel permitted lanes; outer road boundaries are never expanded.
"""
import numpy as np
from scipy.spatial import cKDTree


class LaneChangeBridges:
    def __init__(self,links,allowed,max_gap=.35):
        quads=[];directions=[];seen=set()
        for key in allowed:
            row=links[key]
            for side in ('left','right'):
                other=row.get(side+'_lane_change_dst_link_idx')
                pair=frozenset((key,other))
                if (not row.get('can_move_'+side+'_lane') or other not in allowed
                        or other==key or pair in seen):continue
                seen.add(pair);target=links[other]
                a=np.asarray(row['points'],float)[:,:2];b=np.asarray(target['points'],float)[:,:2]
                a=a[np.r_[True,np.linalg.norm(np.diff(a,axis=0),axis=1)>1e-5]]
                b=b[np.r_[True,np.linalg.norm(np.diff(b,axis=0),axis=1)>1e-5]]
                if len(a)<2 or len(b)<2:continue
                arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(a,axis=0),axis=1))]
                station=np.linspace(0.,arc[-1],int(np.ceil(arc[-1]))+1)
                p=np.column_stack([np.interp(station,arc,a[:,j]) for j in (0,1)])
                direction=np.gradient(p,axis=0);direction/=np.linalg.norm(direction,axis=1)[:,None]
                v=np.diff(b,axis=0);l2=np.sum(v*v,axis=1);unit=v/np.sqrt(l2[:,None])
                t=np.clip(np.sum((p[:,None,:]-b[None,:-1,:])*v[None,:,:],axis=2)/l2,0.,1.)
                projected=b[None,:-1,:]+t[:,:,None]*v[None,:,:]
                delta=projected-p[:,None,:];distance=np.linalg.norm(delta,axis=2)
                aligned=direction@unit.T>.866
                index=np.argmin(np.where(aligned,distance,np.inf),axis=1)
                q=projected[np.arange(len(p)),index]
                separation=np.linalg.norm(q-p,axis=1)
                def half_width(r):return min(float(r.get('width_start') or 3.5),float(r.get('width_end') or 3.5))/2
                width=half_width(row)+half_width(target)
                valid=(aligned[np.arange(len(p)),index] & (separation>1.) & (separation<=width+max_gap)
                       & (np.abs(np.sum((q-p)*direction,axis=1))<=1.))
                for i in range(len(p)-1):
                    if not (valid[i] and valid[i+1]):continue
                    quad=np.array([p[i],p[i+1],q[i+1],q[i]])
                    edge=np.roll(quad,-1,axis=0)-quad
                    turn=edge[:,0]*np.roll(edge,-1,axis=0)[:,1]-edge[:,1]*np.roll(edge,-1,axis=0)[:,0]
                    if not ((turn>=-1e-8).all() or (turn<=1e-8).all()):continue
                    area=abs(np.sum(quad[:,0]*np.roll(quad[:,1],-1)-quad[:,1]*np.roll(quad[:,0],-1)))/2
                    if area<1e-5:continue
                    quads.append(quad);directions.append(direction[i]+direction[i+1])
        self.tree=None
        if quads:
            self.quads=np.array(quads);self.direction=np.array(directions)
            self.direction/=np.linalg.norm(self.direction,axis=1)[:,None]
            center=self.quads.mean(axis=1)
            self.radius=float(np.max(np.linalg.norm(self.quads-center[:,None,:],axis=2)))+1e-6
            self.tree=cKDTree(center)

    def contains(self,points,heading):
        accepted=np.zeros(len(points),dtype=bool)
        if self.tree is None or not len(points):return accepted
        neighbors=self.tree.query_ball_point(points,self.radius)
        counts=np.array([len(v) for v in neighbors]);rows=np.repeat(np.arange(len(points)),counts)
        if not len(rows):return accepted
        index=np.concatenate([v for v in neighbors if len(v)]).astype(int)
        q=self.quads[index];edge=np.roll(q,-1,axis=1)-q;delta=points[rows,None,:]-q
        cross=edge[:,:,0]*delta[:,:,1]-edge[:,:,1]*delta[:,:,0]
        inside=(cross>=-1e-8).all(axis=1)|(cross<=1e-8).all(axis=1)
        forward=np.column_stack([np.cos(heading[rows]),np.sin(heading[rows])])
        inside &= np.sum(self.direction[index]*forward,axis=1)>.707
        accepted[rows[inside]]=True
        return accepted
