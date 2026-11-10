"""Fill small metadata cracks between explicitly permitted adjacent lanes.

Centerline tubes can leave centimetre-wide holes when their nominal widths do
not exactly equal the measured separation. Local quads join only the interiors
of parallel permitted lanes; outer road boundaries are never expanded.
"""
import numpy as np
from scipy.spatial import cKDTree


class JunctionBodySurface:
    """Mapped junction pavement for body corners, not extra centerline lanes.

    Only physical intersection connectors sharing a junction with the route
    are included. Ordinary roads and a neighboring junction are never flooded
    into the surface. Footprint centers keep the original lane/heading gate.
    """
    def __init__(self,links,route_links):
        junction={k:r for k,r in links.items() if str(r.get('link_type'))=='1'}
        by_node={}
        for k,row in junction.items():
            for name in ('from_node_idx','to_node_idx'):
                node=row.get(name)
                if node:by_node.setdefault(node,[]).append(k)
        allowed=set(route_links)&junction.keys();pending=list(allowed)
        while pending:
            row=junction[pending.pop()]
            for name in ('from_node_idx','to_node_idx'):
                for k in by_node.get(row.get(name),[]):
                    if k not in allowed:allowed.add(k);pending.append(k)
        self.links=frozenset(allowed);self.tree=None;starts=[];ends=[];width=[]
        for key in sorted(allowed):
            row=junction[key];xy=np.asarray(row['points'],float)[:,:2]
            half=min(float(row.get('width_start') or 3.5),float(row.get('width_end') or 3.5))/2
            if not 1<=half<=5 or not np.isfinite(xy).all():raise ValueError('Invalid junction geometry')
            for a,b in zip(xy[:-1],xy[1:]):
                length=np.linalg.norm(b-a)
                if length<1e-5:continue
                dense=a+np.linspace(0,1,int(np.ceil(length))+1)[:,None]*(b-a)
                starts.extend(dense[:-1]);ends.extend(dense[1:]);width.extend([half]*(len(dense)-1))
        if starts:
            self.a=np.array(starts);self.v=np.array(ends)-self.a;self.l2=np.sum(self.v**2,axis=1);self.width=np.array(width)
            self.tree=cKDTree(self.a+self.v/2)

    def clearance(self,points):
        if self.tree is None or not len(points):return np.full(len(points),-np.inf)
        _,index=self.tree.query(points,k=min(16,len(self.a)))
        if index.ndim==1:index=index[:,None]
        delta=points[:,None,:]-self.a[index]
        t=np.clip(np.sum(delta*self.v[index],axis=2)/self.l2[index],0.,1.)
        distance=np.linalg.norm(self.a[index]+t[:,:,None]*self.v[index]-points[:,None,:],axis=2)
        return np.max(self.width[index]-distance,axis=1)


class LaneChangeBridges:
    @staticmethod
    def shared_boundary(row,target,side):
        """Strong map evidence that two permitted lanes share one boundary.

        Nominal lane widths may disagree with measured centerline separation
        in a bend. Reciprocal legal adjacency plus the same opposite-side
        boundary IDs identifies the lane interior without expanding its outer
        edges. Unmarked, ambiguous, opposing or unrelated pairs retain the
        original small-gap policy. As with all MGeo geometry, corrupt boundary
        IDs cannot establish physical pavement and must be fixed in the map.
        """
        opposite='right' if side=='left' else 'left'
        if (not row.get('road_id') or row.get('road_id')!=target.get('road_id')
                or row.get('opp_traffic') or target.get('opp_traffic')
                or row.get('can_move_'+side+'_lane') is not True
                or row.get(side+'_lane_change_dst_link_idx')!=target.get('idx')
                or target.get('can_move_'+opposite+'_lane') is not True
                or target.get(opposite+'_lane_change_dst_link_idx')!=row.get('idx')):return False
        def marks(r,s):
            values=r.get('lane_mark_'+s)
            if not isinstance(values,(list,tuple)):return set()
            return {v for v in values if isinstance(v,str) and v}
        shared=marks(row,side)&marks(target,opposite)
        return bool(shared and not (shared & (marks(row,opposite)|marks(target,side))))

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
                verified=self.shared_boundary(row,target,side)
                # Shared IDs are metadata, not proof of arbitrary pavement.
                # Bound each lane's width discrepancy by the existing gap
                # tolerance; never join remote centers merely sharing an ID.
                signed=np.sum((q-p)*np.column_stack([-direction[:,1],direction[:,0]]),axis=1)
                correct_side=signed>0. if side=='left' else signed<0.
                gap_limit=width+max_gap+np.where(verified&correct_side,max_gap,0.)
                valid=(aligned[np.arange(len(p)),index] & (separation>1.) & (separation<=gap_limit)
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

    def clearance(self,points,heading):
        """Signed supporting-edge margin for optimization; never expands a quad."""
        result=np.full(len(points),-np.inf)
        if self.tree is None or not len(points):return result
        neighbors=self.tree.query_ball_point(points,self.radius+1.)
        counts=np.array([len(v) for v in neighbors]);rows=np.repeat(np.arange(len(points)),counts)
        if not len(rows):return result
        index=np.concatenate([v for v in neighbors if len(v)]).astype(int)
        q=self.quads[index];edge=np.roll(q,-1,axis=1)-q;delta=points[rows,None,:]-q
        relative=q-q[:,0:1,:]
        area=np.sum(relative[:,:,0]*np.roll(relative[:,:,1],-1,axis=1)-relative[:,:,1]*np.roll(relative[:,:,0],-1,axis=1),axis=1)
        cross=edge[:,:,0]*delta[:,:,1]-edge[:,:,1]*delta[:,:,0]
        margin=np.min(np.sign(area)[:,None]*cross/np.maximum(np.linalg.norm(edge,axis=2),1e-9),axis=1)
        forward=np.column_stack([np.cos(heading[rows]),np.sin(heading[rows])])
        margin=np.where(np.sum(self.direction[index]*forward,axis=1)>.707,margin,-np.inf)
        np.maximum.at(result,rows,margin)
        return result


class EndpointBodySurface(JunctionBodySurface):
    """Short, same-direction mapped pavement beyond route link endpoints.

    A goal near a link seam can leave the front bumper on the successor lane.
    This surface applies to body samples only; it never authorizes a centerline
    on an unselected link, crosses to an opposing lane, or widens the map road.
    """
    def __init__(self,links,route_links,max_length_m=6.):
        route=list(route_links);surfaces={}
        if not route:
            super().__init__({},[]);return
        for before,key in [(True,route[0]),(False,route[-1])]:
            row=links[key];base=np.asarray(row['points'],float)[:,:2]
            if len(base)<2:continue
            edge=base[1]-base[0] if before else base[-1]-base[-2]
            if np.linalg.norm(edge)<1e-5:continue
            edge=edge/np.linalg.norm(edge)
            node=row.get('from_node_idx'if before else 'to_node_idx')
            if not node:continue
            for ident,other in links.items():
                if ident in route:continue
                if other.get('to_node_idx'if before else 'from_node_idx')!=node:continue
                xy=np.asarray(other['points'],float)[:,:2]
                if len(xy)<2 or not np.isfinite(xy).all():continue
                delta=np.diff(xy,axis=0);length=np.linalg.norm(delta,axis=1)
                if np.any(length<1e-5):continue
                tangent=delta[-1]/length[-1]if before else delta[0]/length[0]
                seam=xy[-1]-base[0]if before else xy[0]-base[-1]
                if float(tangent@edge)<=.707 or np.linalg.norm(seam)>.25:continue
                arc=np.r_[0.,np.cumsum(length)];lo=max(0.,arc[-1]-max_length_m)if before else 0.
                hi=arc[-1]if before else min(arc[-1],max_length_m)
                samples=np.unique(np.r_[lo,arc[(arc>lo)&(arc<hi)],hi])
                clipped=np.c_[np.interp(samples,arc,xy[:,0]),np.interp(samples,arc,xy[:,1])]
                surfaces[ident]=dict(other,points=clipped.tolist(),link_type='1')
        super().__init__(surfaces,list(surfaces))
