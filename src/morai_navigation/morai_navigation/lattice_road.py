"""MGeo route lanes and explicitly permitted direct neighbors, not all map roads."""
import json
import numpy as np
from scipy.spatial import cKDTree
from .road_corridor import LaneChangeBridges


class LatticeRoad:
    def __init__(self,rows,link_ids,allow_adjacent=True):
        links={r['idx']:r for r in rows if not r.get('lazy_init') and not r.get('opp_traffic')}
        allowed=set(link_ids)
        if not allowed or not allowed<=links.keys():raise ValueError('Route contains unknown physical links')
        if allow_adjacent:
            route=set(allowed)
            for side in ('left','right'):
                pool={links[key].get(side+'_lane_change_dst_link_idx') for key in route}&links.keys()
                seeds={links[key].get(side+'_lane_change_dst_link_idx') for key in route
                       if links[key].get('can_move_'+side+'_lane')}&pool
                # A lane-change flag controls entry, not whether the same lane
                # ceases to exist at the next connector. Follow only connected,
                # explicitly adjacent continuations of a permitted entry lane.
                by_start={};by_end={}
                for key in pool:
                    row=links[key]
                    if row.get('from_node_idx'):by_start.setdefault(row['from_node_idx'],[]).append(key)
                    if row.get('to_node_idx'):by_end.setdefault(row['to_node_idx'],[]).append(key)
                pending=list(seeds);connected=set(seeds)
                while pending:
                    row=links[pending.pop()]
                    following=by_start.get(row.get('to_node_idx'),[])+by_end.get(row.get('from_node_idx'),[])
                    for key in following:
                        if key not in connected:connected.add(key);pending.append(key)
                allowed.update(connected)
        self.allowed_links=frozenset(allowed)
        self.bridges=LaneChangeBridges(links,allowed)
        starts=[];ends=[];widths=[]
        for key in allowed:
            row=links[key];xy=np.asarray(row['points'],float)[:,:2]
            width=min(float(row.get('width_start') or 3.5),float(row.get('width_end') or 3.5))/2
            if not 1<=width<=5 or not np.isfinite(xy).all():raise ValueError('Invalid lane geometry/width')
            for a,b in zip(xy[:-1],xy[1:]):
                length=np.linalg.norm(b-a)
                if length<1e-5:continue
                t=np.linspace(0,1,int(np.ceil(length))+1);dense=a+t[:,None]*(b-a)
                starts.extend(dense[:-1]);ends.extend(dense[1:]);widths.extend([width]*(len(dense)-1))
        if not starts:raise ValueError('No drivable lane segments')
        self.a=np.array(starts);self.v=np.array(ends)-self.a;self.l2=np.sum(self.v**2,axis=1)
        self.width=np.array(widths);self.direction=self.v/np.sqrt(self.l2[:,None])
        self.tree=cKDTree(self.a+self.v/2)

    def contains(self,footprints,yaw):
        footprints=np.asarray(footprints);yaw=np.asarray(yaw)
        if len(yaw)>5:
            index=np.unique(np.linspace(0,len(yaw)-1,5).astype(int))
            if not self._contains_full(footprints[index],yaw[index]):return False
        return self._contains_full(footprints,yaw)

    def _contains_full(self,footprints,yaw):
        points=np.asarray(footprints).reshape(-1,2)
        heading=np.repeat(yaw,np.asarray(footprints).shape[1])
        _,index=self.tree.query(points,k=min(16,len(self.a)))
        if index.ndim==1:index=index[:,None]
        delta=points[:,None,:]-self.a[index]
        t=np.clip(np.sum(delta*self.v[index],axis=2)/self.l2[index],0,1)
        distance=np.linalg.norm(self.a[index]+t[:,:,None]*self.v[index]-points[:,None,:],axis=2)
        forward=np.column_stack([np.cos(heading),np.sin(heading)])
        aligned=np.sum(self.direction[index]*forward[:,None,:],axis=2)>.707
        inside=np.any((distance<=self.width[index])&aligned,axis=1)
        missing=np.flatnonzero(~inside)
        if len(missing):inside[missing]=self.bridges.contains(points[missing],heading[missing])
        return bool(inside.all())
