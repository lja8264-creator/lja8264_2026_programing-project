"""Find converging same-direction lanes from map topology and route geometry.

Parallel proximity alone is never sufficient. A common physical successor node,
continuous parallel approach and a route-supported downstream lane are required.
"""
from dataclasses import dataclass
import math
import numpy as np
from .geometry import Line,joined,angle_delta


@dataclass(frozen=True)
class Section:
    key: str
    start_s: float
    end_s: float
    ramp_link: str
    target_link: str
    downstream_route_lane: str
    target: Line
    width: float
    adjacent_distance_m: float

    def report(self):
        return dict(key=self.key,start_s=self.start_s,end_s=self.end_s,ramp_link=self.ramp_link,
                    target_link=self.target_link,downstream_route_lane=self.downstream_route_lane,
                    target_width_m=self.width,adjacent_distance_m=self.adjacent_distance_m)


class MergeMap:
    def __init__(self,rows,*,max_parallel_distance_m=6.,minimum_parallel_m=25.,
                 preview_m=180.,heading_tolerance_rad=math.radians(25.)):
        self.rows={r['idx']:r for r in rows if not r.get('lazy_init')and not r.get('opp_traffic')}
        self.lines={};self.incoming={};self.outgoing={};self.rejections=[]
        self.max_distance=max_parallel_distance_m;self.minimum_parallel=minimum_parallel_m
        self.preview=preview_m;self.heading_tolerance=heading_tolerance_rad
        self.downstream_preview=preview_m
        for key,row in self.rows.items():
            try:self.lines[key]=Line(row['points'])
            except (ValueError,KeyError):continue
            self.incoming.setdefault(row['to_node_idx'],[]).append(key)
            self.outgoing.setdefault(row['from_node_idx'],[]).append(key)

    def _upstream(self,key):
        chain=[self.rows[key]];seen={key};length=self.lines[key].length
        while length<self.preview+100.:
            row=chain[0];line=self.lines[row['idx']];choices=[]
            for other in self.incoming.get(row['from_node_idx'],[]):
                if other in seen:continue
                p=self.lines[other]
                if np.linalg.norm(p.at(p.length)-line.at(0.))>.75:continue
                error=abs(angle_delta(p.heading(p.length-.01),line.heading(0.)))
                if error<self.heading_tolerance:choices.append((error,other))
            choices.sort()
            if not choices or len(choices)>1 and choices[1][0]-choices[0][0]<math.radians(5.):break
            other=choices[0][1];chain.insert(0,self.rows[other]);seen.add(other);length+=self.lines[other].length
        return chain

    def _route_lane(self,route,end_s):
        if route.length-end_s<1.:raise ValueError('Insufficient route after merge')
        s=min(route.length,end_s+30.);point=route.at(s);heading=route.heading(s);ranked=[]
        for key,line in self.lines.items():
            p=line.project(point)
            if (p.distance<=1.5 and abs(p.height-point[2])<=2.
                    and abs(angle_delta(p.heading,heading))<math.radians(15.)):
                ranked.append((p.distance,key))
        ranked.sort()
        if not ranked or len(ranked)>1 and ranked[1][0]-ranked[0][0]<.25:
            raise ValueError('Ambiguous downstream route lane')
        return ranked[0][1]

    def _downstream(self,key):
        chain=[self.rows[key]];seen={key};length=self.lines[key].length
        while length<self.downstream_preview:
            row=chain[-1];line=self.lines[row['idx']];choices=[]
            for other in self.outgoing.get(row['to_node_idx'],[]):
                if other in seen:continue
                p=self.lines[other]
                if np.linalg.norm(line.at(line.length)-p.at(0.))>.75:continue
                error=abs(angle_delta(line.heading(line.length-.01),p.heading(0.)))
                if error<self.heading_tolerance:choices.append((error,other))
            choices.sort()
            if not choices or len(choices)>1 and choices[1][0]-choices[0][0]<math.radians(5.):break
            other=choices[0][1];chain.append(self.rows[other]);seen.add(other);length+=self.lines[other].length
        return chain

    def sections(self,route,link_ids):
        found=[];cursor=0.;self.rejections=[]
        for ramp_id,out_id in zip(link_ids,link_ids[1:]):
            if ramp_id not in self.lines or out_id not in self.lines:continue
            ramp=self.rows[ramp_id];out=self.rows[out_id];node=ramp['to_node_idx']
            if node!=out['from_node_idx']:continue
            end=route.project(self.lines[ramp_id].at(self.lines[ramp_id].length),previous=cursor,forward=route.length)
            if end.distance>1.5:continue
            cursor=end.station
            candidates=[]
            for other in self.incoming.get(node,[]):
                if other==ramp_id:continue
                a=self.lines[ramp_id];b=self.lines[other]
                if abs(angle_delta(a.heading(a.length-.1),b.heading(b.length-.1)))>self.heading_tolerance:continue
                try:
                    target_in=joined(self._upstream(other));ramp_in=joined(self._upstream(ramp_id))
                    target_out=self.lines[out_id]
                    if abs(angle_delta(b.heading(b.length-.1),target_out.heading(0.)))>self.heading_tolerance:continue
                    target=joined(self._upstream(other)+self._downstream(out_id))
                    width=min(float(self.rows[other]['width_start']),float(self.rows[other]['width_end']))
                    if not 2.5<=width<=5.:continue
                    span=min(self.preview,ramp_in.length,end.station)
                    stations=np.arange(max(0.,ramp_in.length-span),ramp_in.length+.01,1.)
                    near=[];separated=[]
                    for s in stations:
                        point=ramp_in.at(s);p=target_in.project(point)
                        aligned=abs(angle_delta(ramp_in.heading(s),p.heading))<=self.heading_tolerance
                        near.append(aligned and p.distance<=self.max_distance and abs(point[2]-p.height)<=2.)
                        separated.append(p.distance if aligned and 2.5<=p.distance<=self.max_distance else 0.)
                    # A sustained distinct parallel lane must lead all the way
                    # into the shared endpoint. A crossing/brief tangent fails.
                    begin=len(near)-1
                    while begin>0 and near[begin-1]:begin-=1
                    distinct=[v for v in separated[begin:]if v>0.]
                    if len(distinct)<self.minimum_parallel:continue
                    start=max(0.,end.station-(ramp_in.length-stations[begin]))
                    candidates.append((float(np.median(distinct)),other,target,width,start))
                except (ValueError,KeyError,TypeError):continue
            if not candidates:continue
            candidates.sort(key=lambda x:x[0])
            try:
                if len(candidates)>1 and candidates[1][0]-candidates[0][0]<.5:
                    raise ValueError('Ambiguous immediately adjacent lane')
                distance,key,target,width,start=candidates[0]
                downstream=self._route_lane(route,end.station)
                found.append(Section(f'{ramp_id}->{out_id}@{end.station:.2f}',start,end.station,
                                     ramp_id,key,downstream,target,width,distance))
            except ValueError as e:self.rejections.append(dict(ramp_link=ramp_id,reason=str(e)))
        return sorted(found,key=lambda s:s.start_s)
