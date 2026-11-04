"""Bounded hybrid-A* bicycle parking planner and signed-direction follower."""
import heapq
import math
import time
from dataclasses import dataclass
import cv2
import numpy as np
from .parking_grid import rotation


def wrap(angle):return (angle+math.pi)%(2*math.pi)-math.pi


def integrate(pose,steering,distance,wheelbase,step=.1):
    pose=np.asarray(pose,float).copy();result=[];count=max(1,math.ceil(abs(distance)/step));ds=distance/count
    curvature=math.tan(steering)/wheelbase
    for _ in range(count):
        if abs(curvature)<1e-8:pose[:2]+=ds*np.array([math.cos(pose[2]),math.sin(pose[2])])
        else:
            end=pose[2]+ds*curvature
            pose[:2]+=[(math.sin(end)-math.sin(pose[2]))/curvature,(-math.cos(end)+math.cos(pose[2]))/curvature]
            pose[2]=wrap(end)
        result.append(pose.copy())
    return np.array(result)


@dataclass
class ParkingPath:
    poses: np.ndarray
    directions: np.ndarray
    cost: float


def reverse_connections(start,goal,vehicle):
    """Reverse CSC connectors followed by 1.5 m straight final alignment."""
    final_goal=goal.copy();goal=goal.copy()
    goal[:2]+=1.5*np.array([math.cos(goal[2]),math.sin(goal[2])])
    radius=vehicle.wheelbase/math.tan(vehicle.max_steer);options=[]
    travel_start=start[2]+math.pi;travel_goal=goal[2]+math.pi
    left=lambda a:np.array([-math.sin(a),math.cos(a)])
    def angle(sign,a,b):
        difference=wrap(b-a)
        return 0. if abs(difference)<1e-8 else (sign*difference)%(2*math.pi)
    for first in (-1,1):
        for last in (-1,1):
            c1=start[:2]+first*radius*left(travel_start)
            c2=goal[:2]+last*radius*left(travel_goal);delta=c2-c1;distance=np.linalg.norm(delta)
            if distance<1e-7:continue
            unit=delta/distance;perp=np.array([-unit[1],unit[0]]);product=first*last
            cosine=radius*(1-product)/distance
            if cosine>1.+1e-8:continue
            cosine=min(1.,cosine)
            for branch in (-1,1):
                normal=cosine*unit+branch*math.sqrt(max(0.,1-cosine*cosine))*perp
                p1=c1+radius*normal;p2=c2+radius*product*normal
                tangent=first*np.array([-normal[1],normal[0]])
                if (p2-p1)@tangent< -1e-7:continue
                first_normal=(start[:2]-c1)/radius;last_normal=(goal[:2]-c2)/radius
                a=angle(first,math.atan2(first_normal[1],first_normal[0]),math.atan2(normal[1],normal[0]))
                b=angle(last,math.atan2((product*normal)[1],(product*normal)[0]),math.atan2(last_normal[1],last_normal[0]))
                lengths=(radius*a,float(np.linalg.norm(p2-p1)),radius*b)
                if sum(lengths)+1.5>max(15.,3*np.linalg.norm(final_goal[:2]-start[:2])):continue
                options.append((sum(lengths)+1.5,first,last,lengths))
    for length,first,last,lengths in sorted(options):
        pose=start.copy();segments=[]
        for turn,distance in zip((first,0,last),lengths):
            if distance<1e-6:continue
            segment=integrate(pose,-turn*vehicle.max_steer,-distance,vehicle.wheelbase)
            segments.extend(segment);pose=segment[-1]
        segment=integrate(pose,0.,-1.5,vehicle.wheelbase);segments.extend(segment);pose=segment[-1]
        if segments and np.linalg.norm(pose[:2]-final_goal[:2])<.02 and abs(wrap(pose[2]-final_goal[2]))<.01:
            yield np.array(segments),length


def slot_goals(corners,observed_edges,vehicle,ego):
    p=np.asarray(corners,float);axis=(p[1]-p[0])+(p[2]-p[3]);axis/=np.linalg.norm(axis)
    ends=[(p[0]+p[3])/2,(p[1]+p[2])/2]
    entrances=([0] if not observed_edges[3] else [1] if not observed_edges[1] else [0,1])
    entrances.sort(key=lambda i:np.linalg.norm(ends[i]-ego[:2]))
    center=p.mean(axis=0);goals=[]
    for entrance in entrances:
        outward=-axis if entrance==0 else axis
        yaw=math.atan2(outward[1],outward[0])
        # MORAI reference is rear axle; center the whole body within the bay.
        target=center-outward*(vehicle.front-vehicle.rear)/2
        pose=np.r_[target,yaw]
        if all(cv2.pointPolygonTest(p.astype(np.float32),tuple(c.astype(float)),True)>=0
               for c in vehicle.footprint(pose)):
            goals.append((pose,ends[entrance]))
    return goals


def hybrid_parking(start,goal,grid,vehicle,max_seconds=2.,max_expansions=15000):
    """Unknown cells are blocked, full footprint and gear are search state."""
    start=np.asarray(start,float);goal=np.asarray(goal,float);vehicle.validate()
    if not grid.pose_clear(start,vehicle) or not grid.pose_clear(goal,vehicle):return None
    started=time.monotonic();sequence=0
    def key(p,d):return (round(p[0]/.3),round(p[1]/.3),round(wrap(p[2])/math.radians(10)),d)
    def heuristic(p):return float(np.linalg.norm(p[:2]-goal[:2]))+.2*vehicle.wheelbase*abs(wrap(p[2]-goal[2]))
    nodes=[dict(p=start,d=1,cost=0.,parent=None,segment=None)];queue=[(heuristic(start),sequence,0)];best={key(start,1):0.}
    def finish(index,tail=None):
        n=nodes[index];chain=[]
        while n['parent'] is not None:
            chain.append((n['segment'],n['d']));n=nodes[n['parent']]
        chain.reverse()
        if tail is not None:chain.append((tail,-1))
        poses=[start];directions=[chain[0][1] if chain else -1]
        for segment,direction in chain:
            poses.extend(segment);directions.extend([direction]*len(segment))
        return ParkingPath(np.array(poses),np.array(directions),nodes[index]['cost'])
    for iteration in range(max_expansions):
        if not queue or time.monotonic()-started>max_seconds:return None
        _,_,index=heapq.heappop(queue);n=nodes[index];p=n['p']
        if n['cost']>best.get(key(p,n['d']),math.inf)+1e-6:continue
        if iteration%5==0:
            for tail,length in reverse_connections(p,goal,vehicle):
                if time.monotonic()-started>max_seconds:return None
                if grid.sweep_clear(np.vstack((p,tail)),vehicle):
                    result=finish(index,tail);result.cost+=length*1.15;return result
        if (n['d']==-1 and np.linalg.norm(p[:2]-goal[:2])<.24 and abs(wrap(p[2]-goal[2]))<math.radians(8)):
            return finish(index)
        for direction in (-1,1):
            for steering in (-vehicle.max_steer,0.,vehicle.max_steer):
                segment=integrate(p,steering,.6*direction,vehicle.wheelbase)
                if not grid.sweep_clear(np.vstack((p,segment)),vehicle):continue
                end=segment[-1];cost=n['cost']+.6*(1.15 if direction<0 else 1.)+.08*abs(steering)/vehicle.max_steer
                if direction!=n['d']:cost+=1.4
                k=key(end,direction)
                if cost>=best.get(k,math.inf)-1e-6:continue
                best[k]=cost;sequence+=1;nodes.append(dict(p=end,d=direction,cost=cost,parent=index,segment=segment))
                heapq.heappush(queue,(cost+heuristic(end),sequence,len(nodes)-1))
    return None


class ParkingFollower:
    def __init__(self,path,vehicle):
        self.path=path;self.vehicle=vehicle;self.index=0;self.gear=None;self.stopped_since=None

    def command(self,pose,speed,measured_gear,now):
        p=np.asarray(pose,float);path=self.path
        end=len(path.poses)-1
        # A gear cusp is a segment endpoint: do not jump across it at a crossing.
        boundary=self.index
        while boundary<end and path.directions[boundary+1]==path.directions[self.index]:boundary+=1
        candidates=np.arange(self.index,min(boundary+1,self.index+35))
        self.index=int(candidates[np.argmin(np.linalg.norm(path.poses[candidates,:2]-p[:2],axis=1))])
        remaining=float(np.linalg.norm(path.poses[boundary,:2]-p[:2]))
        if boundary<end and remaining<.23:
            if abs(speed)<.05:
                if self.stopped_since is None:self.stopped_since=now
                if now-self.stopped_since>=.35:self.index=boundary+1;self.stopped_since=None
            else:self.stopped_since=None
            return dict(speed_mps=0.,steering_rad=0.,gear=2 if path.directions[self.index]<0 else 4,stop=True,done=False,reason='GEAR_CUSP_STOP')
        if self.index>=end-3 and np.linalg.norm(p[:2]-path.poses[-1,:2])<.05 and abs(wrap(p[2]-path.poses[-1,2]))<math.radians(4):
            return dict(speed_mps=0.,steering_rad=0.,gear=1 if abs(speed)<.05 else measured_gear,stop=True,done=abs(speed)<.05,reason='PARKED')
        direction=int(path.directions[self.index]);gear=2 if direction<0 else 4
        if measured_gear!=gear:
            return dict(speed_mps=0.,steering_rad=0.,gear=gear if abs(speed)<.05 else measured_gear,stop=True,done=False,reason='WAIT_GEAR_ACK')
        target_index=self.index
        distance=0.
        while target_index<boundary and distance<.75:
            distance+=np.linalg.norm(path.poses[target_index+1,:2]-path.poses[target_index,:2]);target_index+=1
        target=path.poses[target_index];local=(target[:2]-p[:2])@rotation(p[2])
        cross_track=np.linalg.norm(path.poses[self.index,:2]-p[:2])
        if cross_track>.7 or abs(wrap(path.poses[self.index,2]-p[2]))>math.radians(35):
            return dict(speed_mps=0.,steering_rad=0.,gear=gear,stop=True,done=False,reason='TRACKING_ERROR')
        steering=math.atan2(2*self.vehicle.wheelbase*local[1],max(.25,float(local@local)))
        steering+=direction*.2*wrap(target[2]-p[2])
        steering=float(np.clip(steering,-self.vehicle.max_steer,self.vehicle.max_steer))
        velocity=min(.5,max(.12,remaining*.6))
        return dict(speed_mps=velocity,steering_rad=steering,gear=gear,stop=False,done=False,reason='REVERSE' if direction<0 else 'APPROACH')
