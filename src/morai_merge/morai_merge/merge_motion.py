"""Merge-only time-aligned motion checks; static/road/body checks stay intact."""
import math
from dataclasses import replace
import numpy as np
from morai_common.collision import collides,collision_mask
from morai_common.continuous_collision import _sweep_distances2
from morai_common.safety import arrival_times
from .geometry import Line
from .execution_context import proxy_ids as motion_proxy_ids
from .longitudinal_plan import speed_envelope,planned_arrival_times
from morai_navigation.speed_profile import finite_prefix_speed_limit
from morai_navigation.local_route_core import LocalRouteSelector


def merge_arrival_times(arc,speed,target,deceleration=2.):
    speed=max(0.,float(speed));target=max(.3,float(target));arc=np.asarray(arc,float)
    if speed<=target:return arrival_times(arc,speed,target)
    braking=(speed*speed-target*target)/(2*deceleration)
    return np.where(arc<=braking,(speed-np.sqrt(np.maximum(target*target,speed*speed-2*deceleration*arc)))/deceleration,
        (speed-target)/deceleration+np.maximum(0.,arc-braking)/target)


def _following_times(arc,speed,cruise,lead_gap,lead_speed,gap,horizon,deceleration):
    times=[0.];positions=[0.];v=max(0.,float(speed));step=.05
    while times[-1]<horizon+.1:
        t=times[-1];distance=lead_gap+lead_speed*t-positions[-1]
        desired=max(0.,min(cruise,lead_speed+.7*(distance-gap),lead_speed+math.sqrt(4*max(0.,distance-gap))))
        change=np.clip(desired-v,-deceleration*step,2*step);new=max(0.,v+change)
        positions.append(positions[-1]+(v+new)*.5*step);times.append(t+step);v=new
    positions=np.asarray(positions);times=np.asarray(times)
    unique=np.r_[True,np.diff(positions)>1e-9]
    if unique.sum()<2:return np.where(arc<=0.,0.,horizon+1.+arc/.3)
    return np.where(arc<=positions[-1],np.interp(arc,positions[unique],times[unique]),
        times[-1]+np.maximum(0.,arc-positions[-1])/max(v,.3))


def timed_motion_hits(path,pose,objects,cfg,target,*,following=False,gap_m=3.,future_cruise_mps=None):
    """Swept ego body in each actor's moving frame, including uncertainty.

    Relative endpoint-corner hulls and the original polygon distance routine
    cover intervals, including a fast actor passing between ego samples.
    Forecast uncertainty grows with each interval's time, never at time zero.
    """
    xy=np.asarray(path['xy']);yaw=np.asarray(path['yaw']);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    next_index=np.r_[np.arange(1,len(xy)),len(xy)-1]
    front=cfg.front+cfg.margin;rear=cfg.rear+cfg.margin;width=cfg.half_width+cfg.margin
    forward=np.c_[np.cos(yaw),np.sin(yaw)];left=np.c_[-forward[:,1],forward[:,0]]
    corners=xy[:,None,:]+forward[:,None,:]*np.array([front,front,-rear,-rear])[None,:,None]
    corners+=left[:,None,:]*np.array([width,-width,-width,width])[None,:,None]
    angle=np.abs((yaw[next_index]-yaw+math.pi)%(2*math.pi)-math.pi)
    radius=math.hypot(max(front,rear),width);result=np.zeros(len(xy),bool)
    horizon=max(3.5,max(float(pose[3]),float(target))/2.+.5)
    lead=None
    if following:
        line=Line(xy);ego=line.project(pose[:2]).station
        for ob in objects:
            center=np.mean(ob['polygon'],axis=0);p=line.project(center)
            if abs(p.lateral)>1.75 or p.station<=ego:continue
            tangent=np.array([math.cos(p.heading),math.sin(p.heading)])
            speed=float(np.asarray(ob['velocity'])@tangent)
            if speed<-.5:continue
            distance=min(line.project(v).station for v in ob['polygon'])-ego-cfg.front
            if distance>0 and(lead is None or distance<lead[0]):lead=(distance,max(0.,speed))
    envelopes=([(fast,speed_envelope(path,cfg,future_cruise_mps,fast)[1])for fast in (False,True)]
        if future_cruise_mps is not None else [(False,None)])
    for fast,envelope,deceleration in [(fast,envelope,d)for fast,envelope in envelopes for d in (2.,6.)]:
        times=(planned_arrival_times(arc,envelope,pose[3],target,horizon,deceleration,lead,gap_m,fast)
            if envelope is not None else _following_times(arc,pose[3],target,lead[0],lead[1],gap_m,horizon,deceleration)
            if lead is not None else merge_arrival_times(arc,pose[3],target,deceleration))
        dt=times[next_index]-times
        for ob in objects:
            velocity=np.asarray(ob['velocity']);relative=corners-velocity[None,None,:]*times[:,None,None]
            directional=ob.get('merge_direction_verified',False)
            sigma=ob.get('velocity_uncertainty',0.)
            if directional and sigma>0.:
                # Bound the speed-error segment at EACH timestamp inside the
                # ego's endpoint rectangle. This retains eight sweep corners
                # and never applies future longitudinal error at time zero.
                direction=velocity/np.linalg.norm(velocity)
                longitudinal=sigma*times*np.abs(forward@direction)
                lateral=sigma*times*np.abs(left@direction)
                relative=relative+forward[:,None,:]*np.array([1.,1.,-1.,-1.])[None,:,None]*longitudinal[:,None,None]
                relative=relative+left[:,None,:]*np.array([1.,-1.,-1.,1.])[None,:,None]*lateral[:,None,None]
            swept=np.concatenate([relative,relative[next_index]],axis=1)
            chord=np.linalg.norm((xy[next_index]-xy)-velocity[None,:]*dt[:,None],axis=1)
            rotation=radius*(1-np.cos(angle/2))+.5*chord*np.tan(angle/4)
            growth=(.05 if directional else sigma)+abs(ob.get('turn_rate',0.))*np.linalg.norm(ob['size'][:2])/2
            clearance=ob.get('extra_padding',0.)+max(0.,.15-np.min(ob['size'][:2])/2)
            clearance=clearance+growth*times[next_index]+rotation+.5*dt*dt
            polygon=ob['polygon']
            lo=polygon.min(axis=0);hi=polygon.max(axis=0)
            nearby=np.all(swept.max(axis=1)+clearance[:,None]>=lo,axis=1)
            nearby&=np.all(swept.min(axis=1)-clearance[:,None]<=hi,axis=1)
            nearby&=times<=horizon
            indices=np.flatnonzero(nearby)
            if len(indices):
                distances=_sweep_distances2(swept[indices],polygon)
                result[indices[distances<=clearance[indices]**2+1e-18]]=True
    return result


class MergeMotionValidator:
    def __init__(self,base):
        self.base=base;self.enabled=False;self.target_mps=60/3.6;self.following=False;self.follow_gap_m=3.
        self.directional_ids=set()
        self.future_cruise_mps=None
        self.rear_yield_admission=False
        self.rear_wait_ramp=False
        self.committed_tracking=False

    def finite_prefix_speed(self,path,pose,limit):
        if self.rear_wait_ramp:
            # A rolling ramp continuation has checked road beyond the old
            # provisional waiting line. Use the existing nominal 2m/s² brake
            # capability, retaining the actual checked end and front reserve.
            return finite_prefix_speed_limit(path['xy'],pose,limit,self.cfg.front,.35,2.)
        return self.base.finite_prefix_speed(path,pose,limit)

    def future_moving(self,moving,pose):
        if not self.rear_yield_admission:return moving
        forward=np.array([math.cos(pose[2]),math.sin(pose[2])])
        # Rear swept regions already gate entry while keeping ramp speed.
        # Once committed, do not brake for a hypothetical future rear contact.
        # Every current body, static obstacle and forward moving body remains.
        return [ob for ob in moving if float((ob['center'][:2]-pose[:2])@forward)>=0.]
    def __getattr__(self,name):return getattr(self.base,name)
    def validate(self,path,pose,objects):
        if not self.enabled:return self.base.validate(path,pose,objects)
        moving,static=self._parts(objects)
        if self.committed_tracking and isinstance(self.base,LocalRouteSelector):
            valid,reason=self.base.validate(path,pose,static,tracking_entry_limits=(1.,.25))
        else:
            valid,reason=self.base.validate(path,pose,static)
        if not valid:return valid,reason
        # This checks one current body, with no unsampled path interval.
        # cfg.step is a path-sampling reserve, not extra physical body width.
        if collides(pose[None,:2],pose[None,2],moving,replace(self.cfg,step=0.)):
            return False,'CURRENT_BODY_OCCUPIED'
        future=self.future_moving(moving,pose)
        if future and timed_motion_hits(path,pose,future,self.cfg,self.target_mps,
                following=self.following,gap_m=self.follow_gap_m,future_cruise_mps=self.future_cruise_mps).any():
            return False,'MERGE_PREDICTED_BODY_COLLISION'
        return True,'MERGE_TIME_ALIGNED_VALIDATED'

    def checked_prefix(self,path,pose,objects):
        moving,static=self._parts(objects)
        hits=collision_mask(path['xy'],path['yaw'],static,self.cfg)
        future=self.future_moving(moving,pose)
        if future:hits|=timed_motion_hits(path,pose,future,self.cfg,self.target_mps,
            following=self.following,gap_m=self.follow_gap_m,future_cruise_mps=self.future_cruise_mps)
        indices=np.flatnonzero(hits)
        if not len(indices)or indices[0]<3:return None
        stop=int(indices[0]);prefix=dict(path,xy=path['xy'][:stop],yaw=path['yaw'][:stop],terminal=False)
        return prefix if self.validate(prefix,pose,objects)[0]else None

    def entry_gap_clear(self,path,pose,objects,transition_m,gap_m):
        """Extra longitudinal gap during lateral entry, after full validation.

        Keep physical lateral width: inflating all directions would incorrectly
        turn a car in the parallel mainline into a blocker on the ramp itself.
        """
        moving,_=self._parts(objects)
        cfg=replace(self.cfg,front=self.cfg.front+gap_m,rear=self.cfg.rear+gap_m)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path['xy'],axis=0),axis=1))]
        hits=timed_motion_hits(path,pose,moving,cfg,self.target_mps,
            following=self.following,gap_m=self.follow_gap_m,future_cruise_mps=self.future_cruise_mps)
        return not bool(hits[arc<=transition_m+self.cfg.front+1.].any())

    def _parts(self,objects):
        moving=[];static=[]
        for ob in objects:
            if np.linalg.norm(ob.get('velocity',[0.,0.]))>.1:
                moving.append(dict(ob,merge_direction_verified=ob.get('merge_direction_verified',
                    0x40000000<=ob['id']<0x60000000 or ob['id']in self.directional_ids)))
            else:static.append(ob)
        return moving,static
