"""Pose-anchored lane-change geometry; callers retain every execution check."""
import math
import numpy as np
from .geometry import Line,angle_delta


def connector(target,pose,remaining_to_merge_end,*,duration_s=3.5,step=.25,goal=None,allow_aligned=False,
              horizon_m=240.,acceleration_mps2=0.,cruise_mps=None):
    pose=np.asarray(pose,float)
    if pose.shape!=(4,)or not np.isfinite(pose).all()or pose[3]<-.05:raise ValueError('Invalid connector pose')
    pose=pose.copy();pose[3]=max(0.,pose[3])
    at=target.project(pose[:2],unique=True)
    if not (0. if allow_aligned else .3)<=abs(at.lateral)<=6.:raise ValueError('Not one adjacent lane')
    difference=angle_delta(pose[2],at.heading)
    if abs(difference)>.35:raise ValueError('Connector heading mismatch')
    length=max(20.,pose[3]*duration_s)
    if length+5.>remaining_to_merge_end:raise ValueError('No room to complete merge')
    if not math.isfinite(acceleration_mps2)or not 0<=acceleration_mps2<=2.:
        raise ValueError('Invalid connector acceleration')
    if acceleration_mps2 and cruise_mps is not None:
        if not math.isfinite(cruise_mps)or not 0<cruise_mps<=110./3.6:raise ValueError('Invalid connector cruise')
        t=min(duration_s,max(0.,cruise_mps-pose[3])/acceleration_mps2)
        planned=pose[3]*duration_s+acceleration_mps2*(t*duration_s-.5*t*t)
        length=max(length,min(planned,remaining_to_merge_end-5.))
    available=target.length-at.station
    if available<length+5.:raise ValueError('Target reference is too short')
    # Include the actual merge node and a checked overlap for a smooth handoff
    # to the unchanged global route. A local plan supports at most 1000 poses.
    horizon=min(horizon_m,available,max(80.,remaining_to_merge_end+30.,horizon_m if horizon_m>240. else 0.))
    terminal=False
    if goal is not None:
        end=target.project(goal,unique=True)
        if end.distance<=.25 and length+1.<end.station-at.station<=horizon:
            horizon=end.station-at.station;terminal=True
    arc=np.linspace(0.,horizon,int(math.ceil(horizon/step))+1)
    baseline=np.array([target.at(at.station+s)[:2]for s in arc])
    yaw=np.unwrap(np.array([target.heading(at.station+s)for s in arc]))
    u=np.clip(arc/length,0.,1.)
    fade=1-10*u**3+15*u**4-6*u**5
    slope=math.tan(difference)
    offset=at.lateral*fade+slope*length*(u-6*u**3+8*u**4-3*u**5)
    xy=baseline+offset[:,None]*np.c_[-np.sin(yaw),np.cos(yaw)]
    xy+=(pose[:2]-xy[0])*fade[:,None]
    if terminal:xy[-1]=goal[:2]
    yaw=np.unwrap(np.arctan2(np.gradient(xy[:,1]),np.gradient(xy[:,0])))
    ds=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    if np.any(ds<1e-5)or len(xy)>1000:raise ValueError('Invalid merge connector sampling')
    return dict(xy=xy,yaw=yaw,global_follow=False,transition_m=length,
                terminal=terminal,merge_target_station=at.station+length)


def crop_committed(path,pose):
    xy=path['xy'];i=int(np.argmin(np.linalg.norm(xy-np.asarray(pose[:2]),axis=1)))
    begin=max(0,i-1)
    if len(xy)-begin<3:raise ValueError('Merge committed path exhausted')
    return dict(path,xy=xy[begin:].copy(),yaw=path['yaw'][begin:].copy())


def tracking_margin(path,pose,prediction_s=.2):
    """Watch the existing entry bounds before telemetry/control delay uses them."""
    xy=np.asarray(path['xy']);pose=np.asarray(pose)
    index=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)))
    distance=float(np.linalg.norm(xy[index]-pose[:2]))
    heading=abs(angle_delta(float(path['yaw'][index]),float(pose[2])))
    delta=np.diff(xy,axis=0);length2=np.sum(delta*delta,axis=1)
    u=np.clip(np.sum((pose[:2]-xy[:-1])*delta,axis=1)/length2,0.,1.)
    errors=pose[:2]-xy[:-1]-u[:,None]*delta;i=int(np.argmin(np.linalg.norm(errors,axis=1)))
    lateral=abs(float(delta[i,0]*errors[i,1]-delta[i,1]*errors[i,0]))/math.sqrt(float(length2[i]))
    projected=lateral+max(0.,float(pose[3]))*math.sin(min(heading,math.pi/2))*prediction_s
    return dict(entry_distance_m=distance,heading_error_rad=heading,lateral_error_m=lateral,
        projected_lateral_error_m=projected,prediction_s=prediction_s,
        refresh=bool(distance>.30 or heading>.12 or projected>.30))


def body_entered_lane(target,pose,width,cfg):
    """Actual padded body intrusion, rather than movement away from a lane."""
    pose=np.asarray(pose,float);f=np.array([math.cos(pose[2]),math.sin(pose[2])])
    left=np.array([-f[1],f[0]])
    lateral=[target.project(pose[:2]+x*f+y*left).lateral
        for x in (-cfg.rear-cfg.margin,cfg.front+cfg.margin)
        for y in (-cfg.half_width-cfg.margin,cfg.half_width+cfg.margin)]
    return min(lateral)<=width/2 and max(lateral)>=-width/2
