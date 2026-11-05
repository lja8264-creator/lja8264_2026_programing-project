"""Bounded forward pose primitives for a stopped, tightly blocked SIM vehicle.

Map-frame SI. No ROS or commands. Ordinary road/body/motion checks remain
mandatory; this path is explicitly speed-limited at both producers/consumers.
"""
import math
from dataclasses import replace
import numpy as np
from scipy.interpolate import BPoly
from morai_common.collision import trajectory_collides,collision_mask
from .lattice_core import vehicle_samples,projection
from .lattice_inspection import resample_curve
from .turn_connector import bounded_curvature
from .follower_core import Follower
from .plan_contract import RECOVERY_TARGET_MPS,RECOVERY_TRACKING_BUFFER_M


def _primitives(pose,curvature,angle,hold,sign,step):
    xy=[np.asarray(pose[:2],float).copy()];yaw=[float(pose[2])]
    for k,distance in ((sign*curvature,angle/curvature),(0.,hold),(-sign*curvature,angle/curvature)):
        for ds in np.diff(np.linspace(0.,distance,max(1,int(math.ceil(distance/step)))+1)):
            heading=yaw[-1];end=heading+k*ds
            delta=(ds*np.array([math.cos(heading),math.sin(heading)]) if abs(k)<1e-8 else
                np.array([(math.sin(end)-math.sin(heading))/k,(math.cos(heading)-math.cos(end))/k]))
            xy.append(xy[-1]+delta);yaw.append(end)
    return np.asarray(xy),np.unwrap(yaw)


def _rollout_clear(xy,pose,objects,road,cfg,pursuit,initial_curvature):
    """Check the configured follower at the low target, including its slew.

    The model uses the active SIM profile's 1 m/s² acceleration ceiling. The
    separate latest-input controller preview is still required by the adapter.
    """
    follower=Follower(np.c_[xy,np.zeros(len(xy)),np.zeros(len(xy))],50.,sign=1.,terminal=False,
        wheelbase=pursuit.wheelbase,max_steer=math.degrees(pursuit.max_steer_rad),command_limit=pursuit.command_limit,
        curvature_lookahead=pursuit.curvature_lookahead,turn_preview_angle=pursuit.turn_preview_angle,
        minimum_lookahead=pursuit.minimum_lookahead,steering_rate_per_second=pursuit.steering_rate_per_second,
        lookahead_base_m=pursuit.lookahead_base_m,lookahead_time_s=pursuit.lookahead_time_s,
        maximum_lookahead_m=pursuit.maximum_lookahead_m,minimum_lookahead_time_s=pursuit.minimum_lookahead_time_s)
    follower.steer=float(np.clip(math.atan(initial_curvature*pursuit.wheelbase)/pursuit.max_steer_rad,-pursuit.command_limit,pursuit.command_limit))
    current=np.array(pose,float,copy=True);poses=[current.copy()];times=[0.]
    elapsed=0.
    for _ in range(900):
        _,steering,stop=follower.command(current,0,.05)
        if stop:break
        target=0. if follower.reason=='ALIGN_STEERING' else RECOVERY_TARGET_MPS
        current[3]+=np.clip(target-current[3],-.05,.05)
        k=math.tan(steering*pursuit.max_steer_rad)/pursuit.wheelbase
        distance=current[3]*.05;heading=current[2];end=heading+k*distance
        delta=(distance*np.array([math.cos(heading),math.sin(heading)]) if abs(k)<1e-8 else
            np.array([(math.sin(end)-math.sin(heading))/k,(math.cos(heading)-math.cos(end))/k]))
        current[:2]+=delta;current[2]=end;elapsed+=.05
        poses.append(current.copy());times.append(elapsed)
        if follower.progress>=max(6.,follower.arc[-1]-4.):break
    if follower.progress<6.:return False
    poses=np.asarray(poses)
    if not road.contains(vehicle_samples(poses[:,:2],poses[:,2],cfg,0.),poses[:,2]):return False
    if collision_mask(poses[:,:2],poses[:,2],objects,cfg).any():return False
    return not collision_mask(poses[:,:2],poses[:,2],objects,cfg,np.asarray(times),.25).any()


def close_recovery_paths(reference,arc,pose,objects,road,cfg,station,pursuit,diagnostic=None,initial_curvature=0.):
    """Yield a few checked compound curves; no fixed global-offset prefix.

    Two opposite steering arcs and a short diagonal hold create room before
    a quintic join to a real future route pose. Only low-speed callers may use
    these physical-steering curves; normal Lattice curvature is unchanged.
    """
    stats=diagnostic if diagnostic is not None else {}
    stats.update(primitive_trials=0,join_trials=0,rollout_checks=0)
    if road is None or pursuit is None or abs(pose[3])>.8 or initial_curvature is None or not math.isfinite(initial_curvature):return
    if not road.contains(vehicle_samples(pose[None,:2],pose[None,2],cfg,0.),pose[None,2]):return
    policy=replace(cfg,cruise_mps=RECOVERY_TARGET_MPS,margin=cfg.margin+RECOVERY_TRACKING_BUFFER_M)
    if collision_mask(pose[None,:2],pose[None,2],objects,policy).any():return
    angles=np.unwrap(np.arctan2(np.gradient(reference[:,1]),np.gradient(reference[:,0])))
    curvature=np.gradient(angles,arc)
    _,lateral,_,_=projection(reference,pose,station,forward_window=12.)
    preferred=-math.copysign(1.,lateral) if abs(lateral)>.2 else 1.
    physical=cfg.route_curvature_limit
    yielded=0
    for peak in (physical*.96,physical*.88,physical*.72):
        for sign in (preferred,-preferred):
            for angle,hold in ((.65,3.),(.55,4.),(.72,2.),(.45,3.),(.65,2.)):
                stats['primitive_trials']+=1
                prefix,yaw=_primitives(pose,peak,angle,hold,sign,min(.2,cfg.step))
                if trajectory_collides(prefix,yaw,objects,policy,pose[3]):continue
                if not road.contains(vehicle_samples(prefix,yaw,cfg,0.),yaw):continue
                for advance in (16.,14.,12.,20.):
                    at=min(float(arc[-1]),station+advance)
                    goal=np.array([np.interp(at,arc,reference[:,i]) for i in (0,1)])
                    gyaw=float(np.interp(at,arc,angles));gk=float(np.interp(at,arc,curvature))
                    distance=float(np.linalg.norm(goal-prefix[-1]))
                    if distance<2.:continue
                    for scale in (1.,1.3,.7):
                        stats['join_trials']+=1
                        length=distance*scale
                        v0=length*np.array([math.cos(yaw[-1]),math.sin(yaw[-1])])
                        v1=length*np.array([math.cos(gyaw),math.sin(gyaw)])
                        a1=gk*length*length*np.array([-math.sin(gyaw),math.cos(gyaw)])
                        spline=BPoly.from_derivatives([0.,1.],[[prefix[-1],v0,np.zeros(2)],[goal,v1,a1]])
                        joined=np.vstack([prefix,spline(np.linspace(0.,1.,max(20,int(distance/.1))))[1:]])
                        end=min(float(arc[-1]),at+7.)
                        tail_s=np.linspace(at,end,max(2,int((end-at)/.2)+1))[1:]
                        if len(tail_s):joined=np.vstack([joined,np.c_[np.interp(tail_s,arc,reference[:,0]),np.interp(tail_s,arc,reference[:,1])]])
                        try:xy,heading,_=resample_curve(joined,min(.2,cfg.step))
                        except ValueError:continue
                        heading[0]=pose[2]
                        if not bounded_curvature(xy,heading,physical):continue
                        if trajectory_collides(xy,heading,objects,policy,pose[3]):continue
                        if not road.contains(vehicle_samples(xy,heading,cfg,0.),heading):continue
                        stats['rollout_checks']+=1
                        if not _rollout_clear(xy,pose,objects,road,cfg,pursuit,initial_curvature):continue
                        yield dict(xy=xy,yaw=heading,offset=0.,end_station=end,global_follow=False,
                            close_recovery=True,tracking_buffer_m=RECOVERY_TRACKING_BUFFER_M,
                            window_limited=True,recovery_peak_curvature=peak,recovery_turn_angle=angle,
                            recovery_hold_m=hold,recovery_merge_station=at)
                        yielded+=1
                        if yielded>=3:return
