"""Reconnect a local world curve to fresh telemetry before its final checks."""
import math
import numpy as np
from scipy.interpolate import BPoly
from .lattice_inspection import resample_curve
from .lattice_core import wrap


def anchor_local_entry(path, pose, step):
    """Return a proposed C2 correction; this never validates or authorizes it.

    Keep the world tail and endpoint. Correct only a bounded entry residual,
    tapering position/heading corrections to zero over at most twelve metres.
    Raw GLOBAL and fitted special connectors retain their existing handling.
    """
    if path is None or path.get('global_follow') or path.get('raw_global') or path.get('close_recovery'):
        return path
    if path.get('turn_connector') is not None or path.get('maneuver_connector') is not None:
        return path
    xy=np.asarray(path['xy'],float);pose=np.asarray(pose,float)
    if len(xy)<3 or not np.isfinite(xy).all() or not np.isfinite(pose).all():return path
    delta=np.diff(xy,axis=0);length=np.linalg.norm(delta,axis=1)
    if np.any(length<1e-6):return path
    t=np.clip(np.sum((pose[:2]-xy[:-1])*delta,axis=1)/length**2,0.,1.)
    points=xy[:-1]+t[:,None]*delta
    i=int(np.argmin(np.linalg.norm(points-pose[:2],axis=1)))
    distance=float(np.linalg.norm(points[i]-pose[:2]))
    angle=abs(float(wrap(math.atan2(delta[i,1],delta[i,0])-pose[2])))
    if distance<=.1 and angle<=.05:return path
    if distance>1. or angle>.35:return path
    tail=np.vstack((points[i],xy[i+1:]))
    tail=tail[np.r_[True,np.linalg.norm(np.diff(tail,axis=0),axis=1)>1e-6]]
    if len(tail)<3:return path
    try:tail,yaw,arc=resample_curve(tail,step)
    except ValueError:return path
    if arc[-1]<6.:return path
    blend=min(12.,float(arc[-1]-1.))
    zero=np.zeros(2)
    position=pose[:2]-tail[0]
    tangent=np.array([math.cos(pose[2]),math.sin(pose[2])])-np.array([math.cos(yaw[0]),math.sin(yaw[0])])
    correction=BPoly.from_derivatives([0.,blend],[[position,tangent,zero],[zero,zero,zero]])
    tail+=correction(np.minimum(arc,blend))
    yaw=np.unwrap(np.arctan2(np.gradient(tail[:,1]),np.gradient(tail[:,0])))
    return dict(path,xy=tail,yaw=yaw,entry_anchored=True)
