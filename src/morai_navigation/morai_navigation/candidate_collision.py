"""Present occupancy of each candidate's newly swept area, independent of ego risk.

Pure map-frame metres/radians. Only manual inspection uses this policy; command
supervision keeps the original full-body collision checks, including the start.
"""
import math
import numpy as np
from scipy.spatial import ConvexHull,QhullError
from morai_common.collision import collision_obstacles,collision_mask
from .fast_hull import hull_indices


def occupied_polygon(ob):
    size=np.asarray(ob['size'],float)[:2]
    angle=float(ob['yaw']);c,s=math.cos(angle),math.sin(angle)
    axes=np.array([[c,-s],[s,c]])
    padding=max(0.,float(ob.get('extra_padding',0.)))
    if ob.get('polygon') is None:
        half=np.maximum(size/2+padding,.15)
        return np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]])*half@axes.T+np.asarray(ob['center'])[:2]
    poly=np.asarray(ob['polygon'],float)
    padding+=max(0.,.15-float(size.min())/2)
    if padding>0:
        # Circumscribed buffer: never shrink the uncertainty used by the shared
        # SAT. Axis-aligned padding is exact; other directions overbound <2%.
        angles=np.arange(16)*math.pi/8+math.pi/16
        offsets=padding/math.cos(math.pi/16)*np.column_stack([np.cos(angles),np.sin(angles)])
        poly=(poly[:,None,:]+offsets[None,:,:]).reshape(-1,2)
    try:return poly[hull_indices(poly)]
    except QhullError:
        half=np.maximum(size/2+padding,.15)
        return np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]])*half@axes.T+np.asarray(ob['center'])[:2]


def clip_outside(poly,axis,limit,sign):
    """Convex Sutherland-Hodgman clipping by one exterior half-plane."""
    result=[]
    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
        da=sign*(a[axis]-limit);db=sign*(b[axis]-limit)
        inside_a=da>=0.;inside_b=db>=0.
        if inside_a:result.append(a)
        if inside_a!=inside_b:result.append(a+(b-a)*(da/(da-db)))
    result=np.asarray(result,float)
    if len(result)<3:return None
    relative=result-result[0]
    area=abs(np.sum(relative[:,0]*np.roll(relative[:,1],-1)-relative[:,1]*np.roll(relative[:,0],-1)))/2
    return result if area>1e-9 else None


def candidate_obstacle_hits(xy,yaw,pose,objects,cfg,return_mask=False):
    """Return (new swept hits, current-footprint hits) by ORIGINAL object index.

    For an initially touching object, retain every part outside the current
    padded body and test it against this candidate. Never drop the whole object
    or skip a fixed number of forward metres. Leaving a rear overlap can be
    clear; entering more of a front obstacle still blocks the candidate.
    """
    initial=collision_obstacles(np.asarray(pose)[None,:2],np.asarray(pose)[None,2],objects,cfg)
    hits=np.zeros(len(objects),bool)
    samples=np.zeros(len(xy),bool)
    untouched=np.flatnonzero(~initial)
    if len(untouched):samples,hits[untouched]=collision_mask(xy,yaw,[objects[i] for i in untouched],cfg,return_obstacles=True)
    if not initial.any():return (hits,initial,samples) if return_mask else (hits,initial)
    c,s=math.cos(pose[2]),math.sin(pose[2]);axes=np.array([[c,-s],[s,c]])
    precise=getattr(cfg,'continuous_polygon_sweep',False)
    origin=np.asarray(pose)[:2];padding=cfg.margin+(0. if precise else cfg.step)
    boundaries=((0,cfg.front+padding,1.),(0,-cfg.rear-padding,-1.),
                (1,cfg.half_width+padding,1.),(1,-cfg.half_width-padding,-1.))
    fragments=[];owners=[]
    for index in np.flatnonzero(initial):
        ob=objects[index];poly=(occupied_polygon(ob)-origin)@axes
        for axis,limit,sign in boundaries:
            # Shared boundaries have no newly occupied area. Avoid inclusive
            # SAT treating tangency to the old side edge as a new collision.
            piece=clip_outside(poly,axis,limit+sign*1e-6,sign)
            if piece is None:continue
            world=piece@axes.T+origin;lo=world.min(axis=0);hi=world.max(axis=0)
            # Padding is baked into the polygon. A >=0.3m broad-phase extent
            # avoids the shared thin-object buffer expanding a clipped fragment
            # back into the already occupied initial body. SAT uses exact poly.
            fragments.append(dict(center=np.r_[(lo+hi)/2,ob['center'][2]],
                size=np.r_[np.maximum(hi-lo,.3),ob['size'][2]],yaw=0.,polygon=world))
            owners.append(index)
    if fragments and len(xy)>1:
        begin=0 if precise else 1
        checked_xy=np.asarray(xy)[begin:];checked_yaw=np.asarray(yaw)[begin:]
        if precise:
            checked_yaw=checked_yaw.copy()
            if np.linalg.norm(checked_xy[0]-np.asarray(pose)[:2])<=1e-7:checked_yaw[0]=pose[2]
            # A hull joining different corners can fill empty space at the
            # initial footprint, even after its sagitta bound becomes tiny.
            # Adaptively certify the first *polyline* interval against each
            # clipped fragment; unresolved intervals remain collisions. This
            # advisory exception never applies to the full-body executor.
            def first_interval_hit(a,b,aa,bb,fragment,depth=0):
                segment=np.asarray([a,b]);angles=np.asarray([aa,bb])
                if not collision_mask(segment,angles,[fragment],cfg).any():return False
                if depth>=20:return True
                if (collision_mask(segment[:1],angles[:1],[fragment],cfg).any()
                        or collision_mask(segment[1:],angles[1:],[fragment],cfg).any()):return True
                middle=(a+b)/2;angle=aa+float((bb-aa+math.pi)%(2*math.pi)-math.pi)/2
                return (first_interval_hit(a,middle,aa,angle,fragment,depth+1)
                        or first_interval_hit(middle,b,angle,bb,fragment,depth+1))
            mask,touched=collision_mask(checked_xy[1:],checked_yaw[1:],fragments,cfg,return_obstacles=True)
            samples[1:]|=mask
            for j,fragment in enumerate(fragments):
                first=first_interval_hit(checked_xy[0],checked_xy[1],checked_yaw[0],checked_yaw[1],fragment)
                samples[0]|=first;touched[j]|=first
        else:
            mask,touched=collision_mask(checked_xy,checked_yaw,fragments,cfg,return_obstacles=True)
            samples[begin:]|=mask
        for i in np.flatnonzero(touched):hits[owners[i]]=True
    return (hits,initial,samples) if return_mask else (hits,initial)
