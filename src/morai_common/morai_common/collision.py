"""Shared swept-body collision checks for measured occupied polygons."""
import numpy as np


def _sampled_collision_mask(xy,yaw,obstacles,cfg,times=None,time_uncertainty=0.,return_obstacles=False):
    xy=np.asarray(xy,float);yaw=np.asarray(yaw,float);result=np.zeros(len(xy),dtype=bool)
    obstacle_hits=np.zeros(len(obstacles),dtype=bool)
    if not obstacles or not len(xy):return (result,obstacle_hits) if return_obstacles else result
    time=np.zeros(len(xy)) if times is None else np.maximum(0.,np.asarray(times,float))
    if time.shape!=(len(xy),) or not np.isfinite(time).all():raise ValueError('Invalid trajectory times')
    forward=np.column_stack([np.cos(yaw),np.sin(yaw)]);left=np.column_stack([-forward[:,1],forward[:,0]])
    center=xy+forward*((cfg.front-cfg.rear)/2)
    other=np.array([np.asarray(ob['center'])[:2] for ob in obstacles])
    sizes=np.array([np.asarray(ob['size'])[:2] for ob in obstacles])/2
    velocity=np.array([np.asarray(ob.get('velocity',[0.,0.]))[:2] for ob in obstacles])
    growth=np.array([max(0.,ob.get('velocity_uncertainty',0.))+abs(ob.get('turn_rate',0.))*float(np.linalg.norm(ob['size'][:2]))/2 for ob in obstacles])
    motion_padding=(time[:,None]+time_uncertainty)*growth[None,:]
    motion_padding+=time_uncertainty*np.linalg.norm(velocity,axis=1)[None,:]
    polygon_padding=np.array([max(0.,.15-float(np.min(ob['size'][:2]))/2) if ob.get('polygon') is not None else 0. for ob in obstacles])
    polygon_padding+=np.array([max(0.,ob.get('extra_padding',0.)) for ob in obstacles])
    half=np.maximum(sizes+polygon_padding[:,None],.15)[None,:,:]+motion_padding[:,:,None]
    angles=np.array([ob['yaw'] for ob in obstacles]);u=np.column_stack([np.cos(angles),np.sin(angles)]);v=np.column_stack([-u[:,1],u[:,0]])
    delta=center[:,None,:]-other[None,:,:]-time[:,None,None]*velocity[None,:,:]
    dot=np.abs(forward@u.T);cross=np.abs(forward@v.T)
    e0=(cfg.front+cfg.rear)/2+cfg.margin+cfg.step;e1=cfg.half_width+cfg.margin+cfg.step
    overlap=np.abs(np.einsum('nmi,ni->nm',delta,forward))<=e0+half[:,:,0]*dot+half[:,:,1]*cross
    overlap &= np.abs(np.einsum('nmi,ni->nm',delta,left))<=e1+half[:,:,0]*cross+half[:,:,1]*dot
    overlap &= np.abs(np.einsum('nmi,mi->nm',delta,u))<=e0*dot+e1*cross+half[:,:,0]
    overlap &= np.abs(np.einsum('nmi,mi->nm',delta,v))<=e0*cross+e1*dot+half[:,:,1]
    for j in np.flatnonzero(overlap.any(axis=0)):
        polygon=obstacles[j].get('polygon')
        if polygon is None:result |= overlap[:,j];obstacle_hits[j]=True;continue
        indices=np.flatnonzero(overlap[:,j]);poly=np.asarray(polygon,float)
        origin=poly.mean(axis=0);relative=poly-origin
        edges=np.roll(poly,-1,axis=0)-poly;axes=np.column_stack([-edges[:,1],edges[:,0]])
        lengths=np.linalg.norm(axes,axis=1);axes=axes[lengths>1e-9]/lengths[lengths>1e-9,None]
        padding=polygon_padding[j]+motion_padding[indices,j]
        a,b=forward[indices],left[indices];delta=center[indices]-origin-time[indices,None]*velocity[j]
        projections=relative@axes.T;extent=e0*np.abs(a@axes.T)+e1*np.abs(b@axes.T);middle=delta@axes.T
        hits=np.all((middle+extent>=projections.min(axis=0)-padding[:,None])&(middle-extent<=projections.max(axis=0)+padding[:,None]),axis=1)
        for direction,half_ego in ((a,e0),(b,e1)):
            projected=relative@direction.T;middle=np.sum(delta*direction,axis=1)
            hits &= (middle+half_ego>=projected.min(axis=0)-padding)&(middle-half_ego<=projected.max(axis=0)+padding)
        result[indices[hits]]=True
        obstacle_hits[j]=bool(hits.any())
    return (result,obstacle_hits) if return_obstacles else result


def collision_mask(xy,yaw,obstacles,cfg,times=None,time_uncertainty=0.,return_obstacles=False):
    if not getattr(cfg,'continuous_polygon_sweep',False):
        return _sampled_collision_mask(xy,yaw,obstacles,cfg,times,time_uncertainty,return_obstacles)
    # Static observed polygons have an explicit continuous body sweep. Moving
    # or uncertain observations retain the existing prediction/growth model.
    # Never let an unrelated moving object change the static-wall algorithm.
    static=[];dynamic=[]
    for i,ob in enumerate(obstacles):
        predictable=(ob.get('polygon') is not None and
            np.linalg.norm(ob.get('velocity',[0.,0.]))==0. and
            float(ob.get('velocity_uncertainty',0.))==0. and float(ob.get('turn_rate',0.))==0.)
        (static if predictable else dynamic).append(i)
    if times is not None:
        values=np.asarray(times,float)
        if values.shape!=(len(xy),) or not np.isfinite(values).all():raise ValueError('Invalid trajectory times')
    result=np.zeros(len(xy),dtype=bool);hits=np.zeros(len(obstacles),dtype=bool)
    if static:
        from .continuous_collision import continuous_collision_mask
        result,hits[static]=continuous_collision_mask(xy,yaw,[obstacles[i] for i in static],cfg,return_obstacles=True)
    if dynamic:
        other,hits[dynamic]=_sampled_collision_mask(xy,yaw,[obstacles[i] for i in dynamic],cfg,times,time_uncertainty,True)
        result|=other
    return (result,hits) if return_obstacles else result


def collision_obstacles(xy,yaw,obstacles,cfg,times=None,time_uncertainty=0.):
    """Return evidence IDs with the same batched SAT, without repeating per object."""
    return collision_mask(xy,yaw,obstacles,cfg,times,time_uncertainty,True)[1]


def collides(xy,yaw,obstacles,cfg,times=None,time_uncertainty=0.):
    return bool(collision_mask(xy,yaw,obstacles,cfg,times,time_uncertainty).any())


def trajectory_collides(xy,yaw,obstacles,cfg,speed):
    if not any(np.linalg.norm(ob.get('velocity',[0.,0.]))>1e-6 or ob.get('velocity_uncertainty',0.)>0 or abs(ob.get('turn_rate',0.))>1e-6 for ob in obstacles):
        return collides(xy,yaw,obstacles,cfg)
    from .safety import arrival_times
    xy=np.asarray(xy);yaw=np.asarray(yaw);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    curvature=float(np.max(np.abs(np.gradient(yaw,arc))))
    target=min(getattr(cfg,'cruise_mps',30./3.6),np.sqrt(1.5/max(curvature,1e-6)))
    times=arrival_times(arc,abs(speed),target)+.25
    if collides(xy,yaw,obstacles,cfg) or collides(xy,yaw,obstacles,cfg,times,.25):return True
    if getattr(cfg,'fixed_cruise_speed',False):
        # Fixed cruise can reach a crossing object earlier than the former
        # comfort-curvature forecast. Preserve that original coverage and
        # also check the actual fixed target, rather than replacing either.
        faster=arrival_times(arc,abs(speed),getattr(cfg,'cruise_mps',30./3.6))+.25
        return collides(xy,yaw,obstacles,cfg,faster,.25)
    return False


def trajectory_collision_obstacles(xy,yaw,obstacles,cfg,speed):
    """Per-object trajectory evidence, equivalent to independent singleton checks.

    Batch geometry without changing the present/arrival/fixed-cruise coverage.
    Static objects retain their original present occupancy check only.
    """
    hits=collision_obstacles(xy,yaw,obstacles,cfg)
    dynamic=[i for i,o in enumerate(obstacles) if np.linalg.norm(o.get('velocity',[0.,0.]))>1e-6
        or o.get('velocity_uncertainty',0.)>0 or abs(o.get('turn_rate',0.))>1e-6]
    if not dynamic:return hits
    from .safety import arrival_times
    xy=np.asarray(xy);yaw=np.asarray(yaw)
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    curvature=float(np.max(np.abs(np.gradient(yaw,arc))))
    target=min(getattr(cfg,'cruise_mps',30./3.6),np.sqrt(1.5/max(curvature,1e-6)))
    moving=[obstacles[i] for i in dynamic]
    times=arrival_times(arc,abs(speed),target)+.25
    hits[dynamic]|=collision_obstacles(xy,yaw,moving,cfg,times,.25)
    if getattr(cfg,'fixed_cruise_speed',False):
        faster=arrival_times(arc,abs(speed),getattr(cfg,'cruise_mps',30./3.6))+.25
        hits[dynamic]|=collision_obstacles(xy,yaw,moving,cfg,faster,.25)
    return hits
