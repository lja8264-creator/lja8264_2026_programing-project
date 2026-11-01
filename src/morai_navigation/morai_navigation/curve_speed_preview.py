"""Upcoming selected-path bend speed in map-frame SI, without ROS.

A positive bend target is propagated backwards with a nominal deceleration,
front-body and response-delay reserve. Straight cruise and lane changes below
threshold retain cruise; this module neither stops the car nor resets safety.
"""
import math
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class CurveSpeedSettings:
    curvature_threshold: float=.012
    corner_speed_mps: float=20./3.6
    lateral_acceleration_mps2: float=1.
    deceleration_mps2: float=.8
    response_s: float=1.
    front_m: float=3.5
    minimum_heading_change_rad: float=.35
    sustained_turn_rad: float=.30
    turn_context_m: float=12.

    def validate(self):
        if not all(math.isfinite(v) and v>0 for v in (self.curvature_threshold,self.corner_speed_mps,
            self.lateral_acceleration_mps2,self.deceleration_mps2,self.response_s,self.front_m,
            self.minimum_heading_change_rad,self.sustained_turn_rad,self.turn_context_m)):
            raise ValueError('Invalid curve speed preview policy')


def curve_speed_preview(xy,pose,cruise_mps,settings=None):
    settings=settings or CurveSpeedSettings();settings.validate()
    xy=np.asarray(xy,float);pose=np.asarray(pose,float)
    if (xy.ndim!=2 or xy.shape[1]!=2 or len(xy)<3 or not np.isfinite(xy).all()
            or pose.shape!=(4,) or not np.isfinite(pose).all()
            or not math.isfinite(cruise_mps) or cruise_mps<=0):
        raise ValueError('Invalid curve speed preview inputs')
    delta=np.diff(xy,axis=0);length=np.linalg.norm(delta,axis=1)
    if np.any(length<=1e-6):raise ValueError('Invalid curve speed preview geometry')
    arc=np.r_[0.,np.cumsum(length)]
    fraction=np.clip(np.sum((pose[:2]-xy[:-1])*delta,axis=1)/length**2,0.,1.)
    index=int(np.argmin(np.linalg.norm(xy[:-1]+fraction[:,None]*delta-pose[:2],axis=1)))
    progress=arc[index]+fraction[index]*length[index]
    before=np.maximum(0.,arc-1.5);after=np.minimum(arc[-1],arc+1.5)
    tangent=np.column_stack([np.interp(after,arc,xy[:,j])-np.interp(before,arc,xy[:,j]) for j in (0,1)])
    heading=np.unwrap(np.arctan2(tangent[:,1],tangent[:,0]))
    curvature=np.abs(np.gradient(heading,arc))
    ahead=arc>=progress
    net_turn=np.abs(np.interp(np.minimum(arc[-1],arc+settings.turn_context_m),arc,heading)
        -np.interp(np.maximum(0.,arc-settings.turn_context_m),arc,heading))
    bends=ahead & (curvature>=settings.curvature_threshold) & (net_turn>=settings.sustained_turn_rad)
    span=float(np.ptp(heading[ahead])) if ahead.any() else 0.
    # A lane change's small out-and-back heading swing is not a road corner.
    if span<settings.minimum_heading_change_rad:bends[:]=False
    audit=dict(model='SELECTED_PATH_BEND_PREVIEW',limit_mps=float(cruise_mps),
        bend_detected=bool(bends.any()),front_reserve_m=settings.front_m,
        heading_span_rad=span,
        sustained_turn_threshold_rad=settings.sustained_turn_rad,
        response_reserve_m=abs(pose[3])*settings.response_s,
        planning_deceleration_mps2=settings.deceleration_mps2)
    if not bends.any():return audit
    distances=np.maximum(0.,arc[bends]-progress)
    bend_limits=np.minimum(cruise_mps,np.minimum(settings.corner_speed_mps,
        np.sqrt(settings.lateral_acceleration_mps2/curvature[bends])))
    available=np.maximum(0.,distances-settings.front_m-abs(pose[3])*settings.response_s)
    entry=np.sqrt(bend_limits**2+2*settings.deceleration_mps2*available)
    chosen=int(np.argmin(entry))
    audit.update(limit_mps=float(min(cruise_mps,entry[chosen])),
        first_bend_distance_m=float(distances[0]),limiting_bend_distance_m=float(distances[chosen]),
        bend_target_mps=float(bend_limits[chosen]),limiting_curvature=float(curvature[bends][chosen]))
    return audit
