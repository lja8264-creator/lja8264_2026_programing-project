"""Shared pure target/steering geometry for the follower and its preview.

This module does not advance route progress or steering actuators, choose a
speed, or change stop/fault policy. Callers must reject an untrackable target.
"""
from dataclasses import dataclass
import math

import numpy as np

STEERING_RATE_PER_SECOND=.7


@dataclass(frozen=True)
class PurePursuitSettings:
    wheelbase: float=2.7
    max_steer_rad: float=math.radians(36.25)
    sign: float=1.
    command_limit: float=1.
    curvature_lookahead: bool=False
    turn_preview_angle: float=.5
    minimum_lookahead: float=1.2
    acceleration_mps2: float=1.
    steering_rate_per_second: float=STEERING_RATE_PER_SECOND

    def __post_init__(self):
        if not math.isfinite(self.steering_rate_per_second) or self.steering_rate_per_second<=0:
            raise ValueError('Invalid steering rate')


@dataclass(frozen=True)
class PursuitGeometry:
    target: np.ndarray
    tx: float
    desired_steer: float
    lookahead: float
    target_station: float

    @property
    def trackable(self):
        return self.tx>.1


def pursuit_geometry(xy,arc,curvature,progress,pose,settings):
    """Evaluate the follower's exact target and normalized desired steering.

    ``arc`` and ``progress`` are metres; pose is x/y/yaw/speed in SI units.
    ``curvature`` is the follower's absolute path curvature array, required
    only when curvature_lookahead is enabled. Steering has no rate limiting;
    actuator memory and the tx<=0.1 fault remain the caller's responsibility.
    """
    xy=np.asarray(xy,float);arc=np.asarray(arc,float);pose=np.asarray(pose,float)
    lookahead=max(2.,2.+abs(pose[3])*.8)
    if settings.curvature_lookahead:
        window=(arc>=progress)&(arc<=progress+lookahead+3.5)
        value=float(np.asarray(curvature)[window].max()) if window.any() else 0.
        lookahead=max(settings.minimum_lookahead,min(lookahead,settings.turn_preview_angle/max(value,1e-6)))
    target_s=min(arc[-1],progress+lookahead)
    target=np.array([np.interp(target_s,arc,xy[:,i]) for i in (0,1)])
    delta=target-pose[:2];c=math.cos(pose[2]);s=math.sin(pose[2])
    tx=c*delta[0]+s*delta[1];ty=-s*delta[0]+c*delta[1]
    desired=0.
    if not tx<=.1:
        alpha=math.atan2(2*settings.wheelbase*ty,tx*tx+ty*ty)
        desired=float(np.clip(settings.sign*alpha/settings.max_steer_rad,-settings.command_limit,settings.command_limit))
    return PursuitGeometry(target,float(tx),desired,float(lookahead),float(target_s))
