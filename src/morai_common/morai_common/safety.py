"""Independent measured-motion braking envelope; never trusts a chosen blue line."""
from dataclasses import dataclass
import math
import numpy as np
from .collision import collision_mask


@dataclass
class VehicleEnvelope:
    front: float=3.5
    rear: float=1.2
    half_width: float=1.05
    margin: float=.25
    step: float=.1
    wheelbase: float=2.7
    max_steer_deg: float=36.25
    steering_command_limit: float=1.
    continuous_polygon_sweep: bool=False

    @property
    def route_curvature_limit(self):
        if (not all(math.isfinite(v) for v in (self.wheelbase,self.max_steer_deg,self.steering_command_limit))
                or self.wheelbase<=0 or not 0<self.max_steer_deg<90 or not 0<self.steering_command_limit<=1):
            raise ValueError('Invalid vehicle steering geometry')
        return math.tan(math.radians(self.max_steer_deg)*self.steering_command_limit)/self.wheelbase


def arrival_times(station,speed,target,acceleration=2.):
    station=np.asarray(station,float);speed=max(0.,float(speed));target=max(.3,float(target))
    if speed>=target:return station/max(speed,.3)
    distance=(target*target-speed*speed)/(2*acceleration)
    return np.where(station<=distance,(np.sqrt(speed*speed+2*acceleration*station)-speed)/acceleration,
                    (target-speed)/acceleration+(station-distance)/target)


def _prediction_changes_occupancy(obstacle):
    """Use the collision model's exact XY translation and radius growth rule."""
    velocity=np.asarray(obstacle.get('velocity',[0.,0.]),float)[:2]
    size=np.asarray(obstacle['size'],float)[:2]
    uncertainty=float(obstacle.get('velocity_uncertainty',0.))
    turn=float(obstacle.get('turn_rate',0.))
    # Invalid motion must retain the existing prediction/validation path.
    if not (np.isfinite(velocity).all() and np.isfinite(size).all()
            and math.isfinite(uncertainty) and math.isfinite(turn)):return True
    growth=max(0.,uncertainty)+abs(turn)*float(np.linalg.norm(size))/2
    return bool(np.any(velocity!=0.) or growth!=0.)


def _braking_collision_mask(xy,yaw,obstacles,envelope,times):
    # All present occupancy remains authoritative, including moving-away
    # objects. Static predicted masks are identical to their present masks.
    hits=collision_mask(xy,yaw,obstacles,envelope)
    predicted=[obstacle for obstacle in obstacles if _prediction_changes_occupancy(obstacle)]
    if predicted:hits|=collision_mask(xy,yaw,predicted,envelope,times)
    return hits


def braking_envelope(pose,obstacles,envelope,requested_speed,curvature=0.,sensor_age=0.,reaction=.35,deceleration=2.,clearance=1.5):
    pose=np.asarray(pose,float);speed=max(0.,float(pose[3]));requested_speed=max(0.,float(requested_speed))
    if not np.isfinite(pose).all() or not all(math.isfinite(v) for v in (speed,requested_speed,curvature,sensor_age)):raise ValueError('Invalid safety state')
    delay=reaction+max(0.,sensor_age);limit=max(speed,requested_speed)
    # At 50 km/h the configured reaction + braking distance can exceed 45m.
    # Never discard an observed obstacle inside that stopping distance.
    horizon=max(10.,limit*limit/(2*deceleration)+delay*limit+clearance+3.)
    station=np.r_[np.arange(0.,horizon,.1),horizon]
    k=float(np.clip(curvature,-envelope.route_curvature_limit,envelope.route_curvature_limit))
    if abs(k)<1e-5:local=np.column_stack([station,np.zeros(len(station))])
    else:local=np.column_stack([np.sin(k*station)/k,(1.-np.cos(k*station))/k])
    c,s=math.cos(pose[2]),math.sin(pose[2]);rotation=np.array([[c,-s],[s,c]])
    xy=local@rotation.T+pose[:2];yaw=pose[2]+k*station
    times=arrival_times(station,speed,max(requested_speed,speed,.3))
    # Check present occupancy as well as motion prediction. A moving-away
    # estimate cannot erase a currently dangerously close object.
    hits=_braking_collision_mask(xy,yaw,obstacles,envelope,times)
    index=np.flatnonzero(hits);distance=float(station[index[0]]) if len(index) else float('inf')
    required=speed*delay+speed*speed/(2*deceleration)+clearance
    if math.isfinite(distance):
        usable=max(0.,distance-clearance)
        cap=max(0.,-deceleration*delay+math.sqrt((deceleration*delay)**2+2*deceleration*usable))
    else:cap=requested_speed
    safe_limit=cap if math.isfinite(distance) else float('inf')
    cap=min(requested_speed,cap)
    emergency=distance<=clearance or (math.isfinite(distance) and speed>safe_limit+.5)
    return {'speed_cap_mps':cap,'safe_speed_limit_mps':safe_limit,'clearance_m':distance if math.isfinite(distance) else None,
            'required_stopping_m':required,'emergency':bool(emergency),'sensor_age_s':sensor_age,
            'reason':'EMERGENCY_BRAKE' if emergency else 'FOLLOWING_DISTANCE_LIMIT' if cap+1e-3<requested_speed else 'CLEAR'}


def anticipatory_braking_cap(pose,obstacles,envelope,requested_speed,curvature,sensor_age,
                             reaction=.35,deceleration=1.2,clearance=1.,curvature_rate=0.,
                             preview_s=.25,speed_reserve=.5):
    """Earlier speed-only ceiling. Never exports an emergency or motion grant.

    Current curvature and a bounded measured trend are both checked against all
    occupancy. The independent hard braking envelope is always evaluated first.
    """
    if (not all(math.isfinite(v) for v in (curvature_rate,preview_s,speed_reserve))
            or not 0<=preview_s<=.5 or not 0<=speed_reserve<=1.):
        raise ValueError('Invalid anticipatory braking policy')
    trend=float(np.clip(curvature_rate*preview_s,-.02,.02))
    hypotheses=[float(curvature)]
    predicted=float(np.clip(curvature+trend,-envelope.route_curvature_limit,envelope.route_curvature_limit))
    # Forecast tightening turns only. Extrapolating an unwind as a second
    # constant arc can hit the outer wall of a correctly followed bend. The
    # actual measured arc remains checked every cycle, with all obstacles.
    if (abs(predicted)>abs(curvature)+1e-5
            and (curvature==0. or curvature*predicted>0.)):hypotheses.append(predicted)
    target=requested_speed;limiting=None
    for k in hypotheses:
        result=braking_envelope(pose,obstacles,envelope,requested_speed,k,sensor_age,
            reaction,deceleration,clearance)
        if result['clearance_m'] is None:continue
        cap=max(0.,result['speed_cap_mps']-speed_reserve)
        if cap<target:target=cap;limiting=dict(curvature=k,clearance_m=result['clearance_m'],limit_mps=result['safe_speed_limit_mps'])
    return dict(speed_cap_mps=float(target),model='ANTICIPATORY_PID_BRAKING',
        curvature_rate=float(curvature_rate),hypotheses=hypotheses,limiting=limiting,
        planning_deceleration_mps2=float(deceleration),speed_reserve_mps=float(speed_reserve))
