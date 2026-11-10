"""Pure Pursuit migrated from linetrack1.py; no UDP or GUI dependencies."""
import math
import numpy as np
from .pursuit_geometry import PurePursuitSettings,pursuit_geometry,STEERING_RATE_PER_SECOND

def angle_wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi

class Follower:
    def __init__(self, route, speed=5, wheelbase=2.7, max_steer=36.25, sign=-1, command_limit=1.,
                 curvature_lookahead=False,turn_preview_angle=.5,minimum_lookahead=1.2,terminal=True,
                 steering_rate_per_second=STEERING_RATE_PER_SECOND,lookahead_base_m=2.,lookahead_time_s=.8,maximum_lookahead_m=30.,minimum_lookahead_time_s=0.,control_prediction_s=0.):
        self.route=route;self.xy=route[:,:2]
        self.lengths=np.linalg.norm(np.diff(self.xy,axis=0),axis=1)
        self.arc=np.r_[0,np.cumsum(self.lengths)]
        self.progress=0.;self.speed=speed;self.wheelbase=wheelbase
        self.max_steer=math.radians(max_steer);self.sign=sign
        if not 0<command_limit<=1:raise ValueError('Invalid normalized steering limit')
        self.command_limit=command_limit
        if not math.isfinite(steering_rate_per_second) or steering_rate_per_second<=0:
            raise ValueError('Invalid steering rate')
        self.steering_rate_per_second=steering_rate_per_second
        self.lookahead_base_m=lookahead_base_m;self.lookahead_time_s=lookahead_time_s;self.maximum_lookahead_m=maximum_lookahead_m
        if not math.isfinite(minimum_lookahead_time_s) or minimum_lookahead_time_s<0:
            raise ValueError('Invalid minimum lookahead time')
        self.minimum_lookahead_time_s=minimum_lookahead_time_s
        if not math.isfinite(control_prediction_s) or not 0<=control_prediction_s<=.25:
            raise ValueError('Invalid pursuit control prediction')
        self.control_prediction_s=control_prediction_s
        self.started=False;self.done=False;self.fault=False;self.steer=0.
        self.reason='WAIT';self.target=self.xy[0].copy();self.cross_track=0.
        self.last_position=None
        self.last_motion_stamp=None;self.last_speed=None
        self.terminal=terminal
        self.curvature_lookahead=curvature_lookahead;self.turn_preview_angle=turn_preview_angle;self.minimum_lookahead=minimum_lookahead
        if not 0<turn_preview_angle<=1. or not .5<=minimum_lookahead<=2.:raise ValueError('Invalid turn lookahead')
        heading=np.unwrap(np.arctan2(np.gradient(self.xy[:,1]),np.gradient(self.xy[:,0])))
        self.curvature=np.abs(np.gradient(heading,self.arc)) if curvature_lookahead else None

    def stop(self, reason):
        self.reason=reason
        return 0.,0.,True

    def command(self, pose, map_id, dt,motion_stamp=None):
        if self.done:return self.stop('FINISHED')
        if self.fault:return self.stop('FAULT: reposition near route and restart')
        if map_id!=int(self.route[0,3]):return self.stop('WRONG MAP')
        # Steering uses the control period below. Motion supervision instead
        # uses elapsed source time when a tracker may have skipped commands
        # while braking for a rejected/stale local plan.
        motion_dt=dt;speed_bound=abs(pose[3]);same_motion_stamp=False
        if motion_stamp is not None:
            try:motion_stamp=float(motion_stamp)
            except (TypeError,ValueError):motion_stamp=float('nan')
            if not math.isfinite(motion_stamp) or motion_stamp<=0:
                self.fault=True;return self.stop('Invalid motion timestamp')
            if self.last_motion_stamp is not None:
                motion_dt=motion_stamp-self.last_motion_stamp
                if motion_dt<0:
                    self.fault=True;return self.stop('Motion timestamp moved backwards')
                same_motion_stamp=motion_dt==0.
                if same_motion_stamp and self.last_position is not None:
                    if np.linalg.norm(pose[:2]-self.last_position)>1e-6:
                        self.fault=True;return self.stop('Position jumped')
                    if self.last_speed is not None and abs(abs(pose[3])-self.last_speed)>1e-6:
                        self.fault=True;return self.stop('Motion changed without a new timestamp')
            if self.last_speed is not None:speed_bound=max(speed_bound,self.last_speed)
        distance_budget=max(2,speed_bound*motion_dt+1)
        if not self.started:
            # 처음 한 번만 전체 경로에서 방향이 맞는 최근접 선분에 진입한다.
            vectors=np.diff(self.xy,axis=0)
            t=np.clip(np.sum((pose[:2]-self.xy[:-1])*vectors,axis=1)
                      /self.lengths**2,0,1)
            projections=self.xy[:-1]+t[:,None]*vectors
            distance=np.linalg.norm(projections-pose[:2],axis=1)
            heading=np.arctan2(vectors[:,1],vectors[:,0])
            error=np.abs(angle_wrap(heading-pose[2]))
            candidates=np.flatnonzero((distance<=2)&(error<=math.radians(45)))
            if not len(candidates):
                if distance.min()>2:
                    return self.stop(f'ROUTE {distance.min():.1f}m away (need <=2m)')
                return self.stop('Align with route direction (within 45deg)')
            # 겹치는 구간은 방향도 비교하고, 동점이면 먼저 기록한 구간을 선택한다.
            scores=distance[candidates]+.5*error[candidates]
            index=int(candidates[np.argmin(scores)])
            self.progress=float(self.arc[index]+t[index]*self.lengths[index])
            self.target=projections[index].copy()
            self.started=True
        if self.last_position is not None:
            if np.linalg.norm(pose[:2]-self.last_position)>distance_budget:
                self.fault=True;return self.stop('Position jumped')
        if not same_motion_stamp:
            self.last_position=pose[:2].copy()
            self.last_motion_stamp=motion_stamp
            self.last_speed=abs(pose[3])
        # 진행도 주변 선분만 탐색. 교차로에서 경로 뒤쪽 구간으로 건너뛰지 않는다.
        start=max(0,int(np.searchsorted(self.arc,self.progress))-2)
        limit=self.progress+distance_budget
        end=min(len(self.lengths),int(np.searchsorted(self.arc,limit))+1)
        a=self.xy[start:end];v=self.xy[start+1:end+1]-a
        t=np.clip(np.sum((pose[:2]-a)*v,axis=1)/np.sum(v*v,axis=1),0,1)
        projections=a+t[:,None]*v
        distances=np.linalg.norm(projections-pose[:2],axis=1)
        j=int(np.argmin(distances));self.cross_track=float(distances[j])
        if self.cross_track>2.0:
            self.fault=True;return self.stop('Off route >2m')
        candidate=self.arc[start+j]+t[j]*self.lengths[start+j]
        self.progress=max(self.progress,min(candidate,limit))
        remaining=self.arc[-1]-self.progress
        if remaining<.65 and np.linalg.norm(self.xy[-1]-pose[:2])<.8:
            if self.terminal:self.done=True
            return self.stop('FINISHED' if self.terminal else 'STOP: PATH_EXHAUSTED')
        geometry_settings=PurePursuitSettings(self.wheelbase,self.max_steer,self.sign,self.command_limit,
                self.curvature_lookahead,self.turn_preview_angle,self.minimum_lookahead,
                steering_rate_per_second=self.steering_rate_per_second,lookahead_base_m=self.lookahead_base_m,
                lookahead_time_s=self.lookahead_time_s,maximum_lookahead_m=self.maximum_lookahead_m,minimum_lookahead_time_s=self.minimum_lookahead_time_s,control_prediction_s=self.control_prediction_s)
        geometry=pursuit_geometry(self.xy,self.arc,self.curvature,self.progress,pose,geometry_settings,
            **({"current_curvature":math.tan(self.steer*self.max_steer)/self.wheelbase} if self.control_prediction_s else {}))
        self.target=geometry.target
        if geometry.tx<=.1:
            self.fault=True;return self.stop('Target behind vehicle')
        desired=geometry.desired_steer
        self.steer=float(np.clip(desired,self.steer-self.steering_rate_per_second*dt,self.steer+self.steering_rate_per_second*dt))
        # 곡선과 종점 부근 감속. 마지막 구간에서 영구 정체하지 않도록 최저 0.8km/h.
        speed=min(self.speed/(1+3*abs(self.steer)),max(.8,remaining*1.5))
        self.reason='TRACK'
        if self.curvature_lookahead and abs(pose[3])<.15 and abs(desired-self.steer)>.05:
            speed=0.;self.reason='ALIGN_STEERING'
        return speed,self.steer,False
