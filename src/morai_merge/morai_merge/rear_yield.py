"""Rear swept-path admission: keep ramp speed, then accelerate into the lane."""
import math
import numpy as np
from morai_common.collision import collision_mask
from .motion_corridors import motion_corridors


class RearCorridorYield:
    def __init__(self,horizon=1.5):
        if not math.isfinite(horizon)or not .1<=horizon<=3.:raise ValueError('INVALID_REAR_PREDICTION_HORIZON')
        self.horizon=float(horizon);self.reset()

    def reset(self):
        self.wait_for=set();self.hold_speed=None;self.last_time=None
        self.corridors=[];self.audit=None

    def update(self,section,pose,objects,tracks,coverage,path,now,cfg,policy):
        if self.last_time is not None and now<self.last_time:
            self.reset()
        self.last_time=now;self.corridors=[]
        ego=section.target.project(pose[:2],unique=True);by_id={o['id']:o for o in objects}
        projected={};unknown=[];eligible=[];metadata=[]
        complete=bool(isinstance(coverage,dict)and coverage.get('valid')is True
            and coverage.get('occluded')is False and coverage.get('rear_m',0.)>=policy.minimum_rear_coverage_m)
        for track in tracks:
            obj=by_id.get(track['id'])
            if obj is None:continue
            center=np.mean(obj['polygon'],axis=0);at=section.target.project(center,unique=True)
            if abs(at.lateral)>section.width/2+float(np.linalg.norm(obj['size'][:2]))/2:continue
            stations=[section.target.project(p,unique=True).station-ego.station for p in obj['polygon']]
            lo,hi=min(stations),max(stations);projected[obj['id']]=(lo,hi)
            # A rear passer stays latched until its entire body is beyond the
            # ego nose. A centre crossing the ego is not completed passage.
            rear=hi<=cfg.front or obj['id']in self.wait_for
            if not rear:continue
            if not track.get('motion_verified')or track.get('partial')or track.get('coasting'):
                unknown.append(obj['id']);continue
            speed=float(np.asarray(obj['velocity'])@np.array([math.cos(at.heading),math.sin(at.heading)]))
            if speed<.1:continue
            eligible.append(obj);metadata.append(track)
        passed=[]
        for identifier in list(self.wait_for):
            location=projected.get(identifier)
            if (location is None and complete or location is not None
                    and location[0]>=cfg.front+policy.minimum_gap_m):
                self.wait_for.remove(identifier);passed.append(identifier)
        blocked=[]
        paired=[(obj,track)for obj,track in zip(eligible,metadata)if obj['id']not in passed]
        eligible=[pair[0]for pair in paired];metadata=[pair[1]for pair in paired]
        if eligible and path is not None:
            self.corridors,_=motion_corridors(eligible,metadata,self.horizon)
            arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path['xy'],axis=0),axis=1))]
            count=max(3,int(np.searchsorted(arc,path['transition_m']+cfg.front,side='right')))
            for corridor,obj in zip(self.corridors,eligible):
                if collision_mask(path['xy'][:count],path['yaw'][:count],[corridor],cfg).any():
                    blocked.append(obj['id'])
            self.wait_for.update(blocked)
        waiting=bool(not complete or unknown or self.wait_for)
        if waiting and self.hold_speed is None:self.hold_speed=max(0.,float(pose[3]))
        held=self.hold_speed
        if not waiting:self.hold_speed=None
        self.audit=dict(active=True,admission_clear=not waiting,
            reason='WAIT_REAR_OBSERVATION'if not complete or unknown else 'REAR_CORRIDOR_OVERLAP'if blocked
                else 'WAIT_REAR_BODY_TO_PASS'if self.wait_for else 'REAR_CLEAR_ACCELERATE',
            wait_for_ids=sorted(self.wait_for),overlap_ids=blocked,unknown_rear_ids=unknown,
            passed_ids=passed,hold_speed_mps=held if waiting else None,
            target_speed_mps=min(policy.cruise_mps,held)if waiting else policy.cruise_mps,
            prediction_horizon_s=self.horizon,
            front_distance_following=False)
        return self.audit
