"""Single executable lattice path along an immutable destination reference.

ROS-free map-frame SI geometry. Display colors remain detection-only; execution
also requires the full body, entry, curvature and permitted mapped road checks.
"""
import math,time
from copy import deepcopy
from dataclasses import replace
import numpy as np
from scipy.interpolate import BPoly,CubicSpline
from morai_common.collision import collides,trajectory_collides,collision_mask,trajectory_collision_obstacles
from .lattice_core import plan,projection,vehicle_samples,wrap
from .speed_profile import route_speed_limit,finite_prefix_speed_limit,local_speed_limit
from .turn_connector import TurnSettings,fit_turn,connector_prefix,bounded_curvature
from .maneuver_connector import ManeuverSettings,fit_maneuver,maneuver_prefix
from .turn_fit_job import TurnFitJob
from .lattice_geometry import frenet_curve
from .lattice_inspection import resample_curve
from .global_curve_seed import build_global_connector
from .checked_collision_prefix import checked_collision_prefix
from .lane_change_transition import transition_length
from .world_rejoin import world_rejoin_candidates
from .candidate_display import line_contact_station,observed_outline
from .distance_candidate_selection import distance_selection
from .candidate_handoff import ranked_candidates,line_clearance


class LocalRouteSelector:
    def __init__(self,reference,road,cfg,maneuver_speed_kmh=10.,turn_settings=None,maneuver_settings=None,turn_executor=None,prefix_braking=None,fixed_cruise_speed=False,enable_global_geometry_seed=False,avoidance_distance_enabled=False,avoidance_trigger_min_m=0.,prioritize_global_return=False,smooth_avoidance_enabled=False,swept_rejoin_enabled=False,early_avoidance_search_enabled=False,cruise_lane_change_enabled=False,continuous_return_enabled=False,immediate_safe_return_enabled=False,obstacle_follow_gap_m=0.):
        self.reference=np.asarray(reference,float);self.road=road
        self.cfg=replace(cfg,fixed_cruise_speed=True) if fixed_cruise_speed else cfg
        self.arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(self.reference,axis=0),axis=1))]
        self.active=None;self.pass_station=None;self.mode='FOLLOW_GLOBAL'
        self.return_clear_since=None;self.return_scan=None;self.return_scans=0
        self.avoidance_departed=False;self.avoidance_blockers={}
        self.unexecuted_clear_since=None;self.unexecuted_scan=None;self.unexecuted_scans=0
        self.unexecuted_updated_at=None
        if not math.isfinite(maneuver_speed_kmh) or maneuver_speed_kmh<=0:raise ValueError('Invalid maneuver speed')
        self.maneuver_speed_kmh=maneuver_speed_kmh
        self.fixed_cruise_speed=fixed_cruise_speed
        self.smooth_avoidance_enabled=smooth_avoidance_enabled
        self.swept_rejoin_enabled=swept_rejoin_enabled
        self.early_avoidance_search_enabled=early_avoidance_search_enabled
        self.cruise_lane_change_enabled=cruise_lane_change_enabled
        self.continuous_return_enabled=continuous_return_enabled
        self.immediate_safe_return_enabled=immediate_safe_return_enabled
        self.turn_settings=turn_settings or TurnSettings();self.turn_settings.validate()
        self.turn_cache=None;self.turn_attempt=-float('inf')
        self.controller_curve_requested=False
        self.turn_job=TurnFitJob(turn_executor) if turn_executor is not None else None
        self.obstacle_follow_gap_m=float(obstacle_follow_gap_m)
        if not math.isfinite(self.obstacle_follow_gap_m) or self.obstacle_follow_gap_m<0:
            raise ValueError("Invalid obstacle following gap")
        self.prefix_reaction,self.prefix_deceleration=prefix_braking or (.35+.5,2.)
        if not all(math.isfinite(v) and v>0 for v in (self.prefix_reaction,self.prefix_deceleration)):raise ValueError('Invalid finite-prefix braking policy')
        self.maneuver_settings=maneuver_settings or ManeuverSettings()
        self.maneuver_settings.validate()
        self.pending_maneuver=None;self.maneuver_clear_since=None;self.maneuver_clear_scan=None;self.maneuver_clear_scans=0
        self.enable_global_geometry_seed=bool(enable_global_geometry_seed)
        self.pending_global_geometry_seed=None;self.global_geometry_seed_context=None
        self.avoidance_distance_enabled=bool(avoidance_distance_enabled)
        self.avoidance_trigger_min_m=float(avoidance_trigger_min_m)
        if not math.isfinite(self.avoidance_trigger_min_m) or self.avoidance_trigger_min_m<0:
            raise ValueError('Invalid avoidance minimum distance')
        self.prioritize_global_return=bool(prioritize_global_return)
        self.return_updated_at=None
        self.pending_return=None
        self.rejoin_spline=None
        self.distance_pair=None
        self.recovery_search_cursor=0
        self.external_return_confirmation=None
        self.return_confirmation_reason='NOT_ELIGIBLE'
        self.return_callback_gap_s=None

    def avoidance_trigger_distance(self,speed):
        # The original transition/body and nominal stopping policy set the
        # range. A user minimum cannot shorten the available braking space.
        v=abs(float(speed))
        return max(self.avoidance_trigger_min_m,self.cfg.transition+self.cfg.front,
            self.cfg.front+v*self.prefix_reaction+v*v/(2*self.prefix_deceleration))

    def confirm_return(self,eligible,now,scan_key):
        previous=self.return_updated_at;self.return_updated_at=now
        self.return_callback_gap_s=None if previous is None else now-previous
        self.return_confirmation_reason='COLLECTING_FRESH_SCANS'
        if not eligible or not math.isfinite(now) or previous is not None and (now<previous or now-previous>.3):
            self.return_confirmation_reason=('NOT_ELIGIBLE' if not eligible else
                'INVALID_OR_REVERSED_TIME' if not math.isfinite(now) or previous is not None and now<previous
                else 'CALLBACK_GAP')
            self.return_clear_since=None;self.return_scans=0;self.return_scan=None
            if not eligible or not math.isfinite(now):return False
        try:advancing=self.return_scan is None or scan_key>self.return_scan
        except TypeError:advancing=False
        if not advancing:
            self.return_confirmation_reason='DUPLICATE_SCAN' if scan_key==self.return_scan else 'NONADVANCING_SCAN'
            if scan_key!=self.return_scan:self.return_clear_since=None;self.return_scans=0
            return False
        if self.return_clear_since is None:self.return_clear_since=now
        self.return_scan=scan_key;self.return_scans+=1
        ready=now-self.return_clear_since>=.3 and self.return_scans>=3
        if ready:self.return_confirmation_reason='CONFIRMED'
        return ready

    def set_global_geometry_seed(self,seed,expected_context):
        if not self.enable_global_geometry_seed:return False
        try:
            self.pending_global_geometry_seed=dict(xy=np.asarray(seed['xy'],float).copy(),yaw=np.asarray(seed['yaw'],float).copy(),
                context=deepcopy(seed['context']))
            self.global_geometry_seed_context=deepcopy(expected_context)
            return True
        except (ValueError,TypeError,KeyError):
            self.pending_global_geometry_seed=None;self.global_geometry_seed_context=None;return False

    def validate(self,path,pose,objects):
        if path is None:return False,'NO_PATH'
        xy=path['xy'];yaw=path['yaw'];ds=np.linalg.norm(np.diff(xy,axis=0),axis=1)
        if len(xy)<3 or not np.isfinite(xy).all() or np.any(ds<1e-5) or ds.max()>1.:return False,'DISCONNECTED_PATH'
        limit=self.cfg.route_curvature_limit if path.get('global_follow') else min(self.cfg.max_curvature,self.cfg.route_curvature_limit)
        if not bounded_curvature(xy,yaw,limit):return False,'STEERING_LIMIT'
        returning=bool(path.get('return_path') or path.get('swept_rejoin') or path.get('priority_return')
            or path.get('global_rejoin') or (path.get('maneuver_connector') or {}).get('global_rejoin'))
        i=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)))
        distance=float(np.linalg.norm(xy[i]-pose[:2]));heading_error=abs(float(wrap(yaw[i]-pose[2])))
        global_tracking=bool(path.get('global_follow') and not returning)
        entry_distance=self.cfg.global_entry_distance_m if global_tracking else .5
        entry_heading=self.cfg.global_entry_heading_rad if global_tracking else .25
        if distance>entry_distance or heading_error>entry_heading:return False,'ENTRY_MISMATCH'
        full_return=getattr(self.cfg,'return_full_body_checks',False) and returning
        if full_return:objects=self.rejoin_objects(objects)
        polyline=(getattr(self.cfg,'polyline_local_paths',False) and not path.get('global_follow',False)
            and not full_return and not path.get('body_checked_recovery',False))
        if polyline:
            if any(line_contact_station(xy,observed_outline(o)) is not None for o in objects):return False,'POLYLINE_OBSTACLE_CONTACT'
        else:
            if collides(pose[None,:2],pose[None,2],objects,self.cfg):return False,'CURRENT_BODY_OCCUPIED'
            if trajectory_collides(xy,yaw,objects,self.cfg,pose[3]):return False,'FULL_BODY_COLLISION'
        if not polyline and (path.get('swept_rejoin') or full_return) and trajectory_collides(xy,yaw,objects,
                replace(self.cfg,margin=self.cfg.margin+.5),pose[3]):
            return False,'REJOIN_TRACKING_MARGIN'
        if self.road is None:return False,'MAPPED_ROAD_UNAVAILABLE'
        if not self.road.contains(vehicle_samples(xy,yaw,self.cfg,0.),yaw):return False,'OUTSIDE_MAPPED_ROAD'
        if not self.road.contains(vehicle_samples(pose[None,:2],pose[None,2],self.cfg,0.),pose[None,2]):return False,'CURRENT_BODY_OUTSIDE_ROAD'
        if global_tracking and (distance>.5 or heading_error>.25):
            # Preserve the exact GLOBAL curve. A larger tracking tolerance
            # must also cover the body corridor from the actual pose to it.
            count=max(2,int(math.ceil(max(distance,heading_error*4.)/self.cfg.step))+1)
            u=np.linspace(0.,1.,count)
            entry_xy=pose[:2]+u[:,None]*(xy[i]-pose[:2])
            entry_yaw=pose[2]+u*float(wrap(yaw[i]-pose[2]))
            entry_collision=(trajectory_collides(entry_xy,entry_yaw,objects,self.cfg,pose[3]) if distance>1e-6 else
                collides(entry_xy,entry_yaw,objects,self.cfg) or collides(entry_xy,entry_yaw,objects,self.cfg,u*.5,.25))
            if entry_collision:return False,'GLOBAL_ENTRY_BODY_COLLISION'
            if not self.road.contains(vehicle_samples(entry_xy,entry_yaw,self.cfg,0.),entry_yaw):return False,'GLOBAL_ENTRY_OUTSIDE_ROAD'
        return True,'VALIDATED'

    def stopped_avoidance(self,pose,objects,station,horizon,lateral,heading,full_body=False):
        """Bounded low-speed steering search; every trial uses current inputs."""
        if abs(pose[3])>1.5 or not self.smooth_avoidance_enabled:return None
        length=min(horizon,float(self.arc[-1]-station))
        if length<16.:return None
        samples=np.r_[np.arange(0.,length,self.cfg.step),length]
        positions=np.column_stack([np.interp(station+samples,self.arc,self.reference[:,j]) for j in (0,1)])
        angles=np.interp(station+samples,self.arc,np.unwrap(np.arctan2(
            np.gradient(self.reference[:,1]),np.gradient(self.reference[:,0]))))
        slope=math.tan(float(wrap(pose[2]-heading)))
        bound=self.cfg.candidate_spacing_m*(self.cfg.candidate_count//2)
        targets=sorted({round(o+d,6) for o in np.linspace(-bound,bound,self.cfg.candidate_count)
            for d in (-.5,-.25,0.,.25,.5) if .1<abs(o+d)<=bound
            and (self.cfg.target_limit is None or abs(o+d)<=self.cfg.target_limit)},key=lambda x:abs(x-lateral))
        trials=[(target,transition,curvature) for target in targets for transition in (12.,16.,10.,8.)
            for curvature in ((0.,math.copysign(.06,target-lateral),-math.copysign(.06,target-lateral),
                math.copysign(.1,target-lateral),-math.copysign(.1,target-lateral)) if full_body else
                (math.copysign(.1,target-lateral),math.copysign(.06,target-lateral))) ]
        if not trials:return None
        # Continue enumeration, never a prior collision/road verdict. A small
        # batch keeps latest-input processing responsive while stopped.
        for _ in range(min(32,len(trials))):
            target,transition,curvature=trials[self.recovery_search_cursor%len(trials)]
            self.recovery_search_cursor=(self.recovery_search_cursor+1)%len(trials)
            xy=frenet_curve(samples,positions,angles,lateral,slope,target,transition,curvature)
            xy[0]=pose[:2];xy,yaw,_=resample_curve(xy,self.cfg.step)
            proposal=dict(xy=xy,yaw=yaw,offset=target,end_station=station+length,
                transition_m=transition,global_follow=False,slow_recovery=True,
                recovery_curvature=curvature,body_checked_recovery=full_body)
            if self.validate(proposal,pose,objects)[0]:return proposal
        return None

    def rejoin_objects(self,objects):
        # An occluded blocker must not disappear from the join proof. Retain
        # its last occupied geometry in addition to every current observation.
        return list(objects)+list(self.avoidance_blockers.values())

    def swept_rejoin(self,pose,objects,station,reference,lateral,heading):
        """Prove the actual diagonal join even if the raw centerline is blocked.

        Raw global overlap and a scalar pass gate are not a collision proof for
        a different curve. Every proposed join still checks current body, all
        occupancy, motion prediction, road and physical curvature limits.
        """
        if self.pending_return is not None:
            kept=self.committed(pose,objects,station,reference['horizon_m'],path=self.pending_return)
            if kept is not None:
                self.pending_return=kept
                return kept,dict(valid=True,reason='REVALIDATED_PENDING_WORLD_JOIN',
                    transition_m=kept['transition_m'],remembered_blockers=len(self.avoidance_blockers))
            # A different curve must collect its own distinct-scan evidence.
            self.pending_return=None
            self.return_clear_since=None;self.return_scans=0;self.return_scan=None
        samples=reference['samples'];positions=reference['xy'];angles=reference['yaw']
        preferred=transition_length(pose[3],lateral,self.cfg.transition)
        lengths=list(dict.fromkeys((preferred,max(preferred,20.),16.,20.,24.,32.)))
        fast=self.cfg.fast_global_return_enabled
        if fast:lengths=sorted(set([8.,10.,12.,self.cfg.transition,*lengths]))
        slope=math.tan(float(wrap(pose[2]-heading)))
        checked_objects=self.rejoin_objects(objects)
        failures=[];slower_join=None
        def accept(path,audit):
            nonlocal slower_join
            if fast:
                cap=local_speed_limit(path['xy'],self.cfg.cruise_mps*3.6,
                    deceleration=self.prefix_deceleration,front_buffer=self.cfg.front)/3.6
                audit['entry_speed_cap_mps']=cap
                if abs(pose[3])>cap+.5:
                    if slower_join is None:slower_join=(path,audit)
                    return None
            self.pending_return=path
            return path,audit
        settings=[]
        for transition in lengths:
            pass_distance=max(0.,float(self.pass_station or station)-station)
            delays=list(dict.fromkeys((0.,max(0.,pass_distance-transition*.5),
                                      max(0.,pass_distance-transition*.75),pass_distance)))
            settings.extend((transition,0. if delay<.5 else delay) for delay in delays)
        if fast:settings.sort(key=lambda pair:(sum(pair),pair[1]))
        for transition,delay in settings:
            if delay+transition+1.>samples[-1]:continue
            if delay==0.:
                xy=frenet_curve(samples,positions,angles,lateral,slope,0.,transition)
            else:
                # Prove the hold and diagonal return as one complete curve.
                enter=min(4.,delay/2);merge=delay+transition
                curve=BPoly.from_derivatives([0.,enter,delay,merge],
                    [[lateral,slope,0.],[lateral,0.,0.],[lateral,0.,0.],[0.,0.,0.]])
                offsets=np.where(samples<merge,curve(np.minimum(samples,merge)),0.)
                xy=positions+offsets[:,None]*np.c_[-np.sin(angles),np.cos(angles)]
            xy[0]=pose[:2];xy,yaw,_=resample_curve(xy,self.cfg.step)
            path=dict(xy=xy,yaw=yaw,offset=0.,end_station=station+float(samples[-1]),
                      global_follow=False,swept_rejoin=True,transition_m=float(transition),
                      rejoin_start_station=station+delay,rejoin_end_station=station+delay+transition)
            valid,why=self.validate(path,pose,checked_objects)
            if valid:
                accepted=accept(path,dict(valid=True,transition_m=float(transition),
                    return_delay_m=float(delay),remembered_blockers=len(self.avoidance_blockers),
                    reason='FULL_SWEPT_JOIN_VALIDATED'))
                if accepted is not None:return accepted
                continue
            failures.append(why)
        # A lateral offset of a polyline inherits its tangent discontinuities.
        # Increasing the lateral transition cannot remove a route kink. Try a
        # bounded world-coordinate join from the actual pose instead, keeping
        # every existing local/body/road/tracking-margin validation gate.
        if 'STEERING_LIMIT' in failures:
            if self.rejoin_spline is None:
                self.rejoin_spline=CubicSpline(self.arc,self.reference,axis=0)
            for path in world_rejoin_candidates(self.rejoin_spline,reference,pose,self.cfg):
                valid,why=self.validate(path,pose,checked_objects)
                if valid:
                    accepted=accept(path,dict(valid=True,reason='POSE_ANCHORED_WORLD_JOIN_VALIDATED',
                        transition_m=path['transition_m'],return_delay_m=0.,
                        remembered_blockers=len(self.avoidance_blockers)))
                    if accepted is not None:return accepted
                    continue
                failures.append(why)
        if slower_join is not None:
            self.pending_return=slower_join[0]
            return slower_join
        return None,dict(valid=False,reason='NO_VALID_SWEPT_JOIN',failures=sorted(set(failures)))

    def committed(self,pose,objects,station,horizon,*,path=None):
        p=self.active if path is None else path
        if p is None:return None
        if p.get('swept_rejoin') or p.get('priority_return'):objects=self.rejoin_objects(objects)
        if p.get('maneuver_connector') is not None:
            kept=maneuver_prefix(p['maneuver_connector'],self.reference,self.arc,pose,station,horizon,self.cfg)
            return kept if kept is not None and self.validate(kept,pose,objects)[0] else None
        if p.get('turn_connector') is not None:
            return self.checked_turn_prefix(p['turn_connector'],pose,objects,station,horizon)
        xy=p['xy'];i=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)))
        if len(xy)-i<4:return None
        xy=xy[max(0,i-1):].copy();base_xy=xy.copy();end=p['end_station'];base_end=end;target=min(self.arc[-1],station+horizon)
        # A final fraction of a sample still belongs to the real destination.
        # Extend using the existing lateral offset/tangent, then revalidate the
        # entire connected curve; never snap laterally to the raw goal point.
        terminal_tail=target>=self.arc[-1]-.01 and target>end+1e-5
        if target>end+self.cfg.step or terminal_tail:
            s=np.linspace(end,target,int(math.ceil((target-end)/self.cfg.step))+1)[1:]
            tangent=np.gradient(self.reference,axis=0);a=np.unwrap(np.arctan2(tangent[:,1],tangent[:,0]))
            angles=np.interp(s,self.arc,a)
            tail=np.column_stack([np.interp(s,self.arc,self.reference[:,j]) for j in (0,1)])
            tail+=p['offset']*np.column_stack([-np.sin(angles),np.cos(angles)])
            if len(tail) and np.linalg.norm(tail[0]-xy[-1])<1.:xy=np.vstack([xy,tail]);end=target
        # Six metres is a replanning floor, not a reason to discard a checked
        # mission endpoint. The terminal exemption needs both station coverage
        # and a physical endpoint within the existing .5m entry tolerance.
        terminal_remainder=end>=self.arc[-1]-.01 and np.linalg.norm(xy[-1]-self.reference[-1])<=.5
        if np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()<6. and not terminal_remainder:return None
        yaw=np.unwrap(np.arctan2(np.gradient(xy[:,1]),np.gradient(xy[:,0])))
        kept=dict(p,xy=xy,yaw=yaw,end_station=end,retained=True)
        if self.validate(kept,pose,objects)[0]:return kept
        # A distant occupied tail does not invalidate the already selected
        # local approach. Keep only a fully rechecked finite prefix, and only
        # while measured-speed braking fits. Legacy mode also requires the
        # ordinary avoidance range; the gap policy permits a closer low-speed
        # approach. Never mask current-body or prediction-only hits.
        protected_return=self.cfg.return_full_body_checks and bool(p.get('return_path') or p.get('swept_rejoin') or p.get('priority_return'))
        if self.avoidance_distance_enabled and not p.get('global_follow',False) and not protected_return:
            prefix,speed,audit=checked_collision_prefix(kept,pose,objects,self.cfg,
                self.validate,self.finite_prefix_speed,self.cfg.cruise_mps,
                allow_prediction=self.obstacle_follow_gap_m>0)
            if (prefix is not None and (self.obstacle_follow_gap_m>0 or audit['first_collision_station_m']>self.avoidance_trigger_distance(pose[3]))
                    and speed>=abs(pose[3])
                    and not trajectory_collides(prefix['xy'],prefix['yaw'],objects,
                        replace(self.cfg,cruise_mps=speed),pose[3])):
                prefix['local_approach_validation']=audit
                return prefix
        # Failure to extend a previously checked world curve is a search
        # failure, not proof that its remaining original portion is unsafe.
        # The speed profile below brakes before this finite prefix ends.
        if (self.turn_job is not None or p.get('finite_return_prefix') or p.get('global_follow')
                or p.get('world_rejoin')) and end>base_end:
            yaw=np.unwrap(np.arctan2(np.gradient(base_xy[:,1]),np.gradient(base_xy[:,0])))
            kept=dict(p,xy=base_xy,yaw=yaw,end_station=base_end,retained=True,window_limited=True)
            if self.validate(kept,pose,objects)[0]:return kept
        return None

    def checked_turn_prefix(self,connector,pose,objects,station,horizon):
        if not bounded_curvature(connector['xy'],connector['yaw'],self.cfg.route_curvature_limit):
            if self.turn_cache is connector:self.turn_cache=None
            return None
        # Extending a cache is transactional: an unchecked future tail must
        # never overwrite the already checked world curve we may need to keep.
        trial={k:v.copy() if isinstance(v,np.ndarray) else v for k,v in connector.items()}
        path=connector_prefix(trial,self.reference,self.arc,pose,station,horizon,self.cfg)
        if path is not None and self.validate(path,pose,objects)[0]:
            connector.update(trial);path['turn_connector']=connector;return path
        if self.turn_job is not None or connector.get('geometry_seed'):
            known=max(0.,min(horizon,float(connector['stations'][-1])-station))
            path=connector_prefix(connector,self.reference,self.arc,pose,station,known,self.cfg)
            if path is not None and self.validate(path,pose,objects)[0]:return dict(path,window_limited=True)
        return None

    def obstacle_end(self,obj,station):
        v=np.diff(self.reference,axis=0);length=np.diff(self.arc);center=np.asarray(obj['center'])[:2]
        t=np.clip(np.sum((center-self.reference[:-1])*v,axis=1)/length**2,0.,1.)
        distance=np.linalg.norm(self.reference[:-1]+t[:,None]*v-center,axis=1)
        distance=np.where((self.arc[:-1]>station-5.)&(self.arc[:-1]<station+45.),distance,np.inf)
        i=int(np.argmin(distance));direction=v[i]/length[i];s=self.arc[i]+t[i]*length[i]
        poly=obj.get('polygon')
        radius=float(np.max(np.abs((np.asarray(poly)-center)@direction))) if poly is not None else float(np.linalg.norm(obj['size'][:2]))/2
        return float(s+radius+obj.get('extra_padding',0.)+self.cfg.rear+1.5)

    @staticmethod
    def blocker_identity(obj):
        return ('source',obj['source_id']) if 'source_id' in obj else ('track',obj.get('id'))

    @staticmethod
    def blocker_footprint(obj):
        if obj.get('polygon') is not None:return np.asarray(obj['polygon'],float)
        half=np.asarray(obj['size'],float)[:2]/2.;c,s=math.cos(obj['yaw']),math.sin(obj['yaw'])
        return np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]])*half@np.array([[c,s],[-s,c]])+np.asarray(obj['center'])[:2]

    @classmethod
    def same_blocker_geometry(cls,old,new):
        # Identity alone is insufficient when a tracker recycles an ID. Only
        # chain overlapping consecutive observed footprints; no extrapolated
        # disappearance or distant replacement can authorize cancellation.
        a,b=cls.blocker_footprint(old),cls.blocker_footprint(new)
        if len(a)<3 or len(b)<3 or not np.isfinite(a).all() or not np.isfinite(b).all():return False
        edges=np.vstack([np.roll(a,-1,axis=0)-a,np.roll(b,-1,axis=0)-b])
        axes=np.column_stack([-edges[:,1],edges[:,0]]);axes=axes[np.linalg.norm(axes,axis=1)>1e-9]
        if not len(axes):return False
        x,y=a@axes.T,b@axes.T
        return bool(np.all((x.max(axis=0)>=y.min(axis=0))&(y.max(axis=0)>=x.min(axis=0))))

    def cancel_unexecuted_avoidance(self,global_valid,lateral,heading_error,objects,now,scan_key):
        self.unexecuted_status=dict(eligible=False,departed=self.avoidance_departed,
            remembered_blocker_ids=[key[1] for key in self.avoidance_blockers],
            confirmed_scans=self.unexecuted_scans,reason='NO_AVOIDANCE_MEMORY')
        if self.pass_station is None:return False
        previous_update=self.unexecuted_updated_at
        if not math.isfinite(now) or previous_update is not None and now<previous_update:
            self.unexecuted_clear_since=None;self.unexecuted_scans=0
            self.unexecuted_status.update(reason='CONFIRMATION_TIME_INVALID',confirmed_scans=0)
            return False
        self.unexecuted_updated_at=now
        if previous_update is not None and now-previous_update>.3:
            # A paused planner cannot turn three sparse observations into a
            # continuous clear window. Reuse the existing fresh-state bound.
            self.unexecuted_clear_since=None;self.unexecuted_scans=0
            self.unexecuted_status['confirmation_restarted_reason']='CALLBACK_GAP'
        self.avoidance_departed=bool(self.avoidance_departed or abs(lateral)>.35)
        eligible=(not self.avoidance_departed and global_valid and abs(lateral)<.25
                  and abs(float(wrap(heading_error)))<math.radians(8.) and bool(self.avoidance_blockers))
        status=self.unexecuted_status;status.update(eligible=bool(eligible),departed=self.avoidance_departed)
        status['reason']=('ALREADY_DEPARTED' if self.avoidance_departed else 'GLOBAL_NOT_VALID' if not global_valid
                          else 'NOT_ALIGNED' if abs(lateral)>=.25 or abs(float(wrap(heading_error)))>=math.radians(8.)
                          else 'BLOCKER_MEMORY_MISSING' if not self.avoidance_blockers else 'WAIT_STABLE_OBSERVED_CLEAR')
        if not eligible:
            self.unexecuted_clear_since=None;self.unexecuted_scans=0
        if scan_key==self.unexecuted_scan:
            status['confirmed_scans']=self.unexecuted_scans;return False
        self.unexecuted_scan=scan_key
        observed=True
        for key,old in list(self.avoidance_blockers.items()):
            matches=[o for o in objects if self.blocker_identity(o)==key]
            if len(matches)!=1:
                observed=False;continue
            current=matches[0];seen=current.get('last_observed');previous=old.get('last_observed')
            if (not isinstance(seen,(int,float)) or not isinstance(previous,(int,float))
                    or not math.isfinite(seen) or not math.isfinite(previous) or not previous<seen<=now
                    or not self.same_blocker_geometry(old,current)):
                observed=False;continue
            self.avoidance_blockers[key]=deepcopy(current)
        if not eligible or not observed:
            if eligible:status['reason']='BLOCKER_NOT_OBSERVED_OR_NOT_ASSOCIATED'
            self.unexecuted_clear_since=None;self.unexecuted_scans=0;status['confirmed_scans']=0;return False
        if self.unexecuted_clear_since is None:self.unexecuted_clear_since=now
        self.unexecuted_scans+=1
        confirmed=now-self.unexecuted_clear_since>=.3 and self.unexecuted_scans>=3
        status.update(confirmed_scans=self.unexecuted_scans,clear_duration_s=max(0.,now-self.unexecuted_clear_since),
            reason='OBSERVED_CLEAR_CONFIRMED' if confirmed else 'WAIT_STABLE_OBSERVED_CLEAR')
        return confirmed

    def clear_avoidance_memory(self):
        self.avoidance_departed=False;self.avoidance_blockers={}
        self.unexecuted_clear_since=None;self.unexecuted_scan=None;self.unexecuted_scans=0
        self.unexecuted_updated_at=None

    def finite_prefix_speed(self,path,pose,limit):
        # A collision-truncated endpoint already includes the complete front
        # body and collision margin. Reserve the requested bumper gap only;
        # ordinary finite windows still need their original front reserve.
        reserve=self.cfg.front
        if path.get('braking_prefix') and self.obstacle_follow_gap_m>0:
            reserve=max(0.,self.obstacle_follow_gap_m-self.cfg.margin)
        return finite_prefix_speed_limit(path['xy'],pose,limit,reserve,
            self.prefix_reaction,self.prefix_deceleration)

    def global_window(self,station,horizon):
        """An immutable route window, independent of advisory lattice slots."""
        if not np.isfinite(self.reference).all() or not np.isfinite(self.arc).all():
            raise ValueError('Nonfinite global reference')
        remaining=float(self.arc[-1]-station);length=min(float(horizon),remaining)
        if not math.isfinite(length) or length<=0. or station<0.:raise ValueError('Invalid global window')
        samples=np.r_[np.arange(0.,length,self.cfg.step),length]
        if len(samples)<3:raise ValueError('Global window too short')
        xy=np.column_stack([np.interp(station+samples,self.arc,self.reference[:,j]) for j in (0,1)])
        # Heading must describe the geometry actually sent to the follower.
        # Interpolated sparse-route tangents can conceal a sharp XY corner.
        xy,yaw,_=resample_curve(xy,self.cfg.step)
        return dict(xy=xy,yaw=yaw,offset=0.,end_station=station+length,global_follow=True,raw_global=True)

    def finite_return_prefix(self,result,pose,objects):
        """Keep a checked local join when only its later global tail is too tight.

        This is restricted to the original zero-offset Frenet candidate after
        passing a remembered blocker. Never crop an obstruction or an entry
        turn failure. The returned finite window retains the local limit and
        the normal stopping-distance bound until an extension is validated.
        """
        ref=result['reference'];station=ref['station'];paths=result['paths']
        if self.pass_station is None or station<self.pass_station or not paths:return None
        source=paths[len(paths)//2]
        if source['obstacle_blocked'] or abs(source['offset_m'])>1e-9 or abs(ref['lateral'])<=.35:return None
        xy=source['xy'];yaw=source['yaw']
        if self.validate(dict(xy=xy,yaw=yaw,global_follow=False),pose,objects)[1]!='STEERING_LIMIT':return None
        # The display flag describes detected occupancy, whereas execution
        # also predicts moving objects. Prove the entire uncropped geometry
        # against the latest objects and mapped road at the physical limit;
        # only the stricter local curvature failure may be deferred.
        if not self.validate(dict(xy=xy,yaw=yaw,global_follow=True),pose,objects)[0]:return None
        transition=min(self.cfg.transition,ref['horizon_m'])
        ref_k=float(np.gradient(ref['yaw'],ref['samples'])[0])
        slope=math.tan(float(wrap(pose[2]-ref['heading'])))*(1-ref_k*ref['lateral'])
        raw=frenet_curve(ref['samples'],ref['xy'],ref['yaw'],ref['lateral'],slope,0.,transition)
        raw[0]=pose[:2]
        generated,generated_yaw,arc=resample_curve(raw,self.cfg.step)
        # Reject held/refined/display replacements: the zero-offset join proof
        # below applies only to this exact current Frenet construction.
        if generated.shape!=xy.shape or not np.allclose(generated,xy,rtol=0.,atol=1e-10):return None
        if not np.allclose(generated_yaw,yaw,rtol=0.,atol=1e-10):return None
        ds=np.diff(arc);limit=min(self.cfg.max_curvature,self.cfg.route_curvature_limit)
        bad=np.r_[np.flatnonzero(np.abs(np.gradient(yaw,arc))>limit),
                  np.flatnonzero(np.abs(np.diff(yaw)/ds)>limit)+1]
        if not len(bad):return None
        end=int(bad.min());join=int(np.searchsorted(ref['samples'],transition))
        raw_arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(raw,axis=0),axis=1))]
        if end<3 or join>=len(raw_arc) or arc[end-1]<raw_arc[join]+self.cfg.front+self.cfg.rear:return None
        path=dict(xy=xy[:end].copy(),yaw=yaw[:end].copy(),offset=0.,global_follow=False,
            end_station=station+float(np.interp(arc[end-1],raw_arc,ref['samples'])),
            window_limited=True,finite_return_prefix=True)
        return path if self.validate(path,pose,objects)[0] else None

    def request_controller_curve(self):
        """Ask the geometry worker for a trackable alternative; grant no motion."""
        if not self.turn_settings.enabled or self.turn_job is None:return False
        self.controller_curve_requested=True
        self.turn_cache=None
        return True

    def update(self,result,pose,objects,now,scan_key):
        pose=np.asarray(pose,float);ref=result['reference'];station=ref['station'];horizon=ref['horizon_m']
        if (self.cruise_lane_change_enabled and self.pass_station is None
                and (self.active is None or self.active.get('global_follow',False))):
            # Slow measured speed after an earlier maneuver must not shrink
            # the next search to a short, sharp lane-change window.
            horizon=max(horizon,min(self.cfg.maximum_horizon_m,
                transition_length(self.cfg.cruise_mps,6.,self.cfg.transition,
                    lateral_acceleration_mps2=.8)+self.cfg.front+2.))
        station,lateral,heading,_=projection(self.reference,pose,station,forward_window=12.)
        if (self.controller_curve_requested and self.turn_cache is not None
                and station>=self.turn_cache['release_station']):
            self.controller_curve_requested=False
        try:
            if not result.get('input_valid',True) or ref.get('source')!='GLOBAL_PATH':raise ValueError('Global input unavailable')
            global_path=self.global_window(station,horizon)
            global_valid,global_reason=self.validate(global_path,pose,objects)
            # Full validation already checked this exact trajectory before any
            # road result or VALIDATED. Reuse that evidence on normal driving;
            # early geometry/entry failures still need their own obstruction
            # check so they cannot become lateral-avoidance requests.
            if global_reason=='FULL_BODY_COLLISION':global_blocked=True
            elif global_reason in ('VALIDATED','MAPPED_ROAD_UNAVAILABLE','OUTSIDE_MAPPED_ROAD','CURRENT_BODY_OUTSIDE_ROAD'):
                global_blocked=False
            else:global_blocked=trajectory_collides(global_path['xy'],global_path['yaw'],objects,self.cfg,pose[3])
        except (ValueError,KeyError,IndexError) as error:
            result['global_path_safety']=dict(blocked=None,execution_valid=False,reason='GLOBAL_REFERENCE_INVALID: '+str(error),
                source='GLOBAL_PATH',evaluated_horizon_m=0.)
            self.mode='STOPPED'
            return dict(path=None,state=self.mode,reason=result['global_path_safety']['reason'],speed_mps=0.,terminal=False)
        result['global_path_safety']=dict(blocked=bool(global_blocked),execution_valid=bool(global_valid),reason=global_reason,
            source='GLOBAL_PATH',evaluated_horizon_m=float(global_path['end_station']-station))
        trigger=self.avoidance_trigger_distance(pose[3])
        result['obstacle_interaction']=dict(enabled=self.avoidance_distance_enabled,trigger_distance_m=trigger,
            decision='NORMAL_GLOBAL' if not global_blocked else 'AVOID_NEAR_OR_UNCERTAIN')
        if (self.avoidance_distance_enabled and not getattr(self.cfg,'distance_candidate_selection_enabled',False)
                and self.pass_station is None and global_reason=='FULL_BODY_COLLISION'
                and abs(lateral)<.25 and abs(float(wrap(pose[2]-heading)))<math.radians(8.)):
            prefix,speed,evidence=checked_collision_prefix(global_path,pose,objects,self.cfg,
                self.validate,self.finite_prefix_speed,self.cfg.cruise_mps,
                allow_prediction=self.obstacle_follow_gap_m>0)
            result['obstacle_interaction']['approach_validation']=evidence
            if prefix is not None:
                # A braking prefix can request less than cruise. Also check
                # crossing objects at that later arrival time; preserving the
                # original cruise prediction alone is insufficient here.
                capped_clear=not trajectory_collides(prefix['xy'],prefix['yaw'],objects,
                    replace(self.cfg,cruise_mps=speed),pose[3])
                evidence['capped_target_prediction_clear']=bool(capped_clear)
                if not capped_clear:
                    prefix=None
                    result['obstacle_interaction']['approach_rejected_reason']='CROSSING_AT_CAPPED_TARGET'
            approach_allowed=prefix is not None and evidence['first_collision_station_m']>trigger
            result['obstacle_interaction']['approach_allowed']=bool(approach_allowed)
            if approach_allowed and not self.early_avoidance_search_enabled:
                self.active=prefix;self.mode='FOLLOW_GLOBAL'
                result['obstacle_interaction']['decision']='APPROACH_FAR_OBSTACLE'
                result['selected_index']=None
                return dict(path=prefix,state=self.mode,reason='APPROACH_FAR_OBSTACLE: checked global braking prefix before avoidance range',
                    speed_mps=speed,terminal=False)
        # Reuse the shared motion prediction for evidence as well as the gate.
        # A display slot can have a different entry curve and different hits.
        blocker_hits=(trajectory_collision_obstacles(global_path['xy'],global_path['yaw'],objects,self.cfg,pose[3])
            if global_blocked else np.zeros(len(objects),bool))
        global_blockers=[o for o,hit in zip(objects,blocker_hits) if hit]
        if self.cruise_lane_change_enabled and global_blocked:
            present=collision_mask(global_path['xy'],global_path['yaw'],objects,self.cfg)
            hit=np.flatnonzero(present)
            path_arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(global_path['xy'],axis=0),axis=1))]
            distance=float(path_arc[hit[0]]) if len(hit) else None
            result['obstacle_interaction'].update(first_occupied_distance_m=distance,
                time_to_occupied_s=(distance/max(abs(pose[3]),.3) if distance is not None else None),
                distance_basis='FULL_BODY_CURRENT_OCCUPANCY_ALONG_GLOBAL',
                dynamic_prediction_blocked_without_present_hit=not bool(len(hit)))
        if self.avoidance_distance_enabled and global_blockers:
            arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(global_path['xy'],axis=0),axis=1))]
            near=[]
            for obj in global_blockers:
                dynamic=(np.linalg.norm(obj.get('velocity',[0.,0.]))>1e-6 or obj.get('velocity_uncertainty',0.)>0
                    or abs(obj.get('turn_rate',0.))>1e-6)
                indices=np.flatnonzero(collision_mask(global_path['xy'],global_path['yaw'],[obj],self.cfg))
                if dynamic or not len(indices) or arc[indices[0]]<=trigger:near.append(obj)
            # Every object remains in search/validation. Scope only the pass
            # memory to this encounter, rather than every distant detection.
            result['obstacle_interaction']['encounter_blocker_ids']=[o.get('id') for o in near]
            if near or self.pass_station is not None:global_blockers=near
            # If an initial far approach could not be validated, retain the
            # original conservative memory rather than inventing a pass gate.
        canceled=self.cancel_unexecuted_avoidance(global_valid,lateral,pose[2]-heading,objects,now,scan_key)
        distance_audit=dict(enabled=getattr(self.cfg,'distance_candidate_selection_enabled',False),active=False,
                            distance_m=None,allowed_indices=[],selected_index=None)
        if distance_audit['enabled'] and global_blocked:
            distance_audit.update(distance_selection(pose,global_blockers,self.cfg.front,
                self.distance_pair,self.cfg.distance_candidate_hysteresis_m))
        self.distance_pair=tuple(distance_audit['preferred_indices']) if distance_audit['active'] else None
        result['distance_candidate_selection']=distance_audit
        distance_allowed=distance_audit['allowed_indices'] if distance_audit['active'] else None
        result['unexecuted_avoidance']=dict(self.unexecuted_status,canceled=bool(canceled))
        if canceled:
            self.active=None;self.pass_station=None;self.mode='FOLLOW_GLOBAL';self.clear_avoidance_memory()
            self.pending_maneuver=None;self.maneuver_clear_since=None;self.maneuver_clear_scan=None;self.maneuver_clear_scans=0
            self.return_clear_since=None;self.return_scans=0;self.return_scan=None
        paths=result['paths'];center=len(paths)//2
        # Advisory samples may have been generated before the latest state
        # arrived. A new proposal must cover the actual current world window;
        # never relabel an old, shorter curve with a later end station.
        length=min(horizon,float(self.arc[-1]-station))
        samples=np.r_[np.arange(0.,length,self.cfg.step),length]
        positions=np.column_stack([np.interp(station+samples,self.arc,self.reference[:,j]) for j in (0,1)])
        tangent=np.unwrap(np.arctan2(np.gradient(self.reference[:,1]),np.gradient(self.reference[:,0])))
        angles=np.interp(station+samples,self.arc,tangent)
        current_reference=dict(source='GLOBAL_PATH',samples=samples,xy=positions,yaw=angles,station=station,
            lateral=lateral,heading=heading,horizon_m=length)
        ref_k=float(np.gradient(angles,samples)[0])
        slope=math.tan(float(wrap(pose[2]-heading)))*(1-ref_k*lateral)
        def convert(p,transition_override=None):
            offset=p['offset_m']
            if abs(offset)>.1 and self.arc[-1]-station<=horizon+.01:return None
            if getattr(self.cfg,'polyline_local_paths',False) and 'xy' in p and 'yaw' in p and transition_override is None:
                # Authorize the displayed world curve against the newest
                # inputs, instead of rebuilding a different curve in its slot.
                return dict(xy=p['xy'].copy(),yaw=p['yaw'].copy(),offset=offset,
                    end_station=ref['station']+ref['horizon_m'],transition_m=self.cfg.transition,
                    global_follow=abs(offset)<.1 and abs(ref['lateral'])<.35,
                    source_geometry='DISPLAYED_CANDIDATE')
            transition=min(self.cfg.transition,length)
            if self.smooth_avoidance_enabled and not getattr(self.cfg,'polyline_local_paths',False) and abs(offset-lateral)>.1:
                design_speed=max(abs(pose[3]),self.cfg.cruise_mps) if self.cruise_lane_change_enabled else pose[3]
                transition=transition_length(design_speed,offset-lateral,self.cfg.transition,
                    lateral_acceleration_mps2=.8 if self.cruise_lane_change_enabled else 1.5)
                if transition_override is not None:transition=transition_override
                # Do not compress a high-speed maneuver into a short window.
                if transition>length:return None
            xy=frenet_curve(samples,positions,angles,lateral,slope,offset,transition);xy[0]=pose[:2]
            if self.arc[-1]-station<=horizon+.01:xy[-1]=self.reference[-1]
            xy,yaw,_=resample_curve(xy,self.cfg.step)
            return dict(xy=xy,yaw=yaw,offset=offset,end_station=station+length,
                transition_m=transition,global_follow=abs(offset)<.1 and abs(lateral)<.35)
        errors={};eligible=[]
        for p in paths:
            p['execution_valid']=False;p['execution_reason']='DETECTED_COLLISION' if p['obstacle_blocked'] else 'NOT_SELECTED'
        def checked(p):
            ok,reason=self.validate(p,pose,objects);return p if ok else None,reason
        def checked_offset(p):
            proposal,reason=checked(convert(p))
            if proposal is not None or not self.smooth_avoidance_enabled:return proposal,reason
            # Close sequential obstacles can require a shorter maneuver. Try
            # longest-first alternatives, each with full occupancy/road proof;
            # curvature/guardian speed limits still govern the accepted shape.
            delta=abs(p['offset_m']-lateral)
            design_speed=max(abs(pose[3]),self.cfg.cruise_mps) if self.cruise_lane_change_enabled else pose[3]
            preferred=transition_length(design_speed,delta,self.cfg.transition,
                lateral_acceleration_mps2=.8 if self.cruise_lane_change_enabled else 1.5)
            # A comfort transition is a preference, not a geometric minimum.
            # Search shorter joins even in the normal (non-cruise) mode.
            # Full-body sweep, mapped road, physical curvature and downstream
            # speed/guardian checks remain mandatory for every proposal.
            lengths=sorted({transition_length(pose[3],delta,self.cfg.transition),48.,40.,32.,24.,16.,12.,10.,8.,6.},reverse=True)
            for transition in lengths:
                if transition>=preferred or transition>length:continue
                proposal,reason=checked(convert(p,transition))
                if proposal is not None:
                    # Tight curves have larger closed-loop entry error than
                    # cruise-sized transitions. A merely tangent nominal
                    # centerline is not a usable close-obstacle maneuver.
                    if trajectory_collides(proposal['xy'],proposal['yaw'],objects,
                            replace(self.cfg,margin=self.cfg.margin+.75),pose[3]):
                        reason='CLOSE_MANEUVER_TRACKING_MARGIN';continue
                    proposal['close_obstacle_transition']=True
                    proposal['tracking_buffer_m']=.75
                    return proposal,reason
            return None,reason
        central=global_path if global_valid else None
        # A checked immutable global curve takes precedence. Previously we
        # revalidated a separate display-center curve, only to discard that
        # result immediately. A blocked global likewise cannot use it here.
        if not global_valid and not global_blocked and paths and not paths[center]['obstacle_blocked']:
            proposal=convert(paths[center]);central,reason=checked(proposal);errors[center]=reason
            if central is None and reason=='STEERING_LIMIT':
                current_paths=list(paths);current_paths[center]=dict(paths[center],xy=proposal['xy'],yaw=proposal['yaw'])
                central=self.finite_return_prefix(dict(result,reference=current_reference,paths=current_paths),pose,objects)
        required_return_station=(float(self.pass_station-1.5+self.cfg.margin) if self.pass_station is not None else None)
        rear_passed=bool(required_return_station is None or station>=required_return_station)
        returning_active=bool(self.active is not None and (self.mode=='RETURN_GLOBAL'
            or self.active.get('return_path') or self.active.get('swept_rejoin') or self.active.get('priority_return')))
        return_start_ready=not self.cfg.return_full_body_checks or rear_passed or returning_active
        if self.cfg.return_full_body_checks:
            result['return_clearance']=dict(rear_passed=rear_passed,required_station_m=required_return_station,
                remaining_m=max(0.,required_return_station-station) if required_return_station is not None else 0.)
        if (self.swept_rejoin_enabled and return_start_ready and (distance_allowed is None or self.cfg.fast_global_return_enabled)
                and abs(lateral)>.35
                and (self.active is None or not self.active.get('swept_rejoin'))
                and ((self.pass_station is not None and self.active is not None)
                     or (central is None and not global_blocked))):
            join,audit=self.swept_rejoin(pose,objects,station,current_reference,lateral,heading)
            result['swept_global_rejoin']=audit
            if join is not None:central=join
        # Road-boundary failures also need a constrained connector search.
        # Keeping only an old finite prefix cannot make its future tail valid.
        # Fitted proposals still pass the exact body/road/collision checks.
        needs_geometry_fit=(not global_valid and global_reason in ('STEERING_LIMIT','OUTSIDE_MAPPED_ROAD')) or errors.get(center)=='STEERING_LIMIT'
        ready_turn=None
        if (self.enable_global_geometry_seed and self.pending_global_geometry_seed is not None and self.pass_station is None
                and not global_blocked and not global_valid and global_reason in ('STEERING_LIMIT','ENTRY_MISMATCH','OUTSIDE_MAPPED_ROAD')
                and self.committed(pose,objects,station,horizon) is None):
            connector,seed_reason=build_global_connector(self.pending_global_geometry_seed,self.reference,pose,self.road,self.cfg,
                objects,self.validate,station,horizon,self.global_geometry_seed_context,self.turn_settings.max_deviation_m)
            result['global_geometry_seed']=dict(accepted=False,reason=seed_reason,geometry_only=True)
            if connector is not None:
                ready_turn=self.checked_turn_prefix(connector,pose,objects,station,horizon)
                if ready_turn is not None:
                    self.turn_cache=connector;self.pending_global_geometry_seed=None
                    result['global_geometry_seed']['accepted']=True
        if self.turn_job is not None and self.turn_settings.enabled and paths and not global_blocked:
            # Start fitting before a corner enters the 35m execution window.
            tangent=np.unwrap(np.arctan2(np.gradient(self.reference[:,1]),np.gradient(self.reference[:,0])))
            curvature=np.abs(np.gradient(tangent,self.arc))
            ahead=(self.arc>=station)&(self.arc<=station+horizon+self.turn_settings.preview_extension_m)
            need=self.controller_curve_requested or needs_geometry_fit or bool(np.any(curvature[ahead]>self.cfg.route_curvature_limit))
            if self.turn_cache is not None:
                p=self.checked_turn_prefix(self.turn_cache,pose,objects,station,horizon)
                if (p is not None and p.get('window_limited')
                        and self.finite_prefix_speed(p,pose,self.cfg.cruise_mps)<=1e-6):
                    # A still-enterable curve can have no usable forward
                    # braking room. It must not pin the cache/release gate and
                    # repeatedly win selection over a newly solved full curve.
                    result['exhausted_turn_cache_retired']=True
                    self.turn_cache=None;ready_turn=None
                elif p is not None:ready_turn=p
                elif self.turn_cache is not None and np.linalg.norm(self.turn_cache['xy'][0]-pose[:2])>2.:self.turn_cache=None
            if (need and ready_turn is None) or (ready_turn is not None and ready_turn.get('window_limited')):
                fitted=self.turn_job.poll(self.reference,pose,self.road,self.cfg,station,horizon,self.turn_settings,now,
                    commitment=self.turn_cache if ready_turn is not None and ready_turn.get('window_limited') else None)
                result['turn_worker']=dict(self.turn_job.audit)
                if fitted is not None:
                    p=self.checked_turn_prefix(fitted,pose,objects,station,horizon)
                    if p is not None:self.turn_cache=fitted;ready_turn=p
        if (self.mode=='RETURN_GLOBAL' and not global_blocked and (self.pass_station is None or station>=self.pass_station)
                and abs(lateral)<.25 and abs(float(wrap(pose[2]-heading)))<math.radians(8.)):
            self.active=None;self.pass_station=None;self.mode='FOLLOW_GLOBAL'
            self.clear_avoidance_memory()
        # A plain old global curve cannot win over this freshly validated
        # global window. Retain full committed-curve validation for avoidance,
        # return and turn connectors, where that evidence actually selects it.
        plain_global_priority=(global_valid and not self.controller_curve_requested and self.pass_station is None
            and (self.active is None or self.active.get('turn_connector') is None))
        held=None if plain_global_priority else self.committed(pose,objects,station,horizon)
        # A collision-truncated curve is braking room, not a completed
        # avoidance. Its offset still names the old target even when the
        # retained geometry ends before the lateral maneuver. Never let that
        # metadata suppress a fresh search for a full executable curve.
        braking_held=held if held is not None and held.get('braking_prefix') else None
        if braking_held is not None:held=None
        selected=None;reason=None
        passed=self.pass_station is not None and station>=self.pass_station
        if ready_turn is not None and central is None and not global_blocked:
            central=ready_turn  # Existing pass/three-scan return gate still applies.
        if (self.cfg.return_full_body_checks and central is not None
                and (self.pass_station is not None or self.mode=='RETURN_GLOBAL'
                     or self.active is not None and abs(self.active.get('offset',0.))>.1)):
            proposal=dict(central,return_path=True)
            safe,return_reason=(self.validate(proposal,pose,objects) if return_start_ready else (False,'BLOCKER_REAR_NOT_CLEAR'))
            result['return_body_check']=dict(valid=safe,reason=return_reason)
            central=proposal if safe else None
        return_ready=False
        continuity_return=False
        preparing_return_cap=None
        if self.prioritize_global_return:
            full_join=central is not None and central.get('swept_rejoin',False)
            eligible=((passed or full_join) and (not global_blocked or full_join) and central is not None and self.active is not None
                and not (held is not None and held.get('priority_return')))
            monitor=self.external_return_confirmation
            independent=(monitor is not None and eligible and central is not None
                and not central.get('turn_connector') and not central.get('maneuver_connector'))
            external_audit={}
            if independent:
                monitor.offer(self,central,now)
                approved,external_audit=monitor.ready(self,now)
                checked_join=(self.committed(pose,objects,station,horizon,path=approved)
                    if approved is not None else None)
                return_ready=checked_join is not None
                if return_ready:central=checked_join
                elif approved is not None:monitor.clear(self)
            else:
                if monitor is not None:monitor.clear(self)
                return_ready=self.confirm_return(eligible,now,scan_key)
            immediate_proof=(full_join or (self.cfg.fast_global_return_enabled and central is not None
                and passed and self.validate(central,pose,self.rejoin_objects(objects))[0]))
            immediate_return=bool(self.immediate_safe_return_enabled and eligible and immediate_proof)
            if immediate_return:
                # This exact join was fully validated on this update, including
                # remembered blockers and the extra tracking margin. Neither
                # the pass-station gate nor confirmation debounce adds proof.
                return_ready=True
            if (self.continuous_return_enabled and not return_ready and eligible and full_join
                    and self.active is not None):
                # Consensus is a stability preference, not a reason to run a
                # safe finite curve out. This alternative has already passed
                # full present/remembered occupancy, tracking margin, entry,
                # curvature and road checks on the current decoded scan.
                xy=self.active['xy'];d=np.diff(xy,axis=0);lengths=np.linalg.norm(d,axis=1)
                if len(lengths) and np.all(lengths>1e-6):
                    fraction=np.clip(np.sum((pose[:2]-xy[:-1])*d,axis=1)/lengths**2,0.,1.)
                    i=int(np.argmin(np.linalg.norm(xy[:-1]+fraction[:,None]*d-pose[:2],axis=1)))
                    remaining=float((1-fraction[i])*lengths[i]+lengths[i+1:].sum())
                    v=abs(float(pose[3]));reserve=self.cfg.front+v*(self.prefix_reaction+.5)+v*v/(2*self.prefix_deceleration)+2.
                    if remaining<=reserve:
                        return_ready=True;continuity_return=True
            if (self.continuous_return_enabled or self.immediate_safe_return_enabled) and return_ready and central is not None and held is not None:
                entry_cap=local_speed_limit(central['xy'],self.cfg.cruise_mps*3.6,
                    deceleration=self.prefix_deceleration,front_buffer=self.cfg.front)/3.6
                if abs(pose[3])>entry_cap+.5:
                    # Brake smoothly on the still-safe committed curve before
                    # entering a tighter join; never demand instantaneous yaw
                    # or speed changes merely to avoid a window-end stop.
                    preparing_return_cap=entry_cap;return_ready=False;continuity_return=False
            result['priority_global_return']=dict(eligible=bool(eligible),confirmed=bool(return_ready),
                confirmed_scans=self.return_scans,passed_blocker=bool(passed),global_blocked=bool(global_blocked),
                connector_valid=central is not None,confirmation_reason=self.return_confirmation_reason,
                callback_gap_s=self.return_callback_gap_s,
                clear_duration_s=None if self.return_clear_since is None else now-self.return_clear_since)
            result['priority_global_return'].update(external_audit,confirmed=bool(return_ready))
            result['priority_global_return']['continuity_return']=bool(continuity_return)
            result['priority_global_return']['immediate_safe_return']=bool(immediate_return and return_ready)
            result['priority_global_return']['preparing_speed_mps']=preparing_return_cap
        fast_return_priority=(self.cfg.fast_global_return_enabled and (return_ready or
            (held is not None and (held.get('swept_rejoin') or held.get('priority_return')))))
        if result.get('priority_global_return') is not None:
            result['priority_global_return']['fast_return_priority']=bool(fast_return_priority)
        if distance_allowed is not None and not fast_return_priority:
            # Distance sets the first pair to try. Obstruction of that pair
            # must not suppress another usable lateral candidate.
            kept_index=None
            if held is not None and not held.get('braking_prefix') and not (held.get('window_limited') and self.finite_prefix_speed(held,pose,self.cfg.cruise_mps)<=1e-6):
                kept_index=next((p['index'] for p in paths if abs(p['offset_m']-held['offset'])<1e-6),None)
                if kept_index is None and held.get('body_checked_recovery'):
                    kept_index=min(distance_allowed,key=lambda i:abs(paths[i]['offset_m']-held['offset']))
            preferred=self.active['offset'] if self.active is not None else 0.
            narrow_fallback=None
            if self.cfg.retain_avoidance_until_blocked and kept_index in distance_allowed:
                selected=held
                group=next(group for group in distance_audit['candidate_groups'] if kept_index in group)
                distance_audit.update(fallback_used=group!=distance_audit['candidate_groups'][0],
                    selected_group=group,reason='RETAIN_VALIDATED_AVOIDANCE',retained_across_distance_band=True)
            for tier,group in enumerate(distance_audit['candidate_groups']):
                if selected is not None:break
                if kept_index in group:selected=held
                choices=ranked_candidates([p for p in paths if p['index'] in group],preferred,objects,
                    self.cfg.candidate_preferred_clearance_m)
                for candidate in choices:
                    if selected is not None:break
                    proposal,why=checked(convert(candidate));errors[candidate['index']]=why
                    candidate['execution_valid']=proposal is not None;candidate['execution_reason']=why
                    if proposal is not None:
                        if (self.cfg.retain_avoidance_until_blocked and self.cfg.polyline_local_paths
                                and self.cfg.candidate_preferred_clearance_m>0
                                and line_clearance(proposal['xy'],objects)<self.cfg.candidate_preferred_clearance_m):
                            if narrow_fallback is None:narrow_fallback=(proposal,tier,group)
                            continue
                        selected=proposal;break
                if selected is not None:
                    distance_audit.update(fallback_used=tier>0,selected_group=group,
                        reason='FALLBACK_PAIR' if tier else 'PREFERRED_PAIR')
                    break
            if selected is None and narrow_fallback is not None:
                selected,tier,group=narrow_fallback
                distance_audit.update(fallback_used=tier>0,selected_group=group,reason='NARROW_VALID_FALLBACK')
            if selected is None:
                selected=self.stopped_avoidance(pose,objects,station,horizon,lateral,heading,full_body=True)
                distance_audit['recovery_search_cursor']=self.recovery_search_cursor
                if selected is None:
                    self.mode='STOPPED';result['selected_index']=None
                    distance_audit['reason']='ALL_LATERAL_CANDIDATES_UNAVAILABLE'
                    return dict(path=None,state=self.mode,reason='DISTANCE_CANDIDATES_UNAVAILABLE: '+','.join(map(str,distance_allowed)),
                                speed_mps=0.,terminal=False)
                index=min(distance_allowed,key=lambda i:abs(paths[i]['offset_m']-selected['offset']))
                group=next(g for g in distance_audit['candidate_groups'] if index in g)
                distance_audit.update(fallback_used=True,selected_group=group,reason='BODY_CHECKED_STEERING_RECOVERY')
            self.mode='FOLLOW_LOCAL'
            reason=('DISTANCE_FALLBACK: ' if distance_audit['fallback_used'] else 'DISTANCE_CANDIDATES: ')+','.join(map(str,distance_audit['selected_group']))
            if distance_audit.get('retained_across_distance_band'):reason='Keep validated avoidance until blocked or passed'
        elif (global_valid and self.pass_station is None
                and not (self.controller_curve_requested and ready_turn is not None) and not (held is not None and held.get('turn_connector') is not None
                and not held['turn_connector'].get('geometry_seed') and station<held['turn_connector']['release_station'])):
            selected=global_path;self.mode='FOLLOW_GLOBAL';reason='Follow safe immutable global path'
            if canceled:reason='Cancel unexecuted avoidance: original blocker observed clear on stable global path'
        elif (ready_turn is not None and self.pass_station is None
                and (station<ready_turn['turn_connector']['release_station'] or central is None)):
            selected=ready_turn;self.mode='FOLLOW_GLOBAL';reason='Follow asynchronously validated global connector'
        elif (held is not None and held.get('window_limited') and self.pass_station is None
                and central is None and not global_blocked):
            selected=held;self.mode='FOLLOW_GLOBAL';reason='Keep safe finite prefix while fitting next corner'
        elif return_ready:
            selected=dict(central,priority_return=True);self.mode='RETURN_GLOBAL'
            reason=('SWEPT_GLOBAL_RETURN: checked diagonal join on fresh scans'
                    if selected.get('swept_rejoin') else 'PRIORITY_GLOBAL_RETURN: passed blocker and checked full join on fresh scans')
            if continuity_return:reason='CONTINUOUS_GLOBAL_RETURN: fresh full join before finite window expires'
            if immediate_return:reason='IMMEDIATE_SAFE_GLOBAL_RETURN: freshly validated full join'
        elif held is not None and (held.get('swept_rejoin') or
                (self.cfg.fast_global_return_enabled and held.get('priority_return'))):
            selected=held;self.mode='RETURN_GLOBAL';reason='Keep fully revalidated diagonal global join'
        elif held is not None and held.get('maneuver_connector') is not None:
            selected=held
            returning=held['maneuver_connector'].get('global_rejoin',False) or station>=held['maneuver_connector']['return_start_station']
            self.mode='RETURN_GLOBAL' if returning else 'FOLLOW_LOCAL'
            reason='Keep validated world return connector' if returning else 'Pass blocker on committed local connector'
        elif (held is not None and held.get('turn_connector') is not None and not global_blocked
                and (station<held['turn_connector']['release_station'] or central is None)):
            selected=held;self.mode='RETURN_GLOBAL' if self.pass_station is not None else 'FOLLOW_GLOBAL';reason='Keep curvature-feasible global connector'
        elif self.active is not None and abs(self.active['offset'])>.1:
            if passed and not global_blocked and central is not None:
                if not self.prioritize_global_return:
                    if self.return_clear_since is None:self.return_clear_since=now
                    if scan_key!=self.return_scan:self.return_scans+=1;self.return_scan=scan_key
                if (return_ready if self.prioritize_global_return else now-self.return_clear_since>=.3 and self.return_scans>=3):
                    selected=central;self.mode='RETURN_GLOBAL';reason='Passed blocker; safe full global connector confirmed'
            elif not (self.prioritize_global_return and central is not None and central.get('swept_rejoin')):
                self.return_clear_since=None;self.return_scans=0;self.return_scan=None
            if selected is None and held is not None:
                selected=held;self.mode='FOLLOW_LOCAL';reason='Keep safe committed world curve'
        elif self.active is not None and self.pass_station is not None and held is not None and not global_blocked:
            selected=held;self.mode='RETURN_GLOBAL' if passed else 'FOLLOW_LOCAL';reason='Keep validated return curve until aligned'
        elif held is not None and self.pass_station is None and not global_blocked and abs(held['offset'])<.1:
            selected=held;self.mode='FOLLOW_GLOBAL';reason='Keep safe global world curve during recalculation'
        elif central is not None and (self.pass_station is None or passed):
            selected=central
            self.mode='RETURN_GLOBAL' if selected.get('swept_rejoin') else 'FOLLOW_GLOBAL'
            reason='Follow validated world join to global path' if selected.get('swept_rejoin') else 'Follow global-based central local path'
        if selected is None:
            ranked=sorted((p for p in paths if global_blocked and abs(p['offset_m'])>.1
                           and (self.smooth_avoidance_enabled or not p['obstacle_blocked'])),key=lambda p:(
                abs(p['offset_m'])+.4*abs(p['offset_m']-(self.active['offset'] if self.active else 0.)),p['index']))
            if self.active is not None and abs(self.active['offset'])>.1:
                same=[p for p in ranked if p['offset_m']*self.active['offset']>0]
                same_ids={p['index'] for p in same}
                ranked=same+[p for p in ranked if p['index'] not in same_ids]
            for p in ([] if self.pending_maneuver is not None else ranked):
                candidate,why=checked_offset(p);errors[p['index']]=why
                if candidate is not None:selected=candidate;break
            if selected is None and self.pending_maneuver is None and global_blocked:
                # Reuse existing bounded refinement if a 1.3m display grid
                # misses a narrow valid band. Every refined curve is rechecked.
                cfg=replace(self.cfg,horizon=horizon,offsets=tuple(p['offset_m'] for p in paths))
                if self.smooth_avoidance_enabled:
                    # Rebuild refined curves with the SAME speed-aware shape;
                    # old fixed-16m collision flags cannot veto a different one.
                    bound=max(abs(p['offset_m']) for p in paths)
                    targets={float(p['offset_m']+d) for p in paths for d in (-.5,-.25,0.,.25,.5)
                             if .1<abs(p['offset_m']+d)<=bound}
                    options=[dict(offset=x) for x in sorted(targets,key=lambda x:(abs(x),x))]
                else:
                    trial=plan(self.reference,pose,objects,self.road,cfg,station,road_clearance=0.)
                    options=sorted((p for p in trial['paths'] if p['valid']),key=lambda p:abs(p['offset']))
                for p in options:
                    if abs(p['offset'])<=.1:continue
                    candidate=(checked_offset(dict(offset_m=p['offset']))[0]
                        if self.smooth_avoidance_enabled
                        else convert(dict(offset_m=p['offset'])) if self.smooth_avoidance_enabled
                        else dict(p,end_station=station+horizon))
                    if self.validate(candidate,pose,objects)[0]:selected=candidate;break
            if selected is None and self.maneuver_settings.enabled and (abs(lateral)>.35 or global_blocked):
                # A constant lateral target may leave a tapering lane at the
                # horizon, even though a safe pass-then-return curve exists.
                # Keep the remembered blocker exit when a scan loses the car.
                ends=[self.obstacle_end(o,station) for o in global_blockers]
                pass_at=max([station]+ends+([self.pass_station] if self.pass_station is not None else []))
                connector=self.pending_maneuver
                if connector is not None:
                    candidate=maneuver_prefix(connector,self.reference,self.arc,pose,station,horizon,self.cfg)
                    if (connector['return_start_station']+1e-6<pass_at or candidate is None
                            or not self.validate(candidate,pose,objects)[0]):
                        connector=None;self.pending_maneuver=None;self.maneuver_clear_since=None;self.maneuver_clear_scan=None;self.maneuver_clear_scans=0
                if connector is None:
                    connector=fit_maneuver(self.reference,pose,objects,self.road,self.cfg,station,horizon,pass_at,
                                           self.maneuver_settings,validate=self.validate)
                    if connector is not None:
                        connector['global_rejoin']=not global_blocked
                        self.pending_maneuver=connector;self.maneuver_clear_since=None;self.maneuver_clear_scan=None;self.maneuver_clear_scans=0
                        if pass_at>station:self.pass_station=pass_at
                if connector is not None:
                    candidate=maneuver_prefix(connector,self.reference,self.arc,pose,station,horizon,self.cfg)
                    # Check the entire stored join, including a portion beyond
                    # the 35m display horizon, on distinct fresh observations.
                    full=dict(xy=connector['xy'],yaw=connector['yaw'],global_follow=False)
                    i=int(np.argmin(np.linalg.norm(full['xy']-pose[:2],axis=1)));begin=max(0,i-1)
                    full=dict(xy=full['xy'][begin:],yaw=full['yaw'][begin:],global_follow=False)
                    if candidate is not None and self.validate(full,pose,objects)[0]:
                        if self.maneuver_clear_since is None:self.maneuver_clear_since=now
                        if scan_key!=self.maneuver_clear_scan:self.maneuver_clear_scan=scan_key;self.maneuver_clear_scans+=1
                        if now-self.maneuver_clear_since>=.3 and self.maneuver_clear_scans>=3:
                            selected=candidate;self.pending_maneuver=None
                        else:reason='RETURN_PATH_CONFIRMATION: need 0.3s and 3 distinct safe scans'
                    else:
                        self.pending_maneuver=None;self.maneuver_clear_since=None;self.maneuver_clear_scan=None;self.maneuver_clear_scans=0
            if (selected is None and (self.pass_station is None or passed) and self.turn_settings.enabled and paths and not global_blocked
                    and needs_geometry_fit):
                if self.turn_job is None and self.turn_cache is None and now-self.turn_attempt>=self.turn_settings.retry_s:
                    self.turn_attempt=now
                    started=time.monotonic()
                    self.turn_cache=fit_turn(self.reference,pose,self.road,self.cfg,station,horizon,self.turn_settings)
                    self.turn_attempt=now+time.monotonic()-started
                if self.turn_cache is not None:
                    candidate=self.checked_turn_prefix(self.turn_cache,pose,objects,station,horizon)
                    if candidate is not None:selected=candidate
                    elif self.turn_cache is not None and np.linalg.norm(self.turn_cache['xy'][0]-pose[:2])>2.:self.turn_cache=None
            if selected is not None:
                self.mode='FOLLOW_LOCAL' if abs(selected['offset'])>.1 else 'RETURN_GLOBAL' if self.pass_station else 'FOLLOW_GLOBAL'
                reason='Select safe non-red candidate with smallest global deviation'
                if selected.get('turn_connector') is not None:reason='Follow curvature-feasible global connector'
                if selected.get('maneuver_connector') is not None:reason='Select checked pass-then-return connector before lane taper'
        if selected is None and braking_held is not None:
            selected=braking_held
            self.mode='FOLLOW_LOCAL' if abs(selected['offset'])>.1 else 'FOLLOW_GLOBAL'
            reason='BRAKING_PREFIX: checked remainder after searching full avoidance'
        if (selected is None and global_blocked and held is not None and abs(held['offset'])<=.1
                and paths and not all(p['obstacle_blocked'] for p in paths)):
            # A previously checked GLOBAL remainder is useful braking space,
            # never evidence that an obstacle has been avoided. Search real
            # lateral alternatives first and retain only its finite endpoint.
            selected=dict(held,window_limited=True,braking_prefix=True)
            self.mode='FOLLOW_GLOBAL';reason='BRAKING_PREFIX: keep checked remainder while searching safe avoidance'
        for p in paths:
            if p['index'] in errors:p['execution_reason']=errors[p['index']];p['execution_valid']=errors[p['index']]=='VALIDATED'
        exhausted=(selected is not None and selected.get('window_limited')
            and self.finite_prefix_speed(selected,pose,self.cfg.cruise_mps)<=1e-6)
        if global_blocked and (selected is None or exhausted):
            recovery=self.stopped_avoidance(pose,objects,station,horizon,lateral,heading)
            if recovery is not None:
                selected=recovery;self.mode='FOLLOW_LOCAL';reason='Follow fully checked low-speed steering recovery'
        if selected is None:
            self.mode='STOPPED'
            if reason is None:
                if global_blocked and all(p['obstacle_blocked'] for p in paths):reason='ALL_CANDIDATES_OBSTRUCTED'
                else:reason='NO_EXECUTABLE_PATH: '+','.join(sorted(set(errors.values())|{global_reason}))
            return dict(path=None,state=self.mode,reason=reason,speed_mps=0.,terminal=False)
        if global_blocked and not selected.get('braking_prefix'):
            ends=[self.obstacle_end(o,station) for o in global_blockers]
            if self.pass_station is None:self.pass_station=max(ends,default=station+self.cfg.transition)
            elif ends:self.pass_station=max(self.pass_station,max(ends))
            self.avoidance_departed=bool(self.avoidance_departed or abs(lateral)>.35)
            for obj in global_blockers:
                key=self.blocker_identity(obj)
                if key not in self.avoidance_blockers:self.avoidance_blockers[key]=deepcopy(obj)
            if self.mode=='FOLLOW_GLOBAL':self.mode='FOLLOW_LOCAL'
        if selected.get('maneuver_connector',{}).get('global_rejoin'):
            self.mode='RETURN_GLOBAL';reason='Follow checked connector back to clear global path'
        if not global_blocked and self.pass_station is None and not selected.get('raw_global') and abs(lateral)>.35 and abs(selected['offset'])<.1:
            selected['global_rejoin']=True
            self.mode='RETURN_GLOBAL';reason='Follow checked zero-offset join back to clear global path'
        if selected.get('finite_return_prefix') and not selected.get('braking_prefix'):
            self.mode='RETURN_GLOBAL';reason='Follow checked finite return join before later global corner'
        if selected.get('turn_connector',{}).get('geometry_seed') and not selected.get('braking_prefix'):
            reason='Follow freshly revalidated global geometry seed'
        if self.cfg.return_full_body_checks and self.mode=='RETURN_GLOBAL':
            proposal=dict(selected,return_path=True)
            safe,return_reason=(self.validate(proposal,pose,objects) if return_start_ready else (False,'BLOCKER_REAR_NOT_CLEAR'))
            result['return_body_check']=dict(valid=safe,reason=return_reason)
            if safe:selected=proposal
            elif (held is not None and abs(held.get('offset',0.))>.1 and not held.get('global_follow')
                    and not (held.get('return_path') or held.get('swept_rejoin') or held.get('priority_return'))):
                selected=held;self.mode='FOLLOW_LOCAL';reason='RETURN_BODY_BLOCKED: keep checked avoidance'
            else:
                self.mode='STOPPED';result['selected_index']=None
                return dict(path=None,state=self.mode,reason='RETURN_BODY_BLOCKED: '+return_reason,speed_mps=0.,terminal=False)
        self.active=selected
        if selected.get('swept_rejoin'):self.pending_return=None
        if self.cruise_lane_change_enabled and abs(selected.get('offset',0.))>.1:
            result['lane_change_profile']=dict(transition_m=selected.get('transition_m'),
                close_obstacle_transition=bool(selected.get('close_obstacle_transition')),
                cruise_design_mps=self.cfg.cruise_mps,
                obstacle_distance_m=result['obstacle_interaction'].get('first_occupied_distance_m'))
        # The actual held/refined trajectory replaces its display slot. Blue
        # always denotes this checked trajectory, never a separate stale path.
        result['selected_index']=None
        if paths and not selected.get('braking_prefix'):
            index=int(np.argmin([abs(p['offset_m']-selected['offset']) for p in paths]))
            for p in paths:p['state']='RED' if p['obstacle_blocked'] else 'YELLOW'
            selected_arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(selected['xy'],axis=0),axis=1))]
            visual=dict(paths[index],xy=selected['xy'],yaw=selected['yaw'],offset_m=selected['offset'],valid=True,geometry_valid=True,
                curvature_max=float(np.max(np.abs(np.gradient(selected['yaw'],selected_arc)))),
                obstacle_blocked=False,blocking_obstacle_ids=[],first_collision_distance_m=None,reasons=[],execution_valid=True,execution_reason='VALIDATED_ACTIVE_PATH')
            # Stage2 blue denotes the chosen, fully checked execution curve,
            # whether it follows global, avoids, or returns. Yellow is unselected.
            visual['state']='BLUE'
            paths[index]=visual;result['selected_index']=index
            if distance_audit['active']:distance_audit['selected_index']=index
        if selected.get('turn_connector') is not None:
            result['turn_connector']=dict(max_deviation_m=selected['turn_connector']['max_deviation_m'],
                                          physical_curvature_limit=self.cfg.route_curvature_limit,kind=selected['turn_connector'].get('kind','lateral_spline'))
        if selected.get('maneuver_connector') is not None:
            c=selected['maneuver_connector']
            result['maneuver_connector']=dict(kind=c['kind'],return_start_station=c['return_start_station'],
                release_station=c['release_station'],pass_station=c['pass_station'],min_road_clearance_m=c['min_road_clearance_m'])
        if self.turn_job is not None:
            result['async_turn_fit']=dict(pending=self.turn_job.future is not None and not self.turn_job.future.done(),
                cached=self.turn_cache is not None,window_limited=bool(selected.get('window_limited')),last_error=self.turn_job.error)
        terminal=bool(self.arc[-1]-station<=horizon+.01 and selected['end_station']>=self.arc[-1]-.01)
        cruise=self.cfg.cruise_mps*3.6
        if not self.fixed_cruise_speed and self.mode!='FOLLOW_GLOBAL':cruise=min(cruise,self.maneuver_speed_kmh)
        speed=route_speed_limit(selected['xy'],cruise,terminal,
            front_buffer=self.cfg.front if selected.get('turn_connector') is not None else 0.,
            fixed_cruise_speed=self.fixed_cruise_speed)/3.6
        if self.fixed_cruise_speed and terminal:
            # Cropping retains one point behind the vehicle. Only distance
            # ahead of the measured pose is available to stop at the real goal.
            speed=finite_prefix_speed_limit(selected['xy'],pose,speed,0.,0.,self.prefix_deceleration)
        if selected.get('window_limited') and not (self.fixed_cruise_speed and terminal):
            # Same 2m/s² braking model as the speed envelope. Reserve the
            # configured front length and one sensor/reaction interval before
            # an unextended path ends; this cannot raise any speed limit.
            speed=self.finite_prefix_speed(selected,pose,speed)
            if speed<=1e-6:
                return dict(path=None,state='STOPPED',reason='FINITE_PATH_BRAKING_LIMIT',speed_mps=0.,terminal=False)
        if preparing_return_cap is not None:speed=min(speed,preparing_return_cap)
        if selected.get('body_checked_recovery'):
            # This checked world curve is also used after the stopped entry.
            # Keep the configured cruise ceiling and anticipate its bends;
            # do not carry the legacy crawl cap through the entire pass.
            speed=min(speed,local_speed_limit(selected['xy'],cruise,terminal,
                deceleration=self.prefix_deceleration,front_buffer=self.cfg.front)/3.6)
        elif selected.get('slow_recovery'):speed=min(speed,1.)
        return dict(path=selected,state=self.mode,reason=reason,speed_mps=float(speed),terminal=terminal)
