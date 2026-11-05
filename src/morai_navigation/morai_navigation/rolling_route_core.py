"""Rolling global/approach/avoid/progress/return coordinator, map-frame SI.

No ROS or actuator I/O. A route is selected here, independently revalidated
by the executor, and tracked by the existing single controller. Expensive
corner optimization runs only in the existing geometry worker.
"""
import math
import time
from dataclasses import replace
from copy import deepcopy
from collections import Counter
import numpy as np

from morai_common.collision import collision_mask
from morai_common.safety import arrival_times
from .local_route_core import LocalRouteSelector
from .lattice_core import projection,wrap
from .lattice_geometry import frenet_curve
from .lattice_inspection import resample_curve
from .lane_change_transition import transition_length,low_speed_transitions
from .speed_profile import local_speed_limit
from .entry_anchor import anchor_local_entry
from .close_recovery import close_recovery_paths
from .plan_contract import RECOVERY_TARGET_MPS,RECOVERY_TRACKING_BUFFER_M
from .pursuit_geometry import PurePursuitSettings


class SpeedHorizon:
    """Grow immediately for speed; shorten gradually after deceleration."""
    def __init__(self,minimum=28.,maximum=100.,preview_s=4.,shrink_mps=3.):
        if not all(math.isfinite(v) and v>0 for v in (minimum,maximum,preview_s,shrink_mps)) or not 20.<=minimum<=maximum<=100.:
            raise ValueError('Invalid rolling horizon settings')
        self.minimum=minimum;self.maximum=maximum;self.preview_s=preview_s;self.shrink_mps=shrink_mps
        self.length=None;self.stamp=None

    def update(self,speed,now,remaining,braking_floor):
        target=min(self.maximum,max(self.minimum+abs(speed)*self.preview_s,braking_floor))
        if self.length is None or self.stamp is None or now<self.stamp:
            self.length=target
        else:
            self.length=max(target,self.length-self.shrink_mps*min(1.,now-self.stamp))
        self.stamp=now
        return min(remaining,self.length)


class RollingRouteSelector(LocalRouteSelector):
    """One explicit phase; no synchronous optimizer or refinement cascade."""
    def __init__(self,*args,horizon_settings=None,close_recovery_enabled=False,**kwargs):
        super().__init__(*args,**kwargs)
        self.horizon_policy=SpeedHorizon(**(horizon_settings or {}))
        self.phase='GLOBAL';self.progress=None
        self.reference_heading=np.unwrap(np.arctan2(np.gradient(self.reference[:,1]),np.gradient(self.reference[:,0])))
        self.last_duration_ms=0.
        self.rejections=Counter()
        self.short_search_cursor=0
        self.progress_time=None;self.progress_speed=0.
        self.close_recovery_enabled=close_recovery_enabled
        self.recovery_pursuit=PurePursuitSettings()
        self.recovery_initial_curvature=0.

    def projection_window(self,pose,now):
        elapsed=0. if self.progress_time is None else min(5.,max(0.,now-self.progress_time))
        travel=max(abs(pose[3]),self.progress_speed,self.cfg.cruise_mps)*elapsed
        return min(100.,max(12.,abs(pose[3])*2.+5.)+travel)

    def committed(self,pose,objects,station,horizon,*,path=None):
        kept=super().committed(pose,objects,station,horizon,path=path)
        if kept is not None:return kept
        original=self.active if path is None else path
        if original is None:return None
        xy=original['xy'];index=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)))
        xy=xy[max(0,index-1):].copy()
        if len(xy)<3 or np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()<6.:return None
        yaw=np.unwrap(np.arctan2(np.gradient(xy[:,1]),np.gradient(xy[:,0])))
        remainder=dict(original,xy=xy,yaw=yaw,retained=True,window_limited=True)
        # Failure to extend through a later bend is not a revocation of the
        # original world curve. Keep its actual end and fresh complete checks.
        valid,why=self.validate(remainder,pose,objects)
        if not valid and why=='ENTRY_MISMATCH':
            anchored=anchor_local_entry(remainder,pose,self.cfg.step)
            if anchored is not remainder:
                remainder=anchored;valid=self.validate(remainder,pose,objects)[0]
        if not valid:return None
        return remainder if self.finite_prefix_speed(remainder,pose,self.cfg.cruise_mps)>0 else None

    def reject(self,reason):
        self.rejections[str(reason)]+=1
        return None

    def avoidance_start_distance(self,speed,lateral=0.):
        # The previous 20m stopped-car trigger could consume the complete
        # lane-change entry before starting a search. Reserve the whole
        # speed-sized transition, body, gap and one second of travel.
        delta=max(self.cfg.candidate_spacing_m*2.,abs(lateral))
        entry=transition_length(speed,delta,16.)
        return max(30.,entry+self.cfg.front+self.cfg.rear+self.obstacle_follow_gap_m+abs(speed))

    def checked_progress_prefix(self,path,pose,objects,station):
        prefix,audit=super().checked_progress_prefix(path,pose,objects,station)
        if prefix is not None or path is None:return prefix,audit
        valid,why=self.validate(path,pose,objects)
        if valid or why not in ('STEERING_LIMIT','OUTSIDE_MAPPED_ROAD'):return None,audit
        # A valid adjacent lane can end/taper inside a long comparison window.
        # The old fixed-35m crop discarded every shorter window outright.
        # Search a bounded set of actual prefixes and validate the complete
        # remaining body/road/collision geometry and stopping space each time.
        xy=path['xy'];yaw=path['yaw']
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
        lengths=sorted({min(float(arc[-1])-.5,d) for d in (24.,20.,16.,12.,8.,6.)},reverse=True)
        tracking=replace(self.cfg,margin=self.cfg.margin+path.get('tracking_buffer_m',0.))
        for length in lengths:
            if length<6.:continue
            end=min(len(xy),int(np.searchsorted(arc,length,side='right')))
            if end<3:continue
            proposal=dict(path,xy=xy[:end].copy(),yaw=yaw[:end].copy(),window_limited=True,shape_prefix=True,collision_limited=False)
            if not self.validate(proposal,pose,objects)[0]:continue
            cap=self.cfg.cruise_mps
            cap=self.finite_prefix_speed(proposal,pose,cap)
            if cap<=1e-6 or cap+1e-6<abs(pose[3]):continue
            if self.trajectory_collision(proposal['xy'],proposal['yaw'],objects,replace(tracking,cruise_mps=cap),pose[3]):continue
            endpoint=np.r_[proposal['xy'][-1],proposal['yaw'][-1],0.]
            proposal['end_station']=projection(self.reference,endpoint,station,
                forward_window=max(12.,path['end_station']-station+5.))[0]
            return proposal,dict(accepted=True,reason='CHECKED_SHAPE_PREFIX',original_failure=why,
                checked_length_m=float(arc[end-1]))
        return None,audit

    def horizon_at(self,speed,now,remaining):
        speed=abs(speed)
        braking_floor=self.cfg.front+self.obstacle_follow_gap_m+speed*self.prefix_reaction+speed*speed/(2*self.prefix_deceleration)+4.
        return self.horizon_policy.update(speed,now,remaining,braking_floor)

    def curve(self,pose,station,horizon,offset,transition):
        length=min(horizon,float(self.arc[-1]-station))
        if length<.75:return None
        samples=np.r_[np.arange(0.,length,self.cfg.step),length]
        positions=np.column_stack([np.interp(station+samples,self.arc,self.reference[:,i]) for i in (0,1)])
        angles=np.interp(station+samples,self.arc,self.reference_heading)
        _,lateral,heading,_=projection(self.reference,pose,station,forward_window=12.)
        k=float(np.gradient(angles,samples)[0])
        slope=math.tan(float(wrap(pose[2]-heading)))*(1-k*lateral)
        transition=min(float(transition),length)
        xy=frenet_curve(samples,positions,angles,lateral,slope,offset,transition)
        # Interpolated map tangents need not pass exactly through the actual
        # pose. Correct that residual with a C2 fade over the connector;
        # snapping only the first sample introduced a one-cell steering kink.
        u=np.clip(samples/transition,0.,1.)
        fade=1.-10*u**3+15*u**4-6*u**5
        xy+=(pose[:2]-xy[0])*fade[:,None]
        try:xy,yaw,_=resample_curve(xy,self.cfg.step)
        except ValueError:return None
        return dict(xy=xy,yaw=yaw,offset=float(offset),transition_m=transition,
            transition_end_station=station+transition,
            end_station=station+length,global_follow=False,window_limited=True)

    def maneuver_complete(self,path,station):
        if not path['rolling_partial']:return True
        if not path.get('shape_prefix') or path.get('collision_limited'):return False
        # A bend/road tail after a finished shift is different from braking
        # before the obstacle. Keep the finite stopping cap; accept only a
        # prefix whose rear has actually completed the checked lateral join.
        transition_end=path.get('transition_end_station',station+path.get('transition_m',self.cfg.transition))
        if path['end_station']<transition_end+self.cfg.rear+.5:return False
        end=np.r_[path['xy'][-1],path['yaw'][-1],0.]
        try:_,lateral,heading,_=projection(self.reference,end,station,forward_window=105.)
        except ValueError:return False
        return abs(lateral-path['offset'])<=.25 and abs(float(wrap(end[2]-heading)))<=.12

    def assess(self,path,pose,objects,station):
        if path is None:return self.reject('NO_PATH')
        path=dict(path,window_limited=True)
        # Reserve tracking error during lateral movement, not merely the
        # ideal centerline footprint. The same margin is rechecked below.
        if not path.get('raw_global') and (abs(path.get('offset',0.))>.1
                or np.linalg.norm(path['xy'][0]-self.reference[np.argmin(np.linalg.norm(self.reference-pose[:2],axis=1))])>.35):
            buffer=RECOVERY_TRACKING_BUFFER_M if path.get('close_recovery') else .75
            path['tracking_buffer_m']=max(buffer,path.get('tracking_buffer_m',0.))
        valid,reason=self.validate(path,pose,objects)
        if valid and path.get('tracking_buffer_m',0.)>0 and self.trajectory_collision(path['xy'],path['yaw'],objects,
                replace(self.cfg,margin=self.cfg.margin+path['tracking_buffer_m']),pose[3]):
            valid=False;reason='FULL_BODY_COLLISION'
        # Revalidating a cropped collision/braking remainder does not turn it
        # into a complete pass. Otherwise commitment can hide a free new lane
        # until the car has used up that remainder's last stopping space.
        partial=bool(path.get('rolling_partial') or path.get('braking_prefix')
                     or path.get('progressive_prefix') or path.get('shape_prefix'))
        if not valid:
            # An invalid distant tail may yield a fully checked subset. Never
            # synthesize empty observations or bypass entry/body/map gates.
            path,audit=self.checked_progress_prefix(path,pose,objects,station)
            if path is None:return self.reject((audit or {}).get('reason',reason))
            partial=True
        terminal=bool(path['end_station']>=self.arc[-1]-.01
            and np.linalg.norm(path['xy'][-1]-self.reference[-1])<.5 and not partial)
        cap=local_speed_limit(path['xy'],self.cfg.cruise_mps*3.6,terminal,
            deceleration=self.prefix_deceleration,lateral_acceleration=1.5)/3.6
        if path.get('close_recovery'):cap=min(cap,RECOVERY_TARGET_MPS)
        if not terminal:cap=self.finite_prefix_speed(path,pose,cap)
        if cap<=1e-6:return self.reject('FINITE_PATH_BRAKING_LIMIT')
        if partial and cap+1e-6<abs(pose[3]):return self.reject('MEASURED_SPEED_EXCEEDS_PREFIX_STOPPING_LIMIT')
        if self.trajectory_collision(path['xy'],path['yaw'],objects,replace(self.cfg,cruise_mps=cap),pose[3]):return self.reject('CAPPED_TARGET_MOTION_COLLISION')
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path['xy'],axis=0),axis=1))]
        path.update(rolling_partial=partial,rolling_terminal=terminal,rolling_cap=cap,
            rolling_reach=float(arc[-1]),rolling_forward=max(0.,path['end_station']-station),window_limited=not terminal)
        path['rolling_maneuver_complete']=self.maneuver_complete(path,station)
        return path

    def trackable(self,path,pose,objects):
        if path is None:return None
        if self.progress_guard is not None:
            cap=float(self.progress_guard(path,pose,objects,path['rolling_cap']))
            if not math.isfinite(cap) or cap<=1e-6:return self.reject('CONTROLLER_PREVIEW_NO_CLEARANCE')
            path=dict(path,rolling_cap=min(path['rolling_cap'],cap))
        return path

    def prefit(self,pose,objects,station,horizon):
        if self.turn_job is None or not self.turn_settings.enabled:return None
        ahead=(self.arc>=station)&(self.arc<=station+horizon+self.turn_settings.preview_extension_m)
        need=self.controller_curve_requested or bool(np.any(self.reference_curvature[ahead]>self.cfg.route_curvature_limit))
        ready=None
        if self.turn_cache is not None:
            ready=self.checked_turn_prefix(self.turn_cache,pose,objects,station,horizon)
        if need or self.turn_job.future is not None:
            fitted=self.turn_job.poll(self.reference,pose,self.road,self.cfg,station,horizon,self.turn_settings,time.monotonic())
            if fitted is not None:
                checked=self.checked_turn_prefix(fitted,pose,objects,station,horizon)
                if checked is not None:self.turn_cache=fitted;ready=checked
        return self.assess(ready,pose,objects,station)

    def transition_options(self,pose,lateral_delta,horizon,returning=False):
        """Try longer joins when one duration clips a staggered rear car.

        Every world curve retains the body, motion, road and steering checks.
        Shortened returns also need the measured-speed entry limit to fit.
        """
        nominal=transition_length(pose[3],lateral_delta,16.)
        lengths=(nominal,20.,24.,28.,32.)
        if returning:
            # The real follower carries lookahead and steering memory into a
            # return. Prefer a gentler join when the corridor permits it;
            # retain shorter checked alternatives between staggered cars.
            lengths=(nominal*1.5,*lengths)
        return tuple(dict.fromkeys(min(horizon,length if returning else max(nominal,length))
            for length in lengths))

    def corridor_free_distance(self,path,pose,objects,station,horizon):
        """Advisory ranking beyond the checked execution window, in metres.

        A nearby empty slot must not win a tie over a lane that also stays
        clear ahead. This score grants no execution permission for the tail.
        """
        probe=self.curve(pose,station,horizon,path['offset'],path.get('transition_m',16.))
        if probe is None:return 0.
        xy,yaw=probe['xy'],probe['yaw']
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
        policy=replace(self.cfg,margin=self.cfg.margin+path.get('tracking_buffer_m',0.))
        mask=collision_mask(xy,yaw,objects,policy)
        if any(np.linalg.norm(o.get('velocity',[0.,0.]))>1e-6
                or o.get('velocity_uncertainty',0.)>0 or abs(o.get('turn_rate',0.))>1e-6 for o in objects):
            for target in dict.fromkeys((path['rolling_cap'],self.cfg.cruise_mps)):
                times=arrival_times(arc,abs(pose[3]),target)+.25
                mask|=collision_mask(xy,yaw,objects,policy,times,.25)
        hits=np.flatnonzero(mask)
        return min(horizon,float(arc[hits[0]]) if len(hits) else float(arc[-1]))

    def update(self,result,pose,objects,now,scan_key):
        # A momentarily occluded encounter is still occupied until the join
        # clears its last observed body. Current observations remain included.
        checked=self.rejoin_objects(objects) if self.avoidance_blockers else objects
        with self.validation_batch(pose,checked) as snapshot_objects:
            output=self._update_snapshot(result,pose,snapshot_objects,now,scan_key)
        if result.get('rolling_planner') is not None:
            result['rolling_planner']['validation_work']=self.last_validation_batch
        return output

    def _update_snapshot(self,result,pose,objects,now,scan_key):
        began=time.perf_counter();pose=np.asarray(pose,float)
        self.rejections.clear();short_attempts=0;join_attempts=0;shape_attempts=0
        if not result.get('input_valid',True) or result['reference']['source']!='GLOBAL_PATH':
            return dict(path=None,state='STOPPED',reason='ROLLING_INPUT_UNAVAILABLE',speed_mps=0.,terminal=False)
        station,lateral,heading,_=projection(self.reference,pose,self.progress,forward_window=self.projection_window(pose,now))
        self.progress=station
        self.progress_time=now;self.progress_speed=abs(pose[3])
        remaining=float(self.arc[-1]-station)
        if remaining<.75:return dict(path=None,state='FINISHED',reason='Destination reached',speed_mps=0.,terminal=True)
        goal_mask,goal_hits=collision_mask(self.reference[-1:],self.reference_heading[-1:],objects,self.cfg,return_obstacles=True)
        goal_diagnostic=dict(goal_body_occupied=bool(np.any(goal_mask)),
            goal_blocking_obstacle_ids=[obj['id'] for obj,hit in zip(objects,goal_hits) if hit])
        horizon=self.horizon_at(pose[3],now,remaining)
        sensing=min(remaining,100.)
        global_path=self.global_window(station,horizon)
        probe=self.global_window(station,sensing)
        mask,hits=collision_mask(probe['xy'],probe['yaw'],objects,self.cfg,return_obstacles=True)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(probe['xy'],axis=0),axis=1))]
        indices=np.flatnonzero(mask);distance=float(arc[indices[0]]) if len(indices) else None
        blocked=self.trajectory_collision(probe['xy'],probe['yaw'],objects,self.cfg,pose[3])
        all_blocked=bool(result['paths']) and all(p['obstacle_blocked'] for p in result['paths'])
        valid,why=self.validate(global_path,pose,objects)
        result['global_path_safety']=dict(blocked=blocked,execution_valid=valid,reason=why,
            source='GLOBAL_PATH',evaluated_horizon_m=horizon)
        turn=self.prefit(pose,objects,station,horizon)
        trigger=self.avoidance_start_distance(pose[3],lateral)
        far=blocked and distance is not None and distance>trigger
        selected=None;phase=None;retained_fallback=None
        # Keep the original lane when clear or while approaching a distant
        # obstacle. The temporary endpoint already limits approach speed.
        if abs(lateral)<.3 and abs(float(wrap(pose[2]-heading)))<.2 and (not blocked or far and valid):
            selected=self.trackable(self.assess(global_path,pose,objects,station),pose,objects)
            if selected is None:selected=self.trackable(turn,pose,objects)
            if selected is not None:phase='APPROACH' if blocked else 'GLOBAL'
        if (selected is None and self.active is not None
                and self.phase in ('AVOID','PROGRESS','RETURN','CLOSE_RECOVERY')):
            kept=self.committed(pose,objects,station,horizon)
            retained_fallback=self.assess(kept,pose,objects,station)
            encounter_active=self.pass_station is not None and station<self.pass_station
            if (retained_fallback is not None and retained_fallback['rolling_maneuver_complete']
                    and (self.phase in ('RETURN','CLOSE_RECOVERY') or encounter_active)):
                selected=self.trackable(retained_fallback,pose,objects)
                if selected is not None:phase=self.phase
        # Raw GLOBAL occupancy can belong to the car already beside/behind us
        # or a separate distant encounter. Judge the actual diagonal join,
        # including its complete swept body, instead of vetoing it by that bit.
        # A deferred finite remainder must not outrank a complete free join.
        if selected is None and abs(lateral)>=.25:
            for transition in self.transition_options(pose,lateral,horizon,returning=True):
                join_attempts+=1
                join=self.assess(self.curve(pose,station,horizon,0.,transition),pose,objects,station)
                if join is None or not join['rolling_maneuver_complete']:continue
                if (transition+1e-6<transition_length(pose[3],lateral,16.)
                        and join['rolling_cap']+1e-6<abs(pose[3])):
                    self.reject('COMPRESSED_JOIN_SPEED_LIMIT');continue
                selected=self.trackable(join,pose,objects)
                if selected is not None:phase='RETURN';break
        options=[]
        offsets=(np.arange(self.cfg.candidate_count)-self.cfg.candidate_count//2)*self.cfg.candidate_spacing_m
        offsets=np.sort(np.r_[offsets,(offsets[1:]+offsets[:-1])/2])
        if selected is None:
            # Long comparison is used only to distinguish fully blocked
            # corridors. Its distant tail is not the execution window.
            planning_horizon=sensing if all_blocked else horizon
            # The outer slots can straddle a usable corridor: the inner slot
            # clips the obstacle while the outer one clips the road edge.
            # Sample their midpoints rather than declaring that gap blocked.
            for offset in offsets:
                transition=transition_length(pose[3],offset-lateral,16.)
                path=self.assess(self.curve(pose,station,planning_horizon,float(offset),transition),pose,objects,station)
                if path is not None:options.append(path)
            # The single nominal duration can graze a rear/side car even when
            # a longer shift fits between staggered vehicles. Search a bounded,
            # deterministic set before accepting a collision-cut crawl path.
            if not any(p['rolling_maneuver_complete'] for p in options):
                targets=sorted(offsets,key=lambda offset:(abs(offset),abs(offset-lateral)))
                for offset in targets:
                    if abs(offset)<.1 and abs(lateral)>=.25:continue  # joins already checked above
                    for transition in self.transition_options(pose,offset-lateral,planning_horizon)[1:]:
                        shape_attempts+=1
                        path=self.assess(self.curve(pose,station,planning_horizon,float(offset),transition),pose,objects,station)
                        if path is not None:options.append(path)
                        if path is not None and path['rolling_maneuver_complete']:break
                        if shape_attempts>=12:break
                    if any(p['rolling_maneuver_complete'] for p in options) or shape_attempts>=12:break
            # Prefer a complete near-obstacle pass with minimal lateral motion.
            # When every candidate is cut, compare usable distance first.
            full=[p for p in options if p['rolling_maneuver_complete']]
            old=self.active['offset'] if self.active is not None else lateral
            for path in full:
                path['corridor_free_m']=self.corridor_free_distance(path,pose,objects,station,sensing)
            # Five-metre groups avoid side switching over sub-sample noise.
            ranked=(sorted(full,key=lambda p:(-int(p['corridor_free_m']//5.),abs(p['offset']),abs(p['offset']-old))) if full else
                sorted(options,key=lambda p:(-p['rolling_forward'],abs(p['offset']-old),abs(p['offset']))))
            for path in ranked:
                selected=self.trackable(path,pose,objects)
                if selected is not None:
                    phase='AVOID' if path['rolling_maneuver_complete'] else 'PROGRESS'
                    break
        if blocked and (selected is None or not selected['rolling_maneuver_complete']) and abs(pose[3])<=3.:
            # Only after ordinary candidates fail: try a bounded set of
            # shorter entries. Do not creep along collision-truncated
            # variants toward the same dead end. Keep every original
            # curvature/body/road/tracking-margin and preview check.
            old=self.active['offset'] if self.active is not None else lateral
            targets=sorted(offsets,key=lambda x:(abs(x-lateral)<2*self.cfg.candidate_spacing_m,abs(x-old),abs(x)))
            trials=[(float(offset),length) for offset in targets
                for length in low_speed_transitions(pose[3],offset-lateral,transition_length(pose[3],offset-lateral,16.))]
            started=time.perf_counter()
            for _ in range(min(8,len(trials))):
                offset,transition=trials[self.short_search_cursor%len(trials)]
                self.short_search_cursor=(self.short_search_cursor+1)%len(trials)
                short_attempts+=1
                proposal=self.curve(pose,station,horizon,offset,transition)
                if proposal is not None:
                    proposal.update(short_transition=True)
                    path=self.assess(proposal,pose,objects,station)
                    if path is not None and (not path['rolling_partial'] or path.get('shape_prefix')):
                        trial=self.trackable(path,pose,objects)
                        if trial is not None:
                            if trial['rolling_maneuver_complete']:
                                selected=trial;phase='AVOID';break
                            if selected is None or trial['rolling_forward']>selected['rolling_forward']+.5:
                                selected=trial;phase='PROGRESS'
                # Resume the finite candidate list next cycle, using the
                # next cycle's actual pose and fresh objects throughout.
                if time.perf_counter()-started>=.12:break
        if selected is None:
            # A worker/search pause never invalidates an independently checked
            # previous world curve. Its original physical end remains binding.
            if retained_fallback is None:
                kept=self.committed(pose,objects,station,horizon)
                retained_fallback=self.assess(kept,pose,objects,station)
            selected=self.trackable(retained_fallback,pose,objects)
            if selected is not None:phase=self.phase
        recovery_work={}
        near_shared=any(p.get('first_collision_distance_m') is not None
            and p['first_collision_distance_m']<4. for p in result['paths'])
        if (selected is None and self.close_recovery_enabled and abs(pose[3])<=.8
                and all_blocked and near_shared):
            for proposal in close_recovery_paths(self.reference,self.arc,pose,objects,self.road,
                    self.cfg,station,self.recovery_pursuit,recovery_work,
                    initial_curvature=self.recovery_initial_curvature):
                candidate=self.assess(proposal,pose,objects,station)
                if candidate is None:continue
                selected=self.trackable(candidate,pose,objects)
                if selected is not None:phase='CLOSE_RECOVERY';break
        if selected is None:
            self.mode='STOPPED'
            result['rolling_planner']=dict(phase='UNAVAILABLE',candidate_count=len(options),obstacle_distance_m=distance,
                approach_trigger_m=trigger,short_transition_attempts=short_attempts,rejection_counts=dict(self.rejections),
                return_transition_attempts=join_attempts,shape_transition_attempts=shape_attempts,
                encounter_pass_station_m=self.pass_station,
                close_recovery_search=recovery_work,
                **goal_diagnostic,
                processing_ms=(time.perf_counter()-began)*1000.)
            return dict(path=None,state='STOPPED',reason='ROLLING_NO_EXECUTABLE_CORRIDOR',speed_mps=0.,terminal=False)
        if (phase=='AVOID' and abs(selected['offset'])<.1 and abs(lateral)>=.25
                and selected['rolling_maneuver_complete']):phase='RETURN'
        comparison_forward=selected['rolling_forward']
        if selected['rolling_reach']>horizon+self.cfg.step:
            arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(selected['xy'],axis=0),axis=1))]
            end=max(3,int(np.searchsorted(arc,horizon,side='right')))
            window=dict(selected,xy=selected['xy'][:end],yaw=selected['yaw'][:end],window_limited=True)
            endpoint=np.r_[window['xy'][-1],window['yaw'][-1],0.]
            window['end_station']=projection(self.reference,endpoint,station,forward_window=sensing+5.)[0]
            checked=self.trackable(self.assess(window,pose,objects,station),pose,objects)
            if checked is not None:selected=checked
            else:
                return dict(path=None,state='STOPPED',reason='ROLLING_WINDOW_UNTRACKABLE',speed_mps=0.,terminal=False)
        if (phase=='AVOID' and blocked and not selected.get('retained')
                and (self.pass_station is None or station>=self.pass_station)):
            ends=[self.obstacle_end(o,station) for o,hit in zip(objects,hits) if hit]
            if ends:
                nearest=min(ends);self.pass_station=max(e for e in ends if e<=nearest+10.)
                self.avoidance_blockers={self.blocker_identity(o):deepcopy(dict(o))
                    for o,hit in zip(objects,hits) if hit and self.obstacle_end(o,station)<=nearest+10.}
        if phase=='GLOBAL':self.pass_station=None;self.avoidance_blockers.clear()
        self.phase=phase;self.active=selected
        self.mode='RETURN_GLOBAL' if phase=='RETURN' else 'FOLLOW_GLOBAL' if phase in ('GLOBAL','APPROACH') else 'FOLLOW_LOCAL'
        self.last_duration_ms=(time.perf_counter()-began)*1000.
        result['rolling_planner']=dict(phase=phase,candidate_count=len(options),obstacle_distance_m=distance,
            candidate_horizon_m=horizon,observation_horizon_m=sensing,comparison_forward_m=comparison_forward,
            approach_trigger_m=trigger,selected_offset_m=selected['offset'],usable_distance_m=selected['rolling_reach'],
            selected_transition_m=selected.get('transition_m'),short_transition_attempts=short_attempts,
            maneuver_complete=selected['rolling_maneuver_complete'],
            close_recovery=bool(selected.get('close_recovery')),close_recovery_search=recovery_work,
            selected_corridor_free_m=selected.get('corridor_free_m'),
            return_transition_attempts=join_attempts,shape_transition_attempts=shape_attempts,
            encounter_pass_station_m=self.pass_station,
            remembered_encounter_count=len(self.avoidance_blockers),
            short_transition=bool(selected.get('short_transition')),shape_prefix=bool(selected.get('shape_prefix')),
            **goal_diagnostic,
            rejection_counts=dict(self.rejections),
            processing_ms=self.last_duration_ms)
        result['obstacle_interaction']=dict(enabled=True,decision=phase,first_occupied_distance_m=distance)
        result['selected_index']=None
        if result['paths']:
            index=min(range(len(result['paths'])),key=lambda i:abs(result['paths'][i]['offset_m']-selected['offset']))
            for p in result['paths']:p['state']='RED' if p['obstacle_blocked'] else 'YELLOW'
            result['paths'][index]=dict(result['paths'][index],xy=selected['xy'],yaw=selected['yaw'],
                state='BLUE',execution_valid=True,execution_reason='VALIDATED_ROLLING_PATH',
                obstacle_blocked=False,blocking_obstacle_ids=[],reasons=[])
            result['selected_index']=index
        return dict(path=selected,state=self.mode,reason='ROLLING_'+phase+': validated connected world path',
            speed_mps=selected['rolling_cap'],terminal=selected['rolling_terminal'])
