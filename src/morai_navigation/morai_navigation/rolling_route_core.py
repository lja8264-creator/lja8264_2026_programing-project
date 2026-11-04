"""Rolling global/approach/avoid/progress/return coordinator, map-frame SI.

No ROS or actuator I/O. A route is selected here, independently revalidated
by the executor, and tracked by the existing single controller. Expensive
corner optimization runs only in the existing geometry worker.
"""
import math
import time
from dataclasses import replace
import numpy as np

from morai_common.collision import collision_mask,trajectory_collides
from .local_route_core import LocalRouteSelector
from .lattice_core import projection,wrap
from .lattice_geometry import frenet_curve
from .lattice_inspection import resample_curve
from .lane_change_transition import transition_length
from .speed_profile import local_speed_limit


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
    def __init__(self,*args,horizon_settings=None,**kwargs):
        super().__init__(*args,**kwargs)
        self.horizon_policy=SpeedHorizon(**(horizon_settings or {}))
        self.phase='GLOBAL';self.progress=None
        self.reference_heading=np.unwrap(np.arctan2(np.gradient(self.reference[:,1]),np.gradient(self.reference[:,0])))
        self.last_duration_ms=0.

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
        xy=frenet_curve(samples,positions,angles,lateral,slope,offset,transition);xy[0]=pose[:2]
        try:xy,yaw,_=resample_curve(xy,self.cfg.step)
        except ValueError:return None
        return dict(xy=xy,yaw=yaw,offset=float(offset),transition_m=transition,
            end_station=station+length,global_follow=False,window_limited=True)

    def assess(self,path,pose,objects,station):
        if path is None:return None
        path=dict(path,window_limited=True)
        # Reserve tracking error during lateral movement, not merely the
        # ideal centerline footprint. The same margin is rechecked below.
        if not path.get('raw_global') and (abs(path.get('offset',0.))>.1
                or np.linalg.norm(path['xy'][0]-self.reference[np.argmin(np.linalg.norm(self.reference-pose[:2],axis=1))])>.35):
            path['tracking_buffer_m']=max(.75,path.get('tracking_buffer_m',0.))
        valid,reason=self.validate(path,pose,objects)
        if valid and path.get('tracking_buffer_m',0.)>0 and trajectory_collides(path['xy'],path['yaw'],objects,
                replace(self.cfg,margin=self.cfg.margin+path['tracking_buffer_m']),pose[3]):
            valid=False;reason='FULL_BODY_COLLISION'
        partial=False
        if not valid:
            # An invalid distant tail may yield a fully checked subset. Never
            # synthesize empty observations or bypass entry/body/map gates.
            path,audit=self.checked_progress_prefix(path,pose,objects,station)
            if path is None:return None
            partial=True
        terminal=bool(path['end_station']>=self.arc[-1]-.01
            and np.linalg.norm(path['xy'][-1]-self.reference[-1])<.5 and not partial)
        cap=local_speed_limit(path['xy'],self.cfg.cruise_mps*3.6,terminal,
            deceleration=self.prefix_deceleration,lateral_acceleration=1.5)/3.6
        if not terminal:cap=self.finite_prefix_speed(path,pose,cap)
        if cap<=1e-6:return None
        if partial and cap+1e-6<abs(pose[3]):return None
        if trajectory_collides(path['xy'],path['yaw'],objects,replace(self.cfg,cruise_mps=cap),pose[3]):return None
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path['xy'],axis=0),axis=1))]
        path.update(rolling_partial=partial,rolling_terminal=terminal,rolling_cap=cap,
            rolling_reach=float(arc[-1]),rolling_forward=max(0.,path['end_station']-station),window_limited=not terminal)
        return path

    def trackable(self,path,pose,objects):
        if path is None:return None
        if self.progress_guard is not None:
            cap=float(self.progress_guard(path,pose,objects,path['rolling_cap']))
            if not math.isfinite(cap) or cap<=1e-6:return None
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

    def update(self,result,pose,objects,now,scan_key):
        began=time.perf_counter();pose=np.asarray(pose,float)
        if not result.get('input_valid',True) or result['reference']['source']!='GLOBAL_PATH':
            return dict(path=None,state='STOPPED',reason='ROLLING_INPUT_UNAVAILABLE',speed_mps=0.,terminal=False)
        station,lateral,heading,_=projection(self.reference,pose,self.progress,forward_window=max(12.,abs(pose[3])*2+5.))
        self.progress=station
        remaining=float(self.arc[-1]-station)
        if remaining<.75:return dict(path=None,state='FINISHED',reason='Destination reached',speed_mps=0.,terminal=True)
        horizon=self.horizon_at(pose[3],now,remaining)
        sensing=min(remaining,100.)
        global_path=self.global_window(station,horizon)
        probe=self.global_window(station,sensing)
        mask,hits=collision_mask(probe['xy'],probe['yaw'],objects,self.cfg,return_obstacles=True)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(probe['xy'],axis=0),axis=1))]
        indices=np.flatnonzero(mask);distance=float(arc[indices[0]]) if len(indices) else None
        blocked=trajectory_collides(probe['xy'],probe['yaw'],objects,self.cfg,pose[3])
        all_blocked=bool(result['paths']) and all(p['obstacle_blocked'] for p in result['paths'])
        valid,why=self.validate(global_path,pose,objects)
        result['global_path_safety']=dict(blocked=blocked,execution_valid=valid,reason=why,
            source='GLOBAL_PATH',evaluated_horizon_m=horizon)
        turn=self.prefit(pose,objects,station,horizon)
        trigger=max(20.,abs(pose[3])*5.+self.cfg.front+self.obstacle_follow_gap_m)
        far=blocked and distance is not None and distance>trigger
        selected=None;phase=None
        # Keep the original lane when clear or while approaching a distant
        # obstacle. The temporary endpoint already limits approach speed.
        if abs(lateral)<.3 and abs(float(wrap(pose[2]-heading)))<.2 and (not blocked or far and valid):
            selected=self.trackable(self.assess(global_path,pose,objects,station),pose,objects)
            if selected is None:selected=self.trackable(turn,pose,objects)
            if selected is not None:phase='APPROACH' if blocked else 'GLOBAL'
        if (selected is None and self.active is not None and not all_blocked
                and self.phase in ('AVOID','PROGRESS','RETURN')
                and (self.phase=='RETURN' or blocked or self.pass_station is not None and station<self.pass_station)):
            kept=self.committed(pose,objects,station,horizon)
            selected=self.trackable(self.assess(kept,pose,objects,station),pose,objects)
            if selected is not None:phase=self.phase
        # Return only after passing the current encounter and proving the
        # complete join to the clear original lane, not after a timer expires.
        if selected is None and abs(lateral)>=.25 and not blocked and (self.pass_station is None or station>=self.pass_station):
            transition=transition_length(pose[3],lateral,16.)
            join=self.assess(self.curve(pose,station,horizon,0.,transition),pose,objects,station)
            if join is not None and not join['rolling_partial']:
                selected=self.trackable(join,pose,objects)
                if selected is not None:phase='RETURN'
        options=[]
        if selected is None:
            # Long comparison is used only to distinguish fully blocked
            # corridors. Its distant tail is not the execution window.
            planning_horizon=sensing if all_blocked else horizon
            offsets=(np.arange(self.cfg.candidate_count)-self.cfg.candidate_count//2)*self.cfg.candidate_spacing_m
            # The outer slots can straddle a usable corridor: the inner slot
            # clips the obstacle while the outer one clips the road edge.
            # Sample their midpoints rather than declaring that gap blocked.
            offsets=np.sort(np.r_[offsets,(offsets[1:]+offsets[:-1])/2])
            for offset in offsets:
                transition=transition_length(pose[3],offset-lateral,16.)
                path=self.assess(self.curve(pose,station,planning_horizon,float(offset),transition),pose,objects,station)
                if path is not None:options.append(path)
            # Prefer a complete near-obstacle pass with minimal lateral motion.
            # When every candidate is cut, compare usable distance first.
            full=[p for p in options if not p['rolling_partial']]
            old=self.active['offset'] if self.active is not None else lateral
            ranked=(sorted(full,key=lambda p:(abs(p['offset']),abs(p['offset']-old))) if full else
                sorted(options,key=lambda p:(-p['rolling_forward'],abs(p['offset']-old),abs(p['offset']))))
            for path in ranked:
                selected=self.trackable(path,pose,objects)
                if selected is not None:
                    phase='PROGRESS' if path['rolling_partial'] else 'AVOID'
                    break
        if selected is None:
            # A worker/search pause never invalidates an independently checked
            # previous world curve. Its original physical end remains binding.
            kept=self.committed(pose,objects,station,horizon)
            selected=self.trackable(self.assess(kept,pose,objects,station),pose,objects)
            if selected is not None:phase=self.phase
        if selected is None:
            self.mode='STOPPED'
            result['rolling_planner']=dict(phase='UNAVAILABLE',candidate_count=len(options),obstacle_distance_m=distance,
                processing_ms=(time.perf_counter()-began)*1000.)
            return dict(path=None,state='STOPPED',reason='ROLLING_NO_EXECUTABLE_CORRIDOR',speed_mps=0.,terminal=False)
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
        if phase=='AVOID' and blocked:
            ends=[self.obstacle_end(o,station) for o,hit in zip(objects,hits) if hit]
            if ends:
                nearest=min(ends);self.pass_station=max(e for e in ends if e<=nearest+10.)
        if phase=='GLOBAL':self.pass_station=None
        self.phase=phase;self.active=selected
        self.mode='RETURN_GLOBAL' if phase=='RETURN' else 'FOLLOW_GLOBAL' if phase in ('GLOBAL','APPROACH') else 'FOLLOW_LOCAL'
        self.last_duration_ms=(time.perf_counter()-began)*1000.
        result['rolling_planner']=dict(phase=phase,candidate_count=len(options),obstacle_distance_m=distance,
            candidate_horizon_m=horizon,observation_horizon_m=sensing,comparison_forward_m=comparison_forward,
            approach_trigger_m=trigger,selected_offset_m=selected['offset'],usable_distance_m=selected['rolling_reach'],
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
