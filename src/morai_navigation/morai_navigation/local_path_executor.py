"""Fast, independently validated execution of a bounded world-frame local path.

Slow planner data errors do not invalidate a still-safe trajectory. This node
never reuses stale sensor data: each outgoing plan gets full geometry, road and
motion collision checks on fresh state/occupancy. No vehicle command publisher.
"""
import json,math,time,hashlib
from pathlib import Path
import numpy as np
from dataclasses import replace
from morai_common.collision import trajectory_collides
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath
from vehicle_state_interface_msgs.msg import CmdAndPoseVel,RoutePlan,LocalPlanCandidates,LocalPlan,TrackedObstacles
from morai_common.occupancy import stamp_seconds,decode_occupancy
from morai_common.safety import VehicleEnvelope
from .common import parameter,fresh_state,run
from .lattice_inspection import InspectionConfig
from .lattice_road import LatticeRoad
from .local_route_core import LocalRouteSelector
from .speed_profile import route_speed_limit,finite_prefix_speed_limit,terminal_speed_limit
from .plan_contract import global_reference, braking_prefix, path_status,returning_path,body_checked_local
from .latest_inputs import LatestInputs
from .moving_guard_profile import moving_guard_limit
from .nominal_speed_governor import nominal_speed_ceiling
from .offroad_comfort_filter import OffroadComfortFilter
from .checked_collision_prefix import checked_collision_prefix,checked_forward_remainder
from .curve_speed_preview import CurveSpeedSettings,curve_speed_preview,selected_tight_curve_preview
from .candidate_handoff import line_clearance


def transient_search_failure(status):
    reason=status.removeprefix('BLOCKED: ')
    # Source adapters wrap the same timing failure; do not revoke geometry
    # because its spelling changed on the way through an occupancy adapter.
    prefixes=('Canonical obstacle input invalid: ', 'Raw obstacle input invalid: ')
    while True:
        prefix=next((p for p in prefixes if reason.startswith(p)),None)
        if prefix is None:break
        reason=reason[len(prefix):]
    return reason in ('OBSTACLE_INPUT_UNAVAILABLE','INPUT_AGED_DURING_EXECUTION_CHECK',
                      'INPUT_AGED_DURING_EXECUTION_RECHECK',
                      'Vehicle state stale','Canonical obstacle input stale','Raw obstacle input stale',
                      'Tracked obstacle input missing/stale','Vehicle state missing or invalid',
                      'LIDAR STALE','STALE_LIDAR','STALE_AFTER_PROCESSING','DESKEW_POSE_GAP')



def candidate_search_failure(status):
    """Recognize a failed search, never an explicit revocation of a mission.

    A finite lattice search can fail while its previously committed world
    curve remains usable. Its occupancy evidence must reach the independent
    executor before that curve can be considered again.
    """
    reason=status.removeprefix('BLOCKED: ')
    if reason=='ALL_CANDIDATES_OBSTRUCTED':return True
    if reason in ('POST_PREVIEW_RECHECK: ENTRY_MISMATCH','LATEST_INPUT_RECHECK: ENTRY_MISMATCH'):return True
    prefix='NO_EXECUTABLE_PATH: '
    known={'NO_PATH','DISCONNECTED_PATH','STEERING_LIMIT','ENTRY_MISMATCH',
           'CURRENT_BODY_OCCUPIED','FULL_BODY_COLLISION','POLYLINE_OBSTACLE_CONTACT','MAPPED_ROAD_UNAVAILABLE',
           'OUTSIDE_MAPPED_ROAD','CURRENT_BODY_OUTSIDE_ROAD'}
    return reason.startswith(prefix) and set(reason[len(prefix):].split(','))<=known


class LocalPathExecutor(Node):
    def __init__(self):
        super().__init__('local_path_executor')
        self.frame=parameter(self,'frame_id','mgeo_local')
        self.period=parameter(self,'update_period_s',.05)
        self.candidate_timeout=parameter(self,'candidate_timeout_s',.8)
        self.retain_validated_geometry=parameter(self,'retain_validated_geometry',False)
        self.candidate_handoff_enabled=parameter(self,'candidate_handoff_enabled',False)
        self.retain_avoidance_until_blocked=parameter(self,'retain_avoidance_until_blocked',False)
        self.switch_clearance=parameter(self,'candidate_switch_clearance_m',0.)
        self.replacement_clearance=parameter(self,'candidate_replacement_clearance_m',.3)
        if not all(math.isfinite(v) for v in (self.switch_clearance,self.replacement_clearance)) or not 0<=self.switch_clearance<self.replacement_clearance<=1.:
            raise ValueError('Invalid candidate clearance hysteresis')
        self.alternatives=[];self.bundle_primary=None;self.active_band=-1;self.active_index=-1
        self.last_validated_index=-1
        self.last_validated_band=-1
        self.proposal_watermark=0.
        self.collision_prefix_enabled=parameter(self,'collision_prefix_enabled',False)
        self.obstacle_follow_gap_m=parameter(self,'obstacle_follow_gap_m',0.)
        self.moving_guard_profile_enabled=parameter(self,'moving_guard_profile_enabled',False)
        self.guard_profiles={};self.guard_profile_caps={};self.moving_guard_profile_reason='DISABLED'
        self.last_moving_output=None;self.moving_guard_identity=None
        self.nominal_guard_enabled=parameter(self,'nominal_guard_enabled',False)
        self.nominal_guard_reserve=parameter(self,'nominal_guard_sensor_age_reserve_s',.5)
        if not math.isfinite(self.nominal_guard_reserve) or not 0<=self.nominal_guard_reserve<=.5:
            raise ValueError('Invalid nominal guard age reserve')
        self.guard_feedback=None;self.guard_feedback_rx=0.;self.nominal_guard_reason='NOT_EVALUATED'
        self.nominal_guard_feedback_audit=None
        self.nominal_cap_carry_enabled=parameter(self,'nominal_cap_carry_enabled',False)
        self.last_nominal_ceiling=None
        if not .02<=self.period<=.2 or not self.period<self.candidate_timeout<=1.:raise ValueError('Invalid execution timing')
        self.cfg=InspectionConfig(**{k:parameter(self,k,v) for k,v in dict(front=3.5,rear=1.2,half_width=1.05,
            wheelbase=2.7,max_steer_deg=36.25,steering_command_limit=1.,margin=.25,step=.25,max_curvature=.13,continuous_polygon_sweep=True,polyline_local_paths=False,return_full_body_checks=False,
            global_entry_distance_m=.5,global_entry_heading_rad=.25).items()})
        self.speed=parameter(self,'max_speed_kmh',30.);self.cfg.cruise_mps=self.speed/3.6;self.cfg.validate()
        self.cfg.fixed_cruise_speed=parameter(self,'fixed_cruise_speed',False)
        self.curve_preview_enabled=parameter(self,'curve_speed_preview_enabled',False)
        self.curve_reference_only=parameter(self,'curve_reference_only',True)
        self.smooth_terminal_stop=parameter(self,'smooth_terminal_stop_enabled',False)
        self.terminal_response_s=parameter(self,'terminal_response_s',.5)
        if not math.isfinite(self.terminal_response_s) or self.terminal_response_s<=0:raise ValueError('Invalid terminal response')
        self.curve_settings=CurveSpeedSettings(**{k:parameter(self,'curve_'+k,v)
            for k,v in CurveSpeedSettings().__dict__.items()})
        self.curve_settings.validate()
        emergency_deceleration=parameter(self,'safety_deceleration_mps2',2.)
        planning_deceleration=parameter(self,'planning_deceleration_mps2',emergency_deceleration)
        if not math.isfinite(planning_deceleration) or not 0<planning_deceleration<=emergency_deceleration:
            raise ValueError('Invalid planning deceleration')
        self.nominal_reaction=parameter(self,'safety_reaction_s',.35)
        self.nominal_clearance=parameter(self,'safety_clearance_m',1.5)
        if not all(math.isfinite(v) and v>0 for v in (self.nominal_reaction,self.nominal_clearance)):
            raise ValueError('Invalid nominal braking policy')
        self.prefix_braking=(self.nominal_reaction+.5,planning_deceleration)
        self.nominal_envelope=VehicleEnvelope(**{k:getattr(self.cfg,k) for k in
            ('front','rear','half_width','wheelbase','max_steer_deg','steering_command_limit','margin','continuous_polygon_sweep')})
        folder=parameter(self,'map_path','');self.rows=json.loads((Path(folder)/'link_set.json').read_text())
        self.offroad_comfort_enabled=parameter(self,'offroad_comfort_filter_enabled',False)
        self.offroad_comfort_margin=parameter(self,'offroad_comfort_map_margin_m',self.cfg.margin)
        if not math.isfinite(self.offroad_comfort_margin) or self.offroad_comfort_margin<self.cfg.margin:
            raise ValueError('Off-road map margin cannot reduce the vehicle policy margin')
        try:structure_rows=json.loads((Path(folder)/'object_set.json').read_text())
        except (OSError,ValueError):structure_rows=[]
        self.offroad_comfort_filter=OffroadComfortFilter(self.rows,structure_rows,self.offroad_comfort_margin)
        self.offroad_comfort_audit=None
        self.adjacent=parameter(self,'allow_lane_changes',True)
        self.road_geometry_cache_enabled=parameter(self,'road_geometry_cache_enabled',False)
        self.route=None;self.validator=None;self.candidate=None;self.geometry=None;self.candidate_rx=0.;self.hard_stop='WAIT_PLANNING_CANDIDATE'
        self.validated_candidate=None
        self.last_validated=None
        self.rejected_obstacle_stamp=None
        self.state=None;self.state_rx=0.;self.objects=None;self.objects_rx=0.;self.search_status='WAIT'
        self.input_mailbox=LatestInputs();self.sensor_group=ReentrantCallbackGroup()
        self.output=self.create_publisher(LocalPlan,'/planning/local_plan',1)
        self.path_pub=self.create_publisher(RosPath,'/planning/local_path',1)
        self.status_pub=self.create_publisher(String,'/planning/execution_status',1)
        latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        latest=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(RoutePlan,'/planning/route',self.on_route,latch)
        self.create_subscription(LocalPlan,'/planning/local_plan_candidate',self.on_candidate,latest)
        self.create_subscription(LocalPlanCandidates,'/planning/local_plan_candidates',self.on_candidates,latest)
        self.create_subscription(String,'/planning/selection_status',self.on_speed_profile,1)
        self.create_subscription(String,'/safety/status',self.on_guard_feedback,1)
        self.create_subscription(CmdAndPoseVel,'/vehicle/state',self.queue_state,1,callback_group=self.sensor_group)
        self.create_subscription(TrackedObstacles,'/safety/current_obstacles',self.queue_objects,latest,callback_group=self.sensor_group)
        self.create_timer(self.period,self.tick)

    def on_state(self,msg):
        if self.state is not None and msg.map_id!=self.state.map_id:self.clear_candidate('VEHICLE_MAP_CHANGED')
        self.state=msg;self.state_rx=time.monotonic()
    def on_objects(self,msg):self.objects=msg;self.objects_rx=time.monotonic()

    def on_guard_feedback(self,msg):
        try:
            value=json.loads(msg.data)
            if not isinstance(value,dict):raise ValueError('Invalid guard feedback')
            self.guard_feedback=value;self.guard_feedback_rx=time.monotonic()
        except (ValueError,TypeError):self.guard_feedback=None

    def nominal_speed_limit(self,pose,objects,requested,now,*,path=None):
        self.nominal_guard_reason='DISABLED'
        if not self.nominal_guard_enabled:return None
        feedback=self.guard_feedback
        if abs(pose[3])<=.5:
            self.nominal_guard_reason='LOW_SPEED_UNOBSERVED_CURVATURE';return None
        finite=lambda x:isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x)
        values=[feedback.get(k) for k in ('stamp_s','state_stamp_s','measured_curvature')] if feedback else []
        self.nominal_guard_feedback_audit=dict(
            receive_age_s=time.monotonic()-self.guard_feedback_rx if feedback else None,
            stamp_age_s=now-feedback['stamp_s'] if feedback and finite(feedback.get('stamp_s')) else None,
            state_age_s=now-feedback['state_stamp_s'] if feedback and finite(feedback.get('state_stamp_s')) else None,
            input_valid=bool(feedback and feedback.get('input_valid') is True),
            map_matches=bool(feedback and type(feedback.get('map_id')) is int and feedback['map_id']==self.state.map_id))
        if (not feedback or feedback.get('input_valid') is not True
                or type(feedback.get('map_id')) is not int or feedback['map_id']!=self.state.map_id
                or not 0<=time.monotonic()-self.guard_feedback_rx<=.3
                or len(values)!=3 or not all(finite(v) for v in values)
                or not 0<=now-values[0]<=.3 or not 0<=now-values[1]<=.3):
            self.nominal_guard_reason='GUARD_FEEDBACK_UNAVAILABLE';return None
        age=now-stamp_seconds(self.objects.header.stamp)
        if not 0<=age<=.5:
            self.nominal_guard_reason='OCCUPANCY_AGED';return None
        comfort_objects=objects
        if self.offroad_comfort_enabled and path is not None:
            filter_started=time.perf_counter()
            # Preserve source flags which the shared geometry decoder does
            # not expose. Copies are only for optional comfort classification;
            # original geometry and control occupancy remain unchanged.
            tagged=[dict(obj,coasting=bool(item.coasting),
                unverified_motion=bool(not item.motion_verified and math.hypot(item.velocity.x,item.velocity.y)>0.),
                association_uncertainty_m=float(item.uncertainty_m))
                for obj,item in zip(objects,self.objects.objects)]
            possible=getattr(self.offroad_comfort_filter,'possible_static_match',None)
            if callable(possible) and not possible(tagged):
                # A full match requires containing the whole unexpanded
                # polygon in a mapped structure capsule. If this necessary
                # condition fails for every object, retain them all cheaply.
                comfort_objects=tagged
                self.offroad_comfort_audit=dict(model='OFFROAD_COMFORT_ONLY',
                    available=self.offroad_comfort_filter.available,input_count=len(tagged),excluded_count=0,
                    map_margin_m=self.offroad_comfort_margin,fast_no_match=True,
                    reason='NO_POSSIBLE_STATIC_MAP_MATCH' if self.offroad_comfort_filter.available else 'ROAD_MAP_UNAVAILABLE',
                    hard_obstacles_unchanged=True,objects=[dict(id=obj['id'],source_id=obj['source_id'],
                        excluded=False,reason='NO_POSSIBLE_STATIC_MAP_MATCH') for obj in tagged])
            else:
                comfort_objects,self.offroad_comfort_audit=self.offroad_comfort_filter.filter(
                    tagged,path['xy'],path['yaw'],pose,self.nominal_envelope)
            self.offroad_comfort_audit.update(processing_ms=(time.perf_counter()-filter_started)*1000.,
                state_stamp_s=stamp_seconds(self.state.header.stamp),
                obstacle_stamp_s=stamp_seconds(self.objects.header.stamp),map_id=self.state.map_id,
                frame_id=self.frame,hard_guardian='UNCHANGED_ALL_OBJECTS',
                hard_guard_preview='UNCHANGED_ALL_OBJECTS')
        result=nominal_speed_ceiling(pose,comfort_objects,self.nominal_envelope,requested,values[2],
            max(age,self.nominal_guard_reserve),reaction=self.nominal_reaction,
            planning_deceleration=self.prefix_braking[1],clearance=self.nominal_clearance)
        self.nominal_guard_reason='FRESH_NOMINAL_SPEED_CEILING'
        return result

    def on_speed_profile(self,msg):
        if not self.moving_guard_profile_enabled:return
        try:
            profile=json.loads(msg.data).get('guard_speed_profile')
            if not isinstance(profile,dict):return
            key=profile.get('candidate_stamp_ns')
            if type(key) is not int or key<=0:return
            self.guard_profiles[key]=profile
            while len(self.guard_profiles)>8:self.guard_profiles.pop(next(iter(self.guard_profiles)))
        except (ValueError,TypeError,AttributeError):return

    def moving_speed_limit(self,source,geometry,pose,now):
        self.moving_guard_profile_reason='DISABLED'
        self.moving_guard_identity=None
        if self.cfg.polyline_local_paths and not global_reference(source.status):
            self.moving_guard_profile_reason='POLYLINE_LOCAL_PATH';return None
        if not self.moving_guard_profile_enabled:return None
        key=source.header.stamp.sec*10**9+source.header.stamp.nanosec
        digest=hashlib.sha256(np.asarray(geometry[0],dtype='<f8').tobytes()).hexdigest()
        identity=(key,digest)
        self.moving_guard_identity=identity
        held=self.guard_profile_caps.get(identity)
        fallback=None if held is None else dict(held_cap_mps=held,speed_limit_mps=held,retained_minimum=True)
        previous=self.last_moving_output
        if fallback is None and previous is not None and previous[0]!=identity:
            fallback=dict(speed_limit_mps=previous[1],pending_profile=True)
        profile=self.guard_profiles.get(key)
        if profile is None:
            self.moving_guard_profile_reason='MISSING_PROFILE';return fallback
        if not 0<=now-key/1e9<=self.candidate_timeout:
            self.moving_guard_profile_reason='EXPIRED_PROFILE_RETAIN_MINIMUM' if held is not None else 'EXPIRED_PROFILE'
            return fallback
        route_key=source.route_header.stamp.sec*10**9+source.route_header.stamp.nanosec
        if (profile.get('route_stamp_ns')!=route_key or type(profile.get('map_id')) is not int or profile.get('map_id')!=source.map_id
                or profile.get('frame_id')!=source.header.frame_id
                or profile.get('route_frame_id')!=source.route_header.frame_id
                or profile.get('geometry_digest')!=digest):
            self.moving_guard_profile_reason='IDENTITY_MISMATCH';return fallback
        if profile.get('unavailable') is True:
            self.moving_guard_profile_reason='PROFILE_UNAVAILABLE_RETAIN_CEILING';return fallback
        if profile.get('no_constraints') is True:
            self.moving_guard_profile_reason='MATCHED_PROFILE_NO_CONSTRAINTS'
            return None if held is None else dict(speed_limit_mps=held,retained_minimum=True)
        try:
            base=np.asarray(profile.get('xy'),float);final=np.asarray(geometry[0],float)
            if base.ndim!=2 or base.shape[1]!=2 or not 3<=len(base)<=1000:raise ValueError('Invalid profile geometry')
            matches=np.flatnonzero(np.all(base==final[0],axis=1))
            if not any(np.array_equal(base[i:i+len(final)],final) for i in matches):
                raise ValueError('Profile is not the source curve')
        except (ValueError,TypeError,IndexError):
            self.moving_guard_profile_reason='PROFILE_GEOMETRY_MISMATCH';return fallback
        result=moving_guard_limit(profile,pose)
        if result is None:
            self.moving_guard_profile_reason='NO_REMAINING_UNAMBIGUOUS_CONSTRAINT';return fallback
        cap=result['speed_limit_mps'] if held is None else min(held,result['speed_limit_mps'])
        self.guard_profile_caps[identity]=cap
        # Keep the current accepted and previous fallback generations, even
        # when newer proposals arrive faster than they can be entered.
        protected={identity}
        if self.last_validated is not None:
            old,old_geometry,_=self.last_validated
            protected.add((old.header.stamp.sec*10**9+old.header.stamp.nanosec,
                hashlib.sha256(np.asarray(old_geometry[0],dtype='<f8').tobytes()).hexdigest()))
        for old in list(self.guard_profile_caps):
            if len(self.guard_profile_caps)<=10:break
            if old not in protected:self.guard_profile_caps.pop(old)
        self.moving_guard_profile_reason='MOVING_ENVELOPE'
        return dict(result,speed_limit_mps=cap,retained_minimum=held is not None and held<result['speed_limit_mps'])

    def queue_state(self,msg):self.input_mailbox.put('state',msg)
    def queue_objects(self,msg):self.input_mailbox.put('objects',msg)

    def drain_sensor_inputs(self):
        entries=self.input_mailbox.take()
        for _,key,message,received in entries:
            if key=='state':self.on_state(message);self.state_rx=received
            elif key=='objects':self.on_objects(message);self.objects_rx=received
        return bool(entries)

    def refresh_aged_inputs(self,state_stamp,obstacle_stamp,state_aged,obstacles_aged):
        """Only newer, genuinely fresh observations may earn one full retry."""
        if not self.drain_sensor_inputs():return False
        if self.hard_stop:raise ValueError(self.hard_stop)
        now=self.get_clock().now().nanoseconds/1e9
        fresh_state(self,self.state,self.state_rx,self.frame)
        if self.route is None or self.state.map_id!=self.route.map_id:raise ValueError('VEHICLE_MAP_CHANGED')
        if self.objects is None or time.monotonic()-self.objects_rx>.5:raise ValueError('EXECUTION_OBSTACLES_STALE')
        decode_occupancy(self.objects,now,self.frame,self.route.map_id,.5)
        return (not state_aged or stamp_seconds(self.state.header.stamp)>state_stamp) and (
            not obstacles_aged or stamp_seconds(self.objects.header.stamp)>obstacle_stamp)

    def refresh_initial_stale_inputs(self,reason):
        """Use a queued newer batch after an initial freshness-only failure.

        This is the same bounded retry as the post-validation age crossing.
        Checking old geometry at its own original stamp only distinguishes a
        freshness error from malformed data; it never authorizes old inputs.
        """
        if reason not in ('Vehicle state stale','EXECUTION_OBSTACLES_STALE','Canonical obstacle input stale'):
            return None
        state,objects,route=self.state,self.objects,self.route
        if state is None or objects is None or route is None or self.hard_stop:return None
        now=self.get_clock().now().nanoseconds/1e9;received=time.monotonic()
        state_stamp=stamp_seconds(state.header.stamp);obstacle_stamp=stamp_seconds(objects.header.stamp)
        if (state.status!=CmdAndPoseVel.VALID or state.header.frame_id!=self.frame or state.map_id!=route.map_id
                or not 0<state_stamp<=now or not 0<obstacle_stamp<=now):return None
        p,q=state.pose.position,state.pose.orientation
        if (not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,state.twist.linear.x))
                or math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)<1e-6):return None
        try:decode_occupancy(objects,obstacle_stamp,self.frame,route.map_id,.5)
        except ValueError:return None
        state_aged=now-state_stamp>.3 or received-self.state_rx>.3
        obstacles_aged=now-obstacle_stamp>.5 or received-self.objects_rx>.5
        if not (state_aged or obstacles_aged):return None
        if not self.refresh_aged_inputs(state_stamp,obstacle_stamp,state_aged,obstacles_aged):return None
        if self.route is not route:raise ValueError('PLANNING_ROUTE_CHANGED')
        return dict(initial_failure_reason=reason,previous_state_stamp_s=state_stamp,
            previous_obstacle_stamp_s=obstacle_stamp,previous_state_age_s=now-state_stamp,
            previous_sensor_age_s=now-obstacle_stamp)

    def clear_candidate(self,reason):
        self.candidate=None;self.geometry=None;self.validated_candidate=None;self.hard_stop=reason
        self.last_validated=None
        self.alternatives=[];self.bundle_primary=None;self.active_band=-1;self.active_index=-1
        self.last_validated_index=-1
        self.last_validated_band=-1

    def on_route(self,msg):
        self.alternatives=[];self.bundle_primary=None;self.active_band=-1;self.active_index=-1
        self.proposal_watermark=0.
        self.last_validated_index=-1
        self.last_validated_band=-1
        self.guard_profiles.clear()
        self.guard_profile_caps.clear()
        self.last_moving_output=None
        self.last_nominal_ceiling=None
        self.route=msg;self.candidate=None;self.geometry=None;self.validator=None;self.hard_stop='WAIT_PLANNING_CANDIDATE'
        self.validated_candidate=None
        self.last_validated=None
        self.rejected_obstacle_stamp=None
        try:
            if msg.header.frame_id!=self.frame or not 3<=len(msg.poses)<=50000:raise ValueError('INVALID_GLOBAL_ROUTE')
            if any(p.header.frame_id and p.header.frame_id!=self.frame for p in msg.poses):raise ValueError('GLOBAL_ROUTE_FRAME_MISMATCH')
            reference=np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses])
            lengths=np.linalg.norm(np.diff(reference,axis=0),axis=1)
            if not np.isfinite(reference).all() or np.any(lengths<1e-5) or lengths.max()>3.:raise ValueError('INVALID_GLOBAL_ROUTE')
            self.validator=LocalRouteSelector(reference,LatticeRoad(self.rows,msg.link_ids,self.adjacent,
                cache_static_geometry=self.road_geometry_cache_enabled),self.cfg,prefix_braking=self.prefix_braking,
                obstacle_follow_gap_m=self.obstacle_follow_gap_m)
        except (ValueError,KeyError) as error:self.hard_stop=str(error)

    def matches_route(self,msg):
        return (self.route is not None and msg.map_id==self.route.map_id and msg.header.frame_id==self.frame
                and msg.route_header==self.route.header)

    def on_candidate(self,msg):
        if not self.matches_route(msg):return  # A delayed previous mission cannot affect this one.
        if self.candidate_handoff_enabled:
            if stamp_seconds(msg.header.stamp)<self.proposal_watermark:return
            # The bundle and compatibility single-path topic can arrive in either order.
            if self.bundle_primary is not None and msg==self.bundle_primary:return
            self.proposal_watermark=stamp_seconds(msg.header.stamp)
        self.search_status=msg.status
        if not msg.valid or msg.blocked:
            if transient_search_failure(msg.status):return
            collision_recheck=(self.collision_prefix_enabled and msg.status.removeprefix('BLOCKED: ') in
                ('POST_PREVIEW_RECHECK: FULL_BODY_COLLISION','LATEST_INPUT_RECHECK: FULL_BODY_COLLISION'))
            handoff_search_failure=(self.candidate_handoff_enabled and
                (msg.status.removeprefix('BLOCKED: ').startswith('DISTANCE_CANDIDATES_UNAVAILABLE: ')
                 or msg.status.removeprefix('BLOCKED: ') in ('LATEST_INPUT_RECHECK: POLYLINE_OBSTACLE_CONTACT',
                    'POST_PREVIEW_RECHECK: POLYLINE_OBSTACLE_CONTACT','POST_HANDOFF_RECHECK: POLYLINE_OBSTACLE_CONTACT',
                    'POST_HANDOFF_RECHECK: ENTRY_MISMATCH')))
            if candidate_search_failure(msg.status) or collision_recheck or handoff_search_failure:
                rejected=stamp_seconds(msg.obstacle_stamp)
                if math.isfinite(rejected) and rejected>0:
                    self.rejected_obstacle_stamp=max(rejected,self.rejected_obstacle_stamp or rejected)
                    return
            self.clear_candidate(msg.status or 'PLANNER_BLOCKED')
            return
        try:
            geometry=self.decode_geometry(msg)
            # An expired proposal cannot replace geometry already validated by
            # this executor. Its original generation time is never rewritten.
            age=self.get_clock().now().nanoseconds/1e9-stamp_seconds(msg.header.stamp)
            if (self.retain_validated_geometry and stamp_seconds(msg.header.stamp)>0 and self.last_validated is not None
                    and self.matches_route(self.last_validated[0])
                    and self.hard_stop is None and age>self.candidate_timeout):return
            self.geometry=geometry;self.candidate=msg;self.candidate_rx=time.monotonic();self.hard_stop=None
            self.active_index=-1
            self.validated_candidate=None
        except ValueError as error:self.clear_candidate(str(error))

    def decode_geometry(self,msg):
        if not 3<=len(msg.poses)<=1000:raise ValueError('INVALID_EXECUTION_PATH')
        if any(p.header.frame_id and p.header.frame_id!=self.frame for p in msg.poses):raise ValueError('EXECUTION_PATH_FRAME_MISMATCH')
        xy=np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses]);yaw=[]
        for p in msg.poses:
            q=p.pose.orientation;norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
            if not math.isfinite(norm) or not .99<=norm<=1.01:raise ValueError('INVALID_EXECUTION_HEADING')
            yaw.append(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        if not np.isfinite(xy).all():raise ValueError('INVALID_EXECUTION_PATH')
        return xy,np.unwrap(yaw)

    def on_candidates(self,bundle):
        if not self.candidate_handoff_enabled or not bundle.plans:return
        now=self.get_clock().now().nanoseconds/1e9;generation=stamp_seconds(bundle.header.stamp)
        if generation<self.proposal_watermark or not 0<=now-generation<=self.candidate_timeout:return
        if self.hard_stop is not None and self.proposal_watermark>0 and generation<=self.proposal_watermark:return
        if not 1<=len(bundle.plans)<=7 or len(bundle.plans)!=len(bundle.indices):return
        if len(set(bundle.indices))!=len(bundle.indices) or bundle.preferred_band not in (-1,0,1,2):return
        if len(bundle.plans)==1 and (not bundle.plans[0].valid or bundle.plans[0].blocked):
            if bundle.plans[0].header==bundle.header:self.on_candidate(bundle.plans[0])
            return
        offers=[];received=time.monotonic()
        try:
            for plan,index in zip(bundle.plans,bundle.indices):
                if (not self.matches_route(plan) or plan.header!=bundle.header or not plan.valid or plan.blocked
                        or not -1<=index<=6 or not math.isfinite(plan.target_speed_mps)
                        or not 0<plan.target_speed_mps<=self.speed/3.6+.001
                        or not 0<stamp_seconds(plan.obstacle_stamp)<=generation):return
                offers.append((plan,self.decode_geometry(plan),received,index))
        except ValueError:return
        keep=(self.retain_validated_geometry and self.last_validated is not None
            and self.matches_route(self.last_validated[0]) and not global_reference(self.last_validated[0].status)
            and ((self.last_validated_band==bundle.preferred_band and bundle.preferred_band>=0)
                 or (self.retain_avoidance_until_blocked and self.last_validated[0].status=='FOLLOW_LOCAL'
                     and bundle.plans[0].status=='FOLLOW_LOCAL')))
        previous_index=self.last_validated_index
        self.on_candidate(bundle.plans[0])
        if self.candidate is None:return
        self.bundle_primary=bundle.plans[0];self.alternatives=offers
        self.active_band=bundle.preferred_band;self.active_index=bundle.indices[0]
        if keep:
            self.candidate,self.geometry,self.candidate_rx=self.last_validated
            self.validated_candidate=self.candidate;self.active_index=previous_index

    def rechecked_alternative(self,source,pose,objects,now,started,status,minimum_limit=0.,minimum_clearance=0.):
        """No stop output between rejecting one curve and checking its replacements."""
        offers=list(self.alternatives);audit=[]
        if self.retain_validated_geometry and self.last_validated is not None and self.last_validated[0] is not source:
            offers.insert(0,(*self.last_validated,self.last_validated_index))
        if self.retain_avoidance_until_blocked and self.last_validated_index in (0,1,2,4,5,6):
            index=self.last_validated_index
            offers.sort(key=lambda offer:((offer[3]-3)*(index-3)<0,abs(offer[3]-index)))
        for proposal,geometry,received,index in offers:
            if proposal is source or not self.matches_route(proposal):continue
            validated=self.last_validated is not None and proposal is self.last_validated[0]
            age=now-stamp_seconds(proposal.header.stamp)
            if age<0 or stamp_seconds(proposal.header.stamp)<=0:continue
            if (age>self.candidate_timeout or started-received>self.candidate_timeout) and not validated:continue
            if not 0<stamp_seconds(proposal.obstacle_stamp)<=stamp_seconds(self.objects.header.stamp):continue
            if not math.isfinite(proposal.target_speed_mps) or not 0<proposal.target_speed_mps<=self.speed/3.6+.001:continue
            xy,yaw=geometry;begin=max(0,int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)))-1)
            path=dict(xy=xy[begin:],yaw=yaw[begin:],global_follow=global_reference(proposal.status),
                return_path=returning_path(proposal.status),
                body_checked_recovery=body_checked_local(proposal.status),
                braking_prefix=self.collision_prefix_enabled and braking_prefix(proposal.status))
            valid,why=self.validator.validate(path,pose,objects)
            clearance=line_clearance(path['xy'],objects) if valid and minimum_clearance>0 else None
            limit=(proposal.target_speed_mps if proposal.terminal else
                self.validator.finite_prefix_speed(path,pose,proposal.target_speed_mps)) if valid else 0.
            audit.append(dict(index=index,valid=valid,reason=why,finite_limit_mps=limit,line_clearance_m=clearance))
            if valid and limit>minimum_limit+1e-6 and (clearance is None or clearance>=minimum_clearance):
                status.update(alternative_checks=audit,handoff_selected_index=index,
                    handoff_source_stamp_s=stamp_seconds(proposal.header.stamp))
                return proposal,geometry,received,path,begin,index
        status['alternative_checks']=audit
        return None

    def tick(self):
        self._tick(True,time.monotonic())

    def _tick(self,retry_allowed,cycle_started,retry_evidence=None):
        # Route/candidate callbacks and the timer share the default mutually
        # exclusive group. Sensor callbacks only write a locked mailbox; the
        # validation below owns a frozen batch and all execution state.
        self.drain_sensor_inputs()
        started=time.monotonic();stamp=self.get_clock().now().to_msg();now=stamp_seconds(stamp)
        msg=LocalPlan();msg.header.frame_id=self.frame;msg.header.stamp=stamp
        if self.route is not None:msg.route_header=self.route.header;msg.map_id=self.route.map_id
        status={'active_path_valid':False,'search_status':self.search_status,'retained_while_replanning':False}
        status['return_full_body_checks']=self.cfg.return_full_body_checks
        self.nominal_guard_reason='NOT_EVALUATED'
        self.nominal_guard_feedback_audit=None
        self.offroad_comfort_audit=None
        status['validation_attempts']=1 if retry_allowed else 2
        if retry_evidence is not None:status['input_refresh_retry']=retry_evidence
        initial_inputs_validated=False
        try:
            if self.hard_stop:raise ValueError(self.hard_stop)
            if self.candidate is None or self.validator is None:raise ValueError('WAIT_PLANNING_CANDIDATE')
            source=self.candidate
            status['returning_candidate']=returning_path(source.status)
            if not self.matches_route(source):raise ValueError('PLANNING_ROUTE_CHANGED')
            age=now-stamp_seconds(source.header.stamp);status['candidate_age_s']=age
            expired=age>self.candidate_timeout or started-self.candidate_rx>self.candidate_timeout
            discarded_pending=False
            if (expired and age>=0 and stamp_seconds(source.header.stamp)>0 and self.retain_validated_geometry
                    and self.last_validated is not None and self.matches_route(self.last_validated[0])
                    and source is not self.validated_candidate and math.isfinite(source.target_speed_mps)
                    and 0<source.target_speed_mps<=self.speed/3.6+.001):
                # A new proposal may expire before its first execution tick.
                # Restore the preceding geometry with its original timestamps;
                # all current state/occupancy/body checks below still apply.
                status['discarded_pending_candidate_age_s']=age
                self.candidate,self.geometry,self.candidate_rx=self.last_validated
                source=self.candidate
                if not self.matches_route(source):raise ValueError('PLANNING_ROUTE_CHANGED')
                age=now-stamp_seconds(source.header.stamp);status['candidate_age_s']=age
                expired=age>self.candidate_timeout or started-self.candidate_rx>self.candidate_timeout
                discarded_pending=True
            held=expired and self.retain_validated_geometry and (self.validated_candidate is source or discarded_pending)
            if age<0 or stamp_seconds(source.header.stamp)<=0 or expired and not held:raise ValueError('PLANNING_CANDIDATE_STALE')
            if held:status['held_generation_age_s']=age
            pose=np.array(fresh_state(self,self.state,self.state_rx,self.frame))
            if self.state.map_id!=self.route.map_id:
                self.clear_candidate('VEHICLE_MAP_CHANGED');raise ValueError('VEHICLE_MAP_CHANGED')
            if self.objects is None or started-self.objects_rx>.5:raise ValueError('EXECUTION_OBSTACLES_STALE')
            objects,_=decode_occupancy(self.objects,now,self.frame,self.route.map_id,.5)
            initial_inputs_validated=True
            if self.rejected_obstacle_stamp is not None:
                status['rejected_obstacle_stamp_s']=self.rejected_obstacle_stamp
                if stamp_seconds(self.objects.header.stamp)<self.rejected_obstacle_stamp:
                    raise ValueError('WAIT_REJECTED_SEARCH_OCCUPANCY')
            xy,yaw=self.geometry
            i=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)));begin=max(0,i-1)
            path=dict(xy=xy[begin:],yaw=yaw[begin:],global_follow=global_reference(source.status),
                      return_path=returning_path(source.status),
                      body_checked_recovery=body_checked_local(source.status),
                      braking_prefix=self.collision_prefix_enabled and braking_prefix(source.status))
            if not math.isfinite(source.target_speed_mps) or not 0<source.target_speed_mps<=self.speed/3.6+.001:raise ValueError('INVALID_EXECUTION_SPEED')
            valid,why=self.validator.validate(path,pose,objects)
            geometry=self.geometry;received=self.candidate_rx;pending=False
            if (not valid and why=='ENTRY_MISMATCH' and self.retain_validated_geometry
                    and self.last_validated is not None and self.last_validated[0] is not source):
                # A new curve is a proposal until the moving car can enter it.
                # The previous curve gets the same complete current-input
                # checks; no other proposal failure can select this fallback.
                status['pending_candidate_age_s']=age
                proposed_obstacles=stamp_seconds(source.obstacle_stamp)
                if not math.isfinite(proposed_obstacles) or proposed_obstacles<=0:raise ValueError('INVALID_PROPOSAL_OBSTACLE_STAMP')
                self.rejected_obstacle_stamp=max(proposed_obstacles,self.rejected_obstacle_stamp or proposed_obstacles)
                status['rejected_obstacle_stamp_s']=self.rejected_obstacle_stamp
                if stamp_seconds(self.objects.header.stamp)<self.rejected_obstacle_stamp:
                    raise ValueError('WAIT_REJECTED_SEARCH_OCCUPANCY')
                source,geometry,received=self.last_validated
                if not self.matches_route(source):raise ValueError('PLANNING_ROUTE_CHANGED')
                age=now-stamp_seconds(source.header.stamp)
                if age<0 or stamp_seconds(source.header.stamp)<=0:raise ValueError('PLANNING_CANDIDATE_STALE')
                held=age>self.candidate_timeout or started-received>self.candidate_timeout
                if not math.isfinite(source.target_speed_mps) or not 0<source.target_speed_mps<=self.speed/3.6+.001:raise ValueError('INVALID_EXECUTION_SPEED')
                xy,yaw=geometry
                i=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)));begin=max(0,i-1)
                path=dict(xy=xy[begin:],yaw=yaw[begin:],global_follow=global_reference(source.status),
                          return_path=returning_path(source.status),
                          body_checked_recovery=body_checked_local(source.status),
                      braking_prefix=self.collision_prefix_enabled and braking_prefix(source.status))
                valid,why=self.validator.validate(path,pose,objects)
                pending=True;status.update(candidate_age_s=age,pending_candidate_reason='ENTRY_MISMATCH')
                if held:status['held_generation_age_s']=age
            handoff=None
            if (not valid and why=='CURRENT_BODY_OCCUPIED'
                    and (self.cfg.return_full_body_checks and path['return_path'] or path['body_checked_recovery'])):
                raise ValueError('EXECUTION_RECHECK: '+why)
            extension_limit=None;narrow=False
            if valid and self.candidate_handoff_enabled and not source.terminal and not path['braking_prefix']:
                limit=self.validator.finite_prefix_speed(path,pose,source.target_speed_mps)
                if limit+1e-6<source.target_speed_mps:extension_limit=limit
                if self.switch_clearance>0 and self.cfg.polyline_local_paths and source.status=='FOLLOW_LOCAL':
                    clearance=line_clearance(path['xy'],objects)
                    status['active_line_clearance_m']=clearance if math.isfinite(clearance) else None
                    narrow=clearance<self.switch_clearance
            if self.candidate_handoff_enabled and (not valid or extension_limit is not None or narrow):
                status['handoff_rejected_reason']=why if not valid else 'NARROWING_LINE_CLEARANCE' if narrow else 'FINITE_WINDOW_EXTENSION'
                handoff=self.rechecked_alternative(source,pose,objects,now,started,status,
                    minimum_limit=extension_limit if valid and extension_limit is not None else 0.,
                    minimum_clearance=self.replacement_clearance if valid and narrow else 0.)
                if handoff is not None:
                    source,geometry,received,path,begin,index=handoff
                    xy,yaw=geometry;valid=True;pending=False
                    age=now-stamp_seconds(source.header.stamp)
                    held=age>self.candidate_timeout or started-received>self.candidate_timeout
                    status['candidate_age_s']=age
            forward_evidence=None
            if (not valid and why=='FULL_BODY_COLLISION' and self.collision_prefix_enabled
                    and not (self.cfg.return_full_body_checks and path.get('return_path'))):
                forward,forward_audit=checked_forward_remainder(path,pose,objects,self.cfg,self.validator.validate)
                status['checked_forward_remainder']=forward_audit
                if forward is not None:
                    path=forward;begin+=forward_audit['source_start_index'];valid=True
                    forward_evidence=forward_audit
            prefix_evidence=None;prefix_limit=None
            if (not valid and why=='FULL_BODY_COLLISION' and self.collision_prefix_enabled
                    and not (self.cfg.return_full_body_checks and path.get('return_path'))):
                prefix,prefix_limit,prefix_evidence=checked_collision_prefix(path,pose,objects,self.cfg,
                    self.validator.validate,self.validator.finite_prefix_speed,source.target_speed_mps,
                    allow_prediction=getattr(self,'obstacle_follow_gap_m',0.)>0)
                status['collision_braking_prefix']=prefix_evidence
                if prefix is not None:path=prefix;valid=True
            if not valid:raise ValueError('EXECUTION_RECHECK: '+why)
            curve_preview=None;selected_preview=None
            if self.curve_preview_enabled:
                reference_preview=curve_speed_preview(self.validator.reference,pose,self.speed/3.6,self.curve_settings)
                # Road turning and a lateral out-and-back maneuver are
                # different constraints. The road-only policy is evaluated
                # against the immutable reference, regardless of the current
                # avoidance phase; selected-path curvature keeps its existing
                # independent geometry/steering limits.
                curve_preview=(reference_preview if self.curve_reference_only and reference_preview['bend_detected']
                    else None if self.curve_reference_only
                    else curve_speed_preview(path['xy'],pose,self.speed/3.6,self.curve_settings))
                status['curve_speed_preview']=curve_preview
                status['road_curve_preview']=reference_preview
                if self.curve_settings.angle_curvature_weighting:
                    selected_preview=selected_tight_curve_preview(path['xy'],path['yaw'],pose,self.speed/3.6,self.curve_settings)
                    status['selected_tracking_curve_preview']=selected_preview
            preview_limit=min((v['limit_mps']for v in (curve_preview,selected_preview)if v is not None),default=source.target_speed_mps)
            if preview_limit<source.target_speed_mps:
                # A slower target changes crossing arrival time as well.
                if trajectory_collides(path['xy'],path['yaw'],objects,
                        replace(self.cfg,cruise_mps=preview_limit),pose[3]):
                    raise ValueError('CURVE_TARGET_MOTION_COLLISION')
            # A newly visible footprint must affect the speed target without
            # waiting for the slow path search. This is a nominal speed cap;
            # the independent bridge alone owns emergency/latch authority.
            nominal=self.nominal_speed_limit(pose,objects,source.target_speed_mps,
                self.get_clock().now().nanoseconds/1e9,path=path)
            done=self.get_clock().now().to_msg();end=stamp_seconds(done)
            state_stamp=stamp_seconds(self.state.header.stamp);obstacle_stamp=stamp_seconds(self.objects.header.stamp)
            state_age=end-state_stamp;obstacle_age=end-obstacle_stamp
            status.update(checked_state_stamp_s=state_stamp,checked_obstacle_stamp_s=obstacle_stamp,
                          checked_state_age_s=state_age,checked_sensor_age_s=obstacle_age)
            if state_age>.3 or obstacle_age>.5:
                if retry_allowed and self.refresh_aged_inputs(state_stamp,obstacle_stamp,state_age>.3,obstacle_age>.5):
                    evidence=dict(previous_state_stamp_s=state_stamp,previous_obstacle_stamp_s=obstacle_stamp,
                        previous_state_age_s=state_age,previous_sensor_age_s=obstacle_age)
                    self._tick(False,cycle_started,evidence)
                    return
                raise ValueError('INPUT_AGED_DURING_EXECUTION_RECHECK')
            msg.header.stamp=done;msg.obstacle_stamp=self.objects.header.stamp
            msg.route_header=source.route_header;msg.map_id=source.map_id;msg.poses=source.poses[begin:begin+len(path['xy'])]
            msg.valid=True;msg.blocked=False;msg.terminal=source.terminal if prefix_limit is None else False
            msg.target_speed_mps=min(source.target_speed_mps,route_speed_limit(path['xy'],self.speed,msg.terminal,
                deceleration=self.prefix_braking[1],front_buffer=self.cfg.front,fixed_cruise_speed=self.cfg.fixed_cruise_speed)/3.6)
            if curve_preview is not None:msg.target_speed_mps=min(msg.target_speed_mps,curve_preview['limit_mps'])
            if selected_preview is not None:msg.target_speed_mps=min(msg.target_speed_mps,selected_preview['limit_mps'])
            if prefix_limit is not None:msg.target_speed_mps=min(msg.target_speed_mps,prefix_limit)
            if nominal is not None:
                before=msg.target_speed_mps
                msg.target_speed_mps=min(before,nominal['target_speed_mps'])
                status['nominal_guard']=dict(nominal,before_mps=before,target_mps=msg.target_speed_mps)
                if msg.target_speed_mps<=1e-6:raise ValueError('NOMINAL_SPEED_NO_BRAKING_SPACE')
            moving=self.moving_speed_limit(source,geometry,pose,end)
            if moving is not None:
                before=msg.target_speed_mps
                msg.target_speed_mps=min(before,moving['speed_limit_mps'])
                status['moving_guard_profile']=dict(moving,before_mps=before,target_mps=msg.target_speed_mps)
                if msg.target_speed_mps<=1e-6:raise ValueError('GUARD_PROFILE_NO_BRAKING_SPACE')
            if msg.terminal and self.cfg.fixed_cruise_speed:
                msg.target_speed_mps=finite_prefix_speed_limit(path['xy'],pose,msg.target_speed_mps,
                    front=0.,reaction=0.,deceleration=self.prefix_braking[1])
                if self.smooth_terminal_stop:
                    msg.target_speed_mps=terminal_speed_limit(path['xy'],pose,msg.target_speed_mps,
                        self.prefix_braking[1],self.terminal_response_s)
            if not msg.terminal:
                msg.target_speed_mps=self.validator.finite_prefix_speed(path,pose,msg.target_speed_mps)
                if msg.target_speed_mps<=1e-6:raise ValueError('EXECUTION_PATH_WINDOW_EXHAUSTED')
            # Optional feedback gaps must not erase a previously applied
            # ceiling on the same route. All mandatory input/path gates above
            # have already passed; this only prevents a speed increase.
            if self.nominal_cap_carry_enabled:
                if nominal is not None:
                    self.last_nominal_ceiling=float(nominal['target_speed_mps'])
                elif self.nominal_guard_reason=='GUARD_FEEDBACK_UNAVAILABLE' and self.last_nominal_ceiling is not None:
                    msg.target_speed_mps=min(msg.target_speed_mps,self.last_nominal_ceiling)
                    status['nominal_cap_carry_mps']=self.last_nominal_ceiling
            msg.status=path_status(source.status,path)
            # Only complete world curves enter the fallback cache. A checked
            # braking prefix does not certify its obstructed parent tail.
            if prefix_limit is None and forward_evidence is None:
                if any(offer[0] is source for offer in self.alternatives):self.last_validated_band=self.active_band
                elif self.last_validated is None or self.last_validated[0] is not source:self.last_validated_band=-1
                self.active_index=next((offer[3] for offer in self.alternatives if offer[0] is source),
                    self.last_validated_index if self.last_validated is not None and self.last_validated[0] is source else -1)
                self.last_validated_index=self.active_index
                self.validated_candidate=source
                self.last_validated=(source,geometry,received)
                if handoff is not None:
                    self.candidate,self.geometry,self.candidate_rx=source,geometry,received
            if moving is not None and self.moving_guard_identity is not None and not moving.get('pending_profile'):
                self.last_moving_output=(self.moving_guard_identity,float(msg.target_speed_mps))
            elif moving is None and self.moving_guard_profile_enabled:self.last_moving_output=None
            status.update(active_path_valid=True,reason='VALIDATED_COLLISION_BRAKING_PREFIX' if prefix_limit is not None else 'FRESH_PATH_VALIDATED',sensor_age_s=end-stamp_seconds(self.objects.header.stamp),
                          source_generation_stamp_s=stamp_seconds(source.header.stamp),retained_pending_candidate=pending,
                          retained_while_replanning=discarded_pending or pending or held or transient_search_failure(self.search_status) or candidate_search_failure(self.search_status))
        except ValueError as error:
            if retry_allowed and not initial_inputs_validated:
                try:
                    evidence=self.refresh_initial_stale_inputs(str(error))
                    if evidence is not None:
                        self._tick(False,cycle_started,evidence)
                        return
                except ValueError as refresh_error:error=refresh_error
            msg.valid=False;msg.blocked=True;msg.status='BLOCKED: '+str(error);status['reason']=str(error)
            if self.hard_stop=='FINISHED':msg.valid=True;msg.terminal=True;msg.status='FINISHED'
        self.output.publish(msg)
        status['active_candidate_index']=self.active_index if msg.valid and not msg.blocked else None
        status['candidate_handoff_enabled']=self.candidate_handoff_enabled
        path=RosPath();path.header=msg.header;path.poses=msg.poses;self.path_pub.publish(path)
        status['moving_guard_profile_reason']=self.moving_guard_profile_reason
        status['nominal_guard_reason']=self.nominal_guard_reason
        status['nominal_guard_feedback']=self.nominal_guard_feedback_audit
        status['offroad_comfort_filter']=self.offroad_comfort_audit
        road_stats=getattr(getattr(self.validator,'road',None),'cache_statistics',None)
        if road_stats is not None:status['road_geometry_cache']=road_stats
        status['processing_ms']=(time.monotonic()-cycle_started)*1000.
        self.status_pub.publish(String(data=json.dumps(status,allow_nan=False)))


def main(args=None):run(LocalPathExecutor,args,threads=2)
