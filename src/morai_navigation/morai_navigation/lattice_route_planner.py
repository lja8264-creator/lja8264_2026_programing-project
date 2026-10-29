"""Global-referenced lattice display and one executable LocalPlan for the tracker.

No steering/UDP publisher. The existing Pure Pursuit and independent bridge are
the only command path. Full-body checks deliberately differ from manual colors.
"""
import json,math,time,hashlib
from copy import deepcopy
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import LocalPlan,TrackedObstacles
from tf2_ros import TransformException
from morai_common.occupancy import decode_occupancy,stamp_seconds
from morai_common.safety import VehicleEnvelope
from .common import parameter,fresh_state,run
from .lattice_inspector import LatticeInspector
from .lattice_road import LatticeRoad
from .local_route_core import LocalRouteSelector
from .planning_occupancy import occupancy_message
from .latest_inputs import LatestInputs
from .turn_connector import TurnSettings
from .maneuver_connector import ManeuverSettings
from .guard_speed_preview import GuardPreviewSettings,guard_speed_preview
from .pursuit_geometry import PurePursuitSettings
from .plan_contract import path_status
from .global_curve_seed import make_context,load_seed,save_seed,contexts_match
from .speed_profile import route_speed_limit


def telemetry_repositioned(previous,current,configured_speed_mps):
    """Compare telemetry, not a slow planning snapshot, across braking/queueing.

    A car can travel at the previous speed before the newest sample reports a
    stop. Sensor timestamps bound that travel even if callbacks are delayed or
    coalesced. Invalid states and map changes have their own stop/reset policy.
    """
    if previous is None or previous.status!=previous.VALID or current.status!=current.VALID:return False
    if previous.map_id!=current.map_id or previous.header.frame_id!=current.header.frame_id:return False
    dt=stamp_seconds(current.header.stamp)-stamp_seconds(previous.header.stamp)
    if dt<=0:return False
    values=(previous.pose.position.x,previous.pose.position.y,current.pose.position.x,current.pose.position.y,
            previous.twist.linear.x,current.twist.linear.x,configured_speed_mps)
    if not all(math.isfinite(v) for v in values):return False
    bound=max(abs(previous.twist.linear.x),abs(current.twist.linear.x),configured_speed_mps)*dt+1.
    return math.hypot(current.pose.position.x-previous.pose.position.x,current.pose.position.y-previous.pose.position.y)>max(2.,bound)


class LatticeRoutePlanner(LatticeInspector):
    def __init__(self):
        super().__init__(input_mailbox=LatestInputs())
        self.advisory_only=False;self.selector=None;self.telemetry_state=None
        self.cfg.cruise_mps=parameter(self,'max_speed_kmh',30.)/3.6
        self.allow_adjacent=parameter(self,'allow_lane_changes',True)
        self.maneuver_speed=parameter(self,'maneuver_speed_kmh',10.)
        self.turn_settings=TurnSettings(**{k:parameter(self,'turn_'+k,v) for k,v in TurnSettings().__dict__.items()})
        self.turn_executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='mgeo_turn_fit') if parameter(self,'turn_async_enabled',True) else None
        self.maneuver_settings=ManeuverSettings(**{k:parameter(self,'return_'+k,v) for k,v in ManeuverSettings().__dict__.items()})
        self.guard_preview_enabled=parameter(self,'guard_preview_enabled',True)
        self.guard_preview_maneuvers_only=parameter(self,'guard_preview_maneuvers_only',False)
        self.guard_preview_sensor_age_reserve=parameter(self,'guard_preview_sensor_age_reserve_s',0.)
        if (not math.isfinite(self.guard_preview_sensor_age_reserve)
                or not 0<=self.guard_preview_sensor_age_reserve<=self.obstacle_timeout):
            raise ValueError('Preview sensor age reserve must fit the sensor freshness limit')
        self.guard_preview_settings=GuardPreviewSettings(
            reaction_s=parameter(self,'safety_reaction_s',.35),deceleration_mps2=parameter(self,'safety_deceleration_mps2',2.),
            clearance_m=parameter(self,'safety_clearance_m',1.5),max_samples=parameter(self,'guard_preview_max_samples',6),
            near_samples_m=(tuple(parameter(self,'guard_preview_near_samples_m',[0.5,3.0]))
                if parameter(self,'guard_preview_near_samples_enabled',False) else ()),
            controller_rollout=parameter(self,'guard_preview_controller_rollout',False))
        self.guard_preview_settings.validate()
        self.tracking_curvature_speed_profile=parameter(self,'tracking_curvature_speed_profile',False)
        self.tracking_lateral_acceleration=parameter(self,'tracking_lateral_acceleration_mps2',1.5)
        if not math.isfinite(self.tracking_lateral_acceleration) or self.tracking_lateral_acceleration<=0:
            raise ValueError('Invalid tracking lateral acceleration policy')
        self.pursuit_settings=PurePursuitSettings(wheelbase=self.cfg.wheelbase,max_steer_rad=math.radians(self.cfg.max_steer_deg),
            sign=1.,command_limit=self.cfg.steering_command_limit,
            curvature_lookahead=parameter(self,'guard_pursuit_curvature_lookahead',False),
            turn_preview_angle=parameter(self,'guard_pursuit_turn_preview_angle',.5),
            minimum_lookahead=parameter(self,'guard_pursuit_minimum_lookahead_m',1.2),
            acceleration_mps2=parameter(self,'guard_pursuit_acceleration_mps2',1.),
            steering_rate_per_second=parameter(self,'guard_pursuit_steering_rate_per_second',.7)) if parameter(self,'guard_controller_preview',False) else None
        self.guard_envelope=VehicleEnvelope(**{k:getattr(self.cfg,k) for k in
            ('front','rear','half_width','wheelbase','max_steer_deg','steering_command_limit','continuous_polygon_sweep')})
        self.guard_feedback=None;self.guard_feedback_rx=0.
        self.create_subscription(String,'/safety/status',self.on_guard_feedback,1,callback_group=self.input_group)
        self.output=self.create_publisher(LocalPlan,'/planning/local_plan',1)
        self.active_pub=self.create_publisher(RosPath,'/planning/local_path',1)
        self.control_occupancy=self.create_publisher(TrackedObstacles,'/planning/control_obstacles',1)
        self.selection_pub=self.create_publisher(String,'/planning/selection_status',1)
        self.selection_log_period=parameter(self,'selection_log_period_s',2.)
        if not math.isfinite(self.selection_log_period) or self.selection_log_period<=0:
            raise ValueError('Invalid selection log period')
        self.selection_last_log=0.;self.selection_previous_path='NONE'
        seed_path=parameter(self,'global_curve_seed_path','')
        self.global_seed_path=Path(seed_path).expanduser() if seed_path else None
        self.global_seed_write_period=parameter(self,'global_curve_seed_write_period_s',1.)
        if not math.isfinite(self.global_seed_write_period) or self.global_seed_write_period<=0:
            raise ValueError('Invalid global geometry seed write period')
        self.global_seed_map_digest=(hashlib.sha256(json.dumps(self.map_rows,sort_keys=True,
            separators=(',',':'),allow_nan=False).encode()).hexdigest() if self.global_seed_path is not None else None)
        self.global_seed_context=None;self.global_seed_status='DISABLED' if self.global_seed_path is None else 'WAIT_ROUTE'
        self.global_seed_last_save=0.
        self.global_seed_writer=None;self.global_seed_save=None
        self.get_logger().info('Executable global/local route planning: command output is ONLY path_tracker -> command bridge')

    def on_guard_feedback(self,msg):
        try:
            feedback=json.loads(msg.data)
            if not isinstance(feedback,dict):raise ValueError('Invalid guard feedback')
            self.guard_feedback=feedback;self.guard_feedback_rx=time.monotonic()
        except (ValueError,TypeError):self.guard_feedback=None

    def measured_guard_curvature(self,now,map_id):
        feedback=self.guard_feedback
        # The guardian deliberately substitutes zero below 0.5m/s; that value
        # is not an observed curvature error to carry into future turns.
        if (self.state is None or abs(self.state.twist.linear.x)<=.5 or feedback is None
                or time.monotonic()-self.guard_feedback_rx>self.state_timeout):return None
        stamp=feedback.get('stamp_s');state_stamp=feedback.get('state_stamp_s');k=feedback.get('measured_curvature')
        values=(stamp,state_stamp,k)
        if (feedback.get('input_valid') is not True or type(feedback.get('map_id')) is not int or feedback.get('map_id')!=map_id
                or not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in values)
                or not 0<=now-stamp<=self.state_timeout or not 0<=now-state_stamp<=self.state_timeout):return None
        return float(k)

    def commanded_guard_curvature(self,now,map_id):
        feedback=self.guard_feedback
        if (feedback is None or time.monotonic()-self.guard_feedback_rx>self.state_timeout
                or feedback.get('input_valid') is not True or type(feedback.get('map_id')) is not int or feedback.get('map_id')!=map_id
                or type(feedback.get('sent_map_id')) is not int or feedback.get('sent_map_id')!=map_id):return None
        values=[feedback.get(k) for k in ('stamp_s','state_stamp_s','sent_curvature','sent_stamp_s')]
        if (not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in values)
                or not 0<=now-values[0]<=self.state_timeout or not 0<=now-values[1]<=self.state_timeout
                or not 0<values[3]<=now):return None
        return float(values[2])

    def on_state(self,msg):
        now=self.get_clock().now().nanoseconds/1e9
        previous=self.state
        if (previous is not None and previous.status==previous.VALID and stamp_seconds(previous.header.stamp)<=now+self.state_timeout
                and msg.map_id==previous.map_id and msg.header.frame_id==previous.header.frame_id
                and stamp_seconds(msg.header.stamp)<stamp_seconds(previous.header.stamp)):
            return  # A delayed packet must not roll the frozen planning state back.
        if telemetry_repositioned(self.telemetry_state,msg,self.cfg.cruise_mps):
            if self.selector is not None and self.selector.turn_job is not None:self.selector.turn_job.close()
            self.selector=None;self.route=None;self.reference=None;self.route_error='REPOSITIONED: request a new destination'
            self.get_logger().warning(self.route_error)
        if (msg.status==msg.VALID and stamp_seconds(msg.header.stamp)<=now+self.state_timeout
                and (self.telemetry_state is None or stamp_seconds(self.telemetry_state.header.stamp)>now+self.state_timeout
                     or stamp_seconds(msg.header.stamp)>stamp_seconds(self.telemetry_state.header.stamp))):
            self.telemetry_state=msg
        super().on_state(msg)

    def on_route(self,msg):
        previous_seed=None
        if (self.global_seed_path is not None and self.selector is not None
                and self.selector.mode=='FOLLOW_GLOBAL' and self.selector.active is not None
                and self.selector.active.get('global_follow') and self.global_seed_context is not None):
            previous_seed=dict(context=self.global_seed_context,xy=self.selector.active['xy'].copy(),
                               yaw=self.selector.active['yaw'].copy())
        if self.selector is not None and self.selector.turn_job is not None:self.selector.turn_job.close()
        super().on_route(msg);self.selector=None
        self.selection_previous_path='NONE'
        self.global_seed_context=None
        if self.reference is not None:
            try:
                road=LatticeRoad(self.map_rows,self.route_links,self.allow_adjacent)
                self.selector=LocalRouteSelector(self.reference,road,self.cfg,self.maneuver_speed,self.turn_settings,self.maneuver_settings,
                    self.turn_executor,(self.guard_preview_settings.reaction_s+self.obstacle_timeout,self.guard_preview_settings.deceleration_mps2),
                    fixed_cruise_speed=self.cfg.fixed_cruise_speed,enable_global_geometry_seed=self.global_seed_path is not None)
            except (ValueError,KeyError) as error:self.route_error='Road geometry: '+str(error)
            if self.selector is not None and self.global_seed_path is not None:
                try:
                    self.global_seed_context=make_context(self.frame,int(msg.map_id),self.global_seed_map_digest,
                        self.reference,route_links=list(msg.link_ids))
                    if previous_seed is not None and contexts_match(previous_seed['context'],self.global_seed_context):
                        seed=previous_seed;self.global_seed_status='MEMORY_GEOMETRY_ONLY'
                    else:seed,self.global_seed_status=load_seed(self.global_seed_path,self.global_seed_context)
                    if seed is not None:self.selector.set_global_geometry_seed(seed,self.global_seed_context)
                except (ValueError,TypeError,KeyError,OSError) as error:
                    self.global_seed_status='SEED_IGNORED: '+str(error)

    def save_global_geometry_seed(self,execution,msg):
        """Save only timeless geometry, after the checked path was published.

        A cache write never grants driving permission or releases a stop. On
        reuse, the new route and newest inputs must independently validate it.
        """
        if self.global_seed_save is not None and self.global_seed_save.done():
            try:
                self.global_seed_save.result()
                self.global_seed_status='GLOBAL_GEOMETRY_SAVED_WITHOUT_SENSOR_DATA'
            except (OSError,ValueError,TypeError,KeyError) as error:
                reason='SEED_SAVE_FAILED: '+str(error)
                if self.global_seed_status!=reason:self.get_logger().warning(reason)
                self.global_seed_status=reason
            self.global_seed_save=None
        if (self.global_seed_path is None or self.global_seed_context is None or self.global_seed_save is not None
                or not msg.valid or msg.blocked or execution['state']!='FOLLOW_GLOBAL'
                or execution['path'] is None or not execution['path'].get('global_follow')
                or time.monotonic()-self.global_seed_last_save<self.global_seed_write_period):return
        self.global_seed_last_save=time.monotonic()
        if self.global_seed_writer is None:
            self.global_seed_writer=ThreadPoolExecutor(max_workers=1,thread_name_prefix='global_geometry_cache')
        geometry=dict(xy=execution['path']['xy'].copy(),yaw=execution['path']['yaw'].copy())
        self.global_seed_save=self.global_seed_writer.submit(save_seed,self.global_seed_path,geometry,deepcopy(self.global_seed_context))
        self.global_seed_status='GLOBAL_GEOMETRY_SAVE_PENDING'

    def apply_tracking_speed_profile(self,execution):
        # Fixed cruise keeps the conservative Stage1 motion forecasts. The
        # executable speed may still anticipate bends using the existing
        # distance-based policy, independently of advisory candidate colors.
        if not self.tracking_curvature_speed_profile or execution['path'] is None:return None
        before=execution['speed_mps']
        cap=route_speed_limit(execution['path']['xy'],self.cfg.cruise_mps*3.6,
            execution['terminal'],deceleration=self.guard_preview_settings.deceleration_mps2,
            lateral_acceleration=self.tracking_lateral_acceleration,front_buffer=self.cfg.front,
            fixed_cruise_speed=False)/3.6
        execution['speed_mps']=min(before,cap)
        return dict(enabled=True,source='EXISTING_DISTANCE_BASED_CURVATURE_PROFILE',
            before_mps=before,limit_mps=cap,target_mps=execution['speed_mps'],
            lateral_acceleration_mps2=self.tracking_lateral_acceleration,
            deceleration_mps2=self.guard_preview_settings.deceleration_mps2)

    def revalidate_after_preview(self,execution,planned_route):
        """Authorize the same world curve using inputs received during preview.

        This never repeats path selection or preview. The preview remains an
        advisory cap on its original snapshot; fresh full checks and the live
        guardian authorize the current scene independently.
        """
        self.drain_inputs()
        if self.route is not planned_route or self.selector is None:
            raise ValueError('ROUTE_CHANGED_DURING_CALCULATION')
        now=self.get_clock().now().nanoseconds/1e9
        pose=np.array(fresh_state(self,self.state,self.state_rx,self.frame,self.state_timeout))
        if self.state.map_id!=self.route.map_id:raise ValueError('VEHICLE_MAP_CHANGED_DURING_PREVIEW')
        objects,source,_=self.obstacle_snapshot(now)
        z=self.state.pose.position.z
        objects=[o for o in objects if o['center'][2]-o['size'][2]/2<=z+self.max_height and o['center'][2]+o['size'][2]/2>=z+self.min_height]
        occupancy=occupancy_message(objects,self.effective_obstacle_stamp,self.frame,self.state.map_id,now)
        checked,_=decode_occupancy(occupancy,now,self.frame,self.state.map_id,self.obstacle_timeout)
        path=execution['path'];i=int(np.argmin(np.linalg.norm(path['xy']-pose[:2],axis=1)))
        path=dict(path,xy=path['xy'][max(0,i-1):],yaw=path['yaw'][max(0,i-1):])
        valid,why=self.selector.validate(path,pose,checked)
        if not valid:raise ValueError('POST_PREVIEW_RECHECK: '+why)
        execution['path']=path
        if path.get('window_limited'):
            execution['speed_mps']=self.selector.finite_prefix_speed(path,pose,execution['speed_mps'])
            if execution['speed_mps']<=1e-6:raise ValueError('FINITE_PATH_BRAKING_LIMIT')
        return occupancy,source

    def publish(self,result,stamp,objects,road_check,error=None):
        execution_started=time.monotonic()
        planned_route=self.route
        # Preserve stage1 classification before the execution adapter replaces
        # a selected display slot with its independently checked world curve.
        advisory=[dict(index=p['index'],state=p['state'],
            blocking_obstacle_ids=list(p['blocking_obstacle_ids'])) for p in result.get('paths',[])] if result is not None else []
        if result is not None:result['advisory_candidates']=advisory
        msg=LocalPlan();msg.header.frame_id=self.frame;msg.header.stamp=stamp
        if self.route is not None:msg.route_header=self.route.header;msg.map_id=self.route.map_id
        if self.effective_obstacle_stamp is not None:msg.obstacle_stamp=self.effective_obstacle_stamp
        execution=dict(path=None,state='STOPPED',reason=error or 'WAIT_VALID_GLOBAL_PATH',speed_mps=0.,terminal=False)
        occupancy=TrackedObstacles();occupancy.header=msg.header;occupancy.map_id=self.state.map_id if self.state else -1
        finished=False;active=RosPath();active.header=msg.header
        try:
            self.drain_inputs()
            if self.route is not planned_route:raise ValueError('ROUTE_CHANGED_DURING_CALCULATION')
            now=self.get_clock().now().nanoseconds/1e9
            pose=np.array(fresh_state(self,self.state,self.state_rx,self.frame,self.state_timeout))
            # Classification may have aged during Stage1 geometry work even
            # though new observations arrived in the mailbox. Keep its color
            # evidence frozen; choose/authorize the executable curve on the
            # freshly drained scene rather than rejecting the old snapshot
            # before the existing latest-input checks can run.
            selection_objects,selection_source,_=self.obstacle_snapshot(now)
            z=self.state.pose.position.z
            selection_objects=[o for o in selection_objects if o['center'][2]-o['size'][2]/2<=z+self.max_height and o['center'][2]+o['size'][2]/2>=z+self.min_height]
            occupancy=occupancy_message(selection_objects,self.effective_obstacle_stamp,self.frame,self.state.map_id,now)
            checked,key=decode_occupancy(occupancy,now,self.frame,self.state.map_id,self.obstacle_timeout)
            # Keep original sensor IDs in planning/debug, even though transport
            # IDs are unique indices for the guardian's serialization contract.
            for decoded,original in zip(checked,selection_objects):decoded['id']=original.get('id',decoded['id'])
            if self.route is None or self.selector is None or self.route.map_id!=self.state.map_id:raise ValueError(self.route_error or 'WAIT_VALID_GLOBAL_PATH')
            if np.linalg.norm(self.selector.reference[-1]-pose[:2])<.65:
                finished=True;execution.update(state='FINISHED',reason='Destination reached',terminal=True)
            elif result is None or not result.get('input_valid') or result['reference']['source']!='GLOBAL_PATH':raise ValueError(error or 'VALID_GLOBAL_REFERENCE_REQUIRED')
            else:
                selection_state_stamp=stamp_seconds(self.state.header.stamp)
                selection_obstacle_stamp=stamp_seconds(self.effective_obstacle_stamp)
                result['selection_input_source']=selection_source
                execution=self.selector.update(result,pose,checked,now,key)
                if result.get('global_path_safety') is not None:
                    result['global_path_safety'].update(input_state_stamp_s=selection_state_stamp,
                        input_obstacle_stamp_s=selection_obstacle_stamp,evaluated_at_s=now)
            # The slow search used a frozen snapshot. Only execute after a
            # complete full-body/road/entry check against the newest inputs.
            self.drain_inputs()
            if self.route is not planned_route or self.selector is None:raise ValueError('ROUTE_CHANGED_DURING_CALCULATION')
            done=self.get_clock().now().to_msg();now=stamp_seconds(done)
            latest_pose=np.array(fresh_state(self,self.state,self.state_rx,self.frame,self.state_timeout))
            latest_objects,latest_source,_=self.obstacle_snapshot(now)
            z=self.state.pose.position.z
            latest_objects=[o for o in latest_objects if o['center'][2]-o['size'][2]/2<=z+self.max_height and o['center'][2]+o['size'][2]/2>=z+self.min_height]
            occupancy=occupancy_message(latest_objects,self.effective_obstacle_stamp,self.frame,self.state.map_id,now)
            checked,_=decode_occupancy(occupancy,now,self.frame,self.state.map_id,self.obstacle_timeout)
            if execution['path'] is not None:
                p=execution['path'];i=int(np.argmin(np.linalg.norm(p['xy']-latest_pose[:2],axis=1)))
                p=dict(p,xy=p['xy'][max(0,i-1):],yaw=p['yaw'][max(0,i-1):])
                valid,why=self.selector.validate(p,latest_pose,checked)
                if not valid:raise ValueError('LATEST_INPUT_RECHECK: '+why)
                execution['path']=p
                if p.get('window_limited'):
                    execution['speed_mps']=self.selector.finite_prefix_speed(p,latest_pose,execution['speed_mps'])
                    if execution['speed_mps']<=1e-6:raise ValueError('FINITE_PATH_BRAKING_LIMIT')
                profile=self.apply_tracking_speed_profile(execution)
                if result is not None and profile is not None:result['tracking_speed_profile']=profile
                if self.guard_preview_enabled and (not self.guard_preview_maneuvers_only or execution['state'] in ('FOLLOW_LOCAL','RETURN_GLOBAL')):
                    preview_now=self.get_clock().now().nanoseconds/1e9
                    preview_state_stamp=stamp_seconds(self.state.header.stamp)
                    preview_obstacle_stamp=stamp_seconds(self.effective_obstacle_stamp)
                    input_sensor_age=preview_now-preview_obstacle_stamp
                    modeled_sensor_age=max(input_sensor_age,self.guard_preview_sensor_age_reserve)
                    preview=guard_speed_preview(p['xy'],p['yaw'],latest_pose,checked,self.guard_envelope,
                        execution['speed_mps'],modeled_sensor_age,self.guard_preview_settings,
                        measured_curvature=self.measured_guard_curvature(preview_now,self.state.map_id),
                        pursuit_settings=self.pursuit_settings,
                        commanded_curvature=self.commanded_guard_curvature(preview_now,self.state.map_id) if self.pursuit_settings is not None else None)
                    execution['speed_mps']=min(execution['speed_mps'],preview['speed_limit_mps'])
                    preview.update(input_state_stamp_s=preview_state_stamp,input_obstacle_stamp_s=preview_obstacle_stamp,
                                   input_evaluated_at_s=preview_now,input_sensor_age_s=input_sensor_age,
                                   modeled_sensor_age_s=modeled_sensor_age,sensor_age_reserve_s=self.guard_preview_sensor_age_reserve)
                    if result is not None:result['guard_speed_preview']=preview
                    occupancy,latest_source=self.revalidate_after_preview(execution,planned_route)
                    p=execution['path']
                    latest_profile=self.apply_tracking_speed_profile(execution)
                    if result is not None and latest_profile is not None:result['tracking_speed_profile_rechecked']=latest_profile
                    preview.update(revalidated_state_stamp_s=stamp_seconds(self.state.header.stamp),
                                   revalidated_obstacle_stamp_s=stamp_seconds(self.effective_obstacle_stamp))
                    if result is not None:result['guard_preview_revalidated_latest_inputs']=True
                    if execution['speed_mps']<=1e-6:raise ValueError('GUARD_PREVIEW_NO_BRAKING_SPACE')
                if result is not None:
                    index=result.get('selected_index')
                    if isinstance(index,int) and 0<=index<len(result['paths']):
                        result['paths'][index].update(xy=p['xy'],yaw=p['yaw'])
            msg.obstacle_stamp=self.effective_obstacle_stamp
            if result is not None:
                result['execution_obstacle_source']=latest_source
                result['execution_revalidated_latest_inputs']=True
            done=self.get_clock().now().to_msg()
            if stamp_seconds(done)-stamp_seconds(self.state.header.stamp)>self.state_timeout or stamp_seconds(done)-stamp_seconds(self.effective_obstacle_stamp)>self.obstacle_timeout:
                raise ValueError('INPUT_AGED_DURING_EXECUTION_CHECK')
            stamp=done;msg.header.stamp=done;active.header=msg.header
            msg.valid=True;msg.blocked=execution['path'] is None;msg.terminal=bool(execution['terminal']);msg.target_speed_mps=float(execution['speed_mps'])
            if execution['path'] is not None:
                p=execution['path'];active=self.path_message(p['xy'],p['yaw'],stamp);msg.poses=active.poses
        except (ValueError,TransformException) as failure:
            finished=False
            # Rejected-proposal occupancy barriers need the original stamp
            # actually used by the failed latest-input check, not its earlier
            # classification snapshot. No observation is made fresher here.
            if self.effective_obstacle_stamp is not None:msg.obstacle_stamp=self.effective_obstacle_stamp
            execution.update(path=None,state='STOPPED',reason=str(failure),speed_mps=0.);msg.valid=False;msg.blocked=True
        msg.status='FINISHED' if finished else ('BLOCKED: '+execution['reason'] if msg.blocked else path_status(execution['state'],execution['path']))
        if not occupancy.valid:occupancy.status=execution['reason']
        self.control_occupancy.publish(occupancy)
        tracking={'FOLLOW_GLOBAL':'GLOBAL','FOLLOW_LOCAL':'LOCAL','RETURN_GLOBAL':'RETURN'}.get(execution['state'],'NONE')
        previous=self.selection_previous_path
        trace=dict(source_node=self.get_name(),source_executable='lattice_route_planner',
            tracking_curvature_speed_profile=self.tracking_curvature_speed_profile,
            tracking_path=tracking,execution_state=execution['state'],selection_reason=execution['reason'],
            global_path_safety=result.get('global_path_safety') if result is not None else None,
            advisory_candidates=advisory,advisory_red_count=sum(p['state']=='RED' for p in advisory),
            advisory_blue_count=sum(p['state']=='BLUE' for p in advisory),selected_index=result.get('selected_index') if result is not None else None,
            selected_executable_blue_count=sum(p['state']=='BLUE' and p.get('execution_valid') is True
                for p in result.get('paths',[])) if result is not None and msg.valid and not msg.blocked else 0,
            planner_stop_requested=bool(msg.blocked or finished),
            planner_stop_source='lattice_route_planner' if msg.blocked or finished else None,
            target_speed_mps=float(msg.target_speed_mps),active_path_valid=bool(msg.valid and not msg.blocked),
            selection_transition=bool(tracking!='NONE' and tracking!=previous),previous_tracking_path=previous,
            state_stamp_s=stamp_seconds(self.state.header.stamp) if self.state is not None else None,
            obstacle_stamp_s=stamp_seconds(msg.obstacle_stamp),published_at_s=stamp_seconds(msg.header.stamp),
            global_geometry_cache_status=self.global_seed_status,
            fsm_stop_input=None,fsm_connection='No traffic-light/stop-line FSM input in this follow stack; manual stop and safety authority are preserved')
        if tracking!='NONE':self.selection_previous_path=tracking
        self.selection_pub.publish(String(data=json.dumps(trace,allow_nan=False)))
        if time.monotonic()-self.selection_last_log>=self.selection_log_period:
            self.get_logger().info('STAGE2_SELECTION '+json.dumps(trace,allow_nan=False))
            self.selection_last_log=time.monotonic()
        if result is not None:
            result['stage2_selection']=trace
            result['execution_processing_ms']=(time.monotonic()-execution_started)*1000.
            result['total_processing_ms']=result.get('processing_ms',0.)+result['execution_processing_ms']
            result['execution_obstacle_age_s']=stamp_seconds(self.get_clock().now().to_msg())-stamp_seconds(self.effective_obstacle_stamp) if self.effective_obstacle_stamp is not None else None
            result['execution_state']=execution['state'];result['execution_reason']=execution['reason'];result['execution_blocked']=msg.blocked
            result['execution_target_speed_mps']=msg.target_speed_mps
            if msg.blocked:
                result['selected_index']=None;result['safe_path_exists']=False
                for p in result['paths']:p['state']='RED' if p['obstacle_blocked'] else 'YELLOW'
                result['status']='FINISHED' if finished else ('NO_SAFE_PATH' if result['paths'] and all(p['obstacle_blocked'] for p in result['paths']) else 'EXECUTION_BLOCKED')
        # Do not hold a checked control path behind RViz marker construction.
        self.output.publish(msg);self.active_pub.publish(active)
        self.save_global_geometry_seed(execution,msg)
        super().publish(result,stamp,objects,road_check,error)
        if result is not None:self.previous=result['selected_index']

    def destroy_node(self):
        if self.selector is not None and self.selector.turn_job is not None:self.selector.turn_job.close()
        if self.turn_executor is not None:self.turn_executor.shutdown(wait=False,cancel_futures=True)
        if self.global_seed_writer is not None:self.global_seed_writer.shutdown(wait=False,cancel_futures=True)
        return super().destroy_node()


def main(args=None):run(LatticeRoutePlanner,args,threads=2)
