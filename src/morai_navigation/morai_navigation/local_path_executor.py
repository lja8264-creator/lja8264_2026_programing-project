"""Fast, independently validated execution of a bounded world-frame local path.

Slow planner data errors do not invalidate a still-safe trajectory. This node
never reuses stale sensor data: each outgoing plan gets full geometry, road and
motion collision checks on fresh state/occupancy. No vehicle command publisher.
"""
import json,math,time
from pathlib import Path
import numpy as np
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath
from vehicle_state_interface_msgs.msg import CmdAndPoseVel,RoutePlan,LocalPlan,TrackedObstacles
from morai_common.occupancy import stamp_seconds,decode_occupancy
from .common import parameter,fresh_state,run
from .lattice_inspection import InspectionConfig
from .lattice_road import LatticeRoad
from .local_route_core import LocalRouteSelector
from .speed_profile import route_speed_limit,finite_prefix_speed_limit
from .plan_contract import global_reference
from .latest_inputs import LatestInputs


def transient_search_failure(status):
    reason=status.removeprefix('BLOCKED: ')
    return reason in ('OBSTACLE_INPUT_UNAVAILABLE','INPUT_AGED_DURING_EXECUTION_CHECK',
                      'Vehicle state stale','Canonical obstacle input stale','Raw obstacle input stale',
                      'Tracked obstacle input missing/stale','Vehicle state missing or invalid')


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
           'CURRENT_BODY_OCCUPIED','FULL_BODY_COLLISION','MAPPED_ROAD_UNAVAILABLE',
           'OUTSIDE_MAPPED_ROAD','CURRENT_BODY_OUTSIDE_ROAD'}
    return reason.startswith(prefix) and set(reason[len(prefix):].split(','))<=known


class LocalPathExecutor(Node):
    def __init__(self):
        super().__init__('local_path_executor')
        self.frame=parameter(self,'frame_id','mgeo_local')
        self.period=parameter(self,'update_period_s',.05)
        self.candidate_timeout=parameter(self,'candidate_timeout_s',.8)
        self.retain_validated_geometry=parameter(self,'retain_validated_geometry',False)
        if not .02<=self.period<=.2 or not self.period<self.candidate_timeout<=1.:raise ValueError('Invalid execution timing')
        self.cfg=InspectionConfig(**{k:parameter(self,k,v) for k,v in dict(front=3.5,rear=1.2,half_width=1.05,
            wheelbase=2.7,max_steer_deg=36.25,steering_command_limit=1.,margin=.25,step=.25,max_curvature=.13,continuous_polygon_sweep=True).items()})
        self.speed=parameter(self,'max_speed_kmh',30.);self.cfg.cruise_mps=self.speed/3.6;self.cfg.validate()
        self.cfg.fixed_cruise_speed=parameter(self,'fixed_cruise_speed',False)
        self.prefix_braking=(parameter(self,'safety_reaction_s',.35)+.5,parameter(self,'safety_deceleration_mps2',2.))
        folder=parameter(self,'map_path','');self.rows=json.loads((Path(folder)/'link_set.json').read_text())
        self.adjacent=parameter(self,'allow_lane_changes',True)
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
        self.create_subscription(CmdAndPoseVel,'/vehicle/state',self.queue_state,1,callback_group=self.sensor_group)
        self.create_subscription(TrackedObstacles,'/safety/current_obstacles',self.queue_objects,latest,callback_group=self.sensor_group)
        self.create_timer(self.period,self.tick)

    def on_state(self,msg):
        if self.state is not None and msg.map_id!=self.state.map_id:self.clear_candidate('VEHICLE_MAP_CHANGED')
        self.state=msg;self.state_rx=time.monotonic()
    def on_objects(self,msg):self.objects=msg;self.objects_rx=time.monotonic()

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

    def clear_candidate(self,reason):
        self.candidate=None;self.geometry=None;self.validated_candidate=None;self.hard_stop=reason
        self.last_validated=None

    def on_route(self,msg):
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
            self.validator=LocalRouteSelector(reference,LatticeRoad(self.rows,msg.link_ids,self.adjacent),self.cfg,prefix_braking=self.prefix_braking)
        except (ValueError,KeyError) as error:self.hard_stop=str(error)

    def matches_route(self,msg):
        return (self.route is not None and msg.map_id==self.route.map_id and msg.header.frame_id==self.frame
                and msg.route_header==self.route.header)

    def on_candidate(self,msg):
        if not self.matches_route(msg):return  # A delayed previous mission cannot affect this one.
        self.search_status=msg.status
        if not msg.valid or msg.blocked:
            if transient_search_failure(msg.status):return
            if candidate_search_failure(msg.status):
                rejected=stamp_seconds(msg.obstacle_stamp)
                if math.isfinite(rejected) and rejected>0:
                    self.rejected_obstacle_stamp=max(rejected,self.rejected_obstacle_stamp or rejected)
                    return
            self.clear_candidate(msg.status or 'PLANNER_BLOCKED')
            return
        try:
            if not 3<=len(msg.poses)<=1000:raise ValueError('INVALID_EXECUTION_PATH')
            if any(p.header.frame_id and p.header.frame_id!=self.frame for p in msg.poses):raise ValueError('EXECUTION_PATH_FRAME_MISMATCH')
            xy=np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses]);yaw=[]
            for p in msg.poses:
                q=p.pose.orientation;norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
                if not math.isfinite(norm) or not .99<=norm<=1.01:raise ValueError('INVALID_EXECUTION_HEADING')
                yaw.append(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            # An expired proposal cannot replace geometry already validated by
            # this executor. Its original generation time is never rewritten.
            age=self.get_clock().now().nanoseconds/1e9-stamp_seconds(msg.header.stamp)
            if (self.retain_validated_geometry and stamp_seconds(msg.header.stamp)>0 and self.last_validated is not None
                    and self.matches_route(self.last_validated[0])
                    and self.hard_stop is None and age>self.candidate_timeout):return
            self.geometry=(xy,np.unwrap(yaw));self.candidate=msg;self.candidate_rx=time.monotonic();self.hard_stop=None
            self.validated_candidate=None
        except ValueError as error:self.clear_candidate(str(error))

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
        status['validation_attempts']=1 if retry_allowed else 2
        if retry_evidence is not None:status['input_refresh_retry']=retry_evidence
        try:
            if self.hard_stop:raise ValueError(self.hard_stop)
            if self.candidate is None or self.validator is None:raise ValueError('WAIT_PLANNING_CANDIDATE')
            source=self.candidate
            if not self.matches_route(source):raise ValueError('PLANNING_ROUTE_CHANGED')
            age=now-stamp_seconds(source.header.stamp);status['candidate_age_s']=age
            expired=age>self.candidate_timeout or started-self.candidate_rx>self.candidate_timeout
            discarded_pending=False
            if (expired and age>=0 and stamp_seconds(source.header.stamp)>0 and self.retain_validated_geometry
                    and self.last_validated is not None and self.validated_candidate is self.last_validated[0]
                    and source is not self.validated_candidate and math.isfinite(source.target_speed_mps)
                    and 0<source.target_speed_mps<=self.speed/3.6+.001):
                # A successful ENTRY_MISMATCH fallback already revalidated this
                # previous curve. Discard the expired, unaccepted proposal;
                # restore its predecessor with original timestamps and evidence.
                status['discarded_pending_candidate_age_s']=age
                self.candidate,self.geometry,self.candidate_rx=self.last_validated
                source=self.candidate
                if not self.matches_route(source):raise ValueError('PLANNING_ROUTE_CHANGED')
                age=now-stamp_seconds(source.header.stamp);status['candidate_age_s']=age
                expired=age>self.candidate_timeout or started-self.candidate_rx>self.candidate_timeout
                discarded_pending=True
            held=expired and self.retain_validated_geometry and self.validated_candidate is source
            if age<0 or stamp_seconds(source.header.stamp)<=0 or expired and not held:raise ValueError('PLANNING_CANDIDATE_STALE')
            if held:status['held_generation_age_s']=age
            pose=np.array(fresh_state(self,self.state,self.state_rx,self.frame))
            if self.state.map_id!=self.route.map_id:
                self.clear_candidate('VEHICLE_MAP_CHANGED');raise ValueError('VEHICLE_MAP_CHANGED')
            if self.objects is None or started-self.objects_rx>.5:raise ValueError('EXECUTION_OBSTACLES_STALE')
            objects,_=decode_occupancy(self.objects,now,self.frame,self.route.map_id,.5)
            if self.rejected_obstacle_stamp is not None:
                status['rejected_obstacle_stamp_s']=self.rejected_obstacle_stamp
                if stamp_seconds(self.objects.header.stamp)<self.rejected_obstacle_stamp:
                    raise ValueError('WAIT_REJECTED_SEARCH_OCCUPANCY')
            xy,yaw=self.geometry
            i=int(np.argmin(np.linalg.norm(xy-pose[:2],axis=1)));begin=max(0,i-1)
            path=dict(xy=xy[begin:],yaw=yaw[begin:],global_follow=global_reference(source.status))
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
                path=dict(xy=xy[begin:],yaw=yaw[begin:],global_follow=global_reference(source.status))
                valid,why=self.validator.validate(path,pose,objects)
                pending=True;status.update(candidate_age_s=age,pending_candidate_reason='ENTRY_MISMATCH')
                if held:status['held_generation_age_s']=age
            if not valid:raise ValueError('EXECUTION_RECHECK: '+why)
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
            msg.route_header=source.route_header;msg.map_id=source.map_id;msg.poses=source.poses[begin:]
            msg.valid=True;msg.blocked=False;msg.terminal=source.terminal
            msg.target_speed_mps=min(source.target_speed_mps,route_speed_limit(path['xy'],self.speed,source.terminal,
                front_buffer=self.cfg.front,fixed_cruise_speed=self.cfg.fixed_cruise_speed)/3.6)
            if source.terminal and self.cfg.fixed_cruise_speed:
                msg.target_speed_mps=finite_prefix_speed_limit(path['xy'],pose,msg.target_speed_mps,
                    front=0.,reaction=0.,deceleration=self.prefix_braking[1])
            if not source.terminal:
                msg.target_speed_mps=self.validator.finite_prefix_speed(path,pose,msg.target_speed_mps)
                if msg.target_speed_mps<=1e-6:raise ValueError('EXECUTION_PATH_WINDOW_EXHAUSTED')
            msg.status=source.status
            self.validated_candidate=source
            self.last_validated=(source,geometry,received)
            status.update(active_path_valid=True,reason='FRESH_PATH_VALIDATED',sensor_age_s=end-stamp_seconds(self.objects.header.stamp),
                          source_generation_stamp_s=stamp_seconds(source.header.stamp),retained_pending_candidate=pending,
                          retained_while_replanning=discarded_pending or pending or held or transient_search_failure(self.search_status) or candidate_search_failure(self.search_status))
        except ValueError as error:
            msg.valid=False;msg.blocked=True;msg.status='BLOCKED: '+str(error);status['reason']=str(error)
            if self.hard_stop=='FINISHED':msg.valid=True;msg.terminal=True;msg.status='FINISHED'
        self.output.publish(msg)
        path=RosPath();path.header=msg.header;path.poses=msg.poses;self.path_pub.publish(path)
        status['processing_ms']=(time.monotonic()-cycle_started)*1000.
        self.status_pub.publish(String(data=json.dumps(status,allow_nan=False)))


def main(args=None):run(LocalPathExecutor,args,threads=2)
