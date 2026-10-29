"""MGeo route -> Pure Pursuit command; activation requires an explicit service."""
import json
import math
import time

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vehicle_state_interface_msgs.msg import CmdAndPoseVel, RoutePlan, VehicleControl, LocalPlan

from .common import fresh_state, parameter, run
from .follower_core import Follower
from .speed_profile import SpeedProfile
from .data_hold import DataHold


class PathTracker(Node):
    def __init__(self):
        super().__init__('path_tracker')
        self.frame=parameter(self,'frame_id','mgeo_local')
        self.drive_enabled=parameter(self,'drive_enabled',False)
        self.auto_start=parameter(self,'auto_start',False)
        self.lattice_enabled=parameter(self,'lattice_enabled',False)
        self.safety_enabled=parameter(self,'safety_enabled',False)
        self.safety_status=None;self.safety_rx=0.
        self.local=None;self.local_rx=0.;self.local_key=None;self.local_follower=None
        self.auto_pending_until=0.
        self.speed=parameter(self,'max_speed_kmh',30.0)
        self.fixed_speed=parameter(self,'fixed_speed',False)
        self.corner=parameter(self,'corner_speed_kmh',3.0)
        self.wheelbase=parameter(self,'wheelbase',2.7)
        self.max_steer=parameter(self,'max_steer_deg',36.25)
        self.steering_limit=parameter(self,'steering_command_limit',1.)
        self.curvature_lookahead=parameter(self,'curvature_lookahead',False)
        self.turn_preview_angle=parameter(self,'turn_preview_angle',.5)
        self.minimum_lookahead=parameter(self,'minimum_lookahead_m',1.2)
        self.steering_rate_per_second=parameter(self,'steering_rate_per_second',.7)
        if not math.isfinite(self.steering_rate_per_second) or self.steering_rate_per_second<=0:
            raise ValueError('Invalid steering rate')
        self.hold_steering_on_stop=parameter(self,'hold_steering_on_stop',False)
        self.last_emitted_steer=0.
        if not 0<self.steering_limit<=1:raise ValueError('Invalid normalized steering limit')
        if not all(math.isfinite(x) and x>0 for x in (self.speed,self.corner,self.wheelbase,self.max_steer)):
            raise ValueError('Vehicle and speed parameters must be positive and finite')
        if not self.corner<=self.speed<=40:raise ValueError('Expected corner <= max speed <=40km/h')
        self.state=None;self.rx=0.;self.route=None;self.follower=None;self.profile=None
        self.active=False;self.started=False;self.command_speed=0.;self.last=time.monotonic()
        self.reason='WAIT ROUTE';self.route_stamp=None;self.last_stop_reason='';self.data_hold=DataHold();self.obstacle_hold=DataHold()
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher=self.create_publisher(VehicleControl,'/vehicle/control_cmd',10)
        self.target_pub=self.create_publisher(PoseStamped,'/planning/lookahead',10)
        self.status_pub=self.create_publisher(String,'/navigation/controller_status',qos)
        self.create_subscription(CmdAndPoseVel,'/vehicle/state',self.on_state,10)
        self.create_subscription(RoutePlan,'/planning/route',self.on_route,qos)
        latest=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LocalPlan,'/planning/local_plan',self.on_local,latest)
        self.create_subscription(String,'/safety/status',self.on_safety,10)
        self.create_service(Trigger,'/mgeo/start',self.start)
        self.create_service(Trigger,'/mgeo/stop',self.stop)
        self.create_service(Trigger,'/mgeo/status',self.status_service)
        self.create_timer(.05,self.tick)

    def on_state(self,msg):
        self.state=msg;self.rx=time.monotonic()

    def make_follower(self):
        xy=np.array([[p.pose.position.x,p.pose.position.y] for p in self.route.poses],float)
        data=np.column_stack([xy,np.zeros(len(xy)),np.full(len(xy),self.route.map_id)])
        # The bridge applies the simulator steering sign; tracker stays in ROS SI convention.
        self.follower=Follower(data,self.speed,self.wheelbase,self.max_steer,sign=1,command_limit=self.steering_limit,
            steering_rate_per_second=self.steering_rate_per_second)
        self.profile=SpeedProfile(xy,self.speed,self.corner,deceleration=.5)

    def on_route(self,msg):
        self.data_hold.cancel();self.obstacle_hold.cancel()
        self.active=False;self.started=False;self.command_speed=0.;self.follower=None
        self.route=None;self.local=None;self.local_follower=None;self.local_key=None;self.auto_pending_until=0.
        self.route_stamp=[msg.header.stamp.sec,msg.header.stamp.nanosec]
        try:
            if not msg.poses:
                self.reason='WAIT ROUTE';return
            if msg.header.frame_id!=self.frame or msg.map_id<0:
                raise ValueError('Route frame or map identifier invalid')
            xy=np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses],float)
            if len(xy)<5 or not np.isfinite(xy).all():raise ValueError('Invalid route points')
            distance=np.linalg.norm(np.diff(xy,axis=0),axis=1)
            if np.any(distance<1e-5) or distance.max()>3 or distance.sum()<2:
                raise ValueError('Route has duplicate/disconnected points or is too short')
            self.route=msg;self.make_follower();self.reason='READY: preview, manual start required'
            if self.auto_start and self.drive_enabled:
                try:
                    age=self.get_clock().now().nanoseconds/1e9-(msg.header.stamp.sec+msg.header.stamp.nanosec/1e9)
                    if not 0<=age<=1.:raise ValueError('Automatic start requires a newly generated route (<=1s)')
                    if self.lattice_enabled:self.auto_pending_until=time.monotonic()+5.-age
                    self.activate();self.auto_pending_until=0.
                except ValueError as error:
                    self.reason='READY: auto start blocked: '+str(error)
        except ValueError as error:
            self.route=None;self.reason=str(error)

    def on_local(self,msg):
        if self.local is not None:
            old=self.local.header.stamp;new=msg.header.stamp
            if (new.sec,new.nanosec)<(old.sec,old.nanosec):return
        self.local=msg;self.local_rx=time.monotonic()

    def on_safety(self,msg):
        try:
            value=json.loads(msg.data)
            if not isinstance(value,dict):raise ValueError('Invalid safety status')
            self.safety_status=value;self.safety_rx=time.monotonic()
        except (ValueError,TypeError):self.safety_status=None

    def ready_safety(self):
        if not self.safety_enabled:return self.speed
        value=self.safety_status
        if value is None or time.monotonic()-self.safety_rx>.3:raise ValueError('Safety feedback missing/stale')
        if value.get('emergency_latched'):raise ValueError('SAFETY LATCH: stop and reset required')
        if not value.get('input_valid'):raise ValueError('Safety input missing/stale')
        if value.get('emergency'):raise ValueError('SAFETY: insufficient braking space')
        limit=value.get('safe_speed_limit_mps')
        if not isinstance(limit,(int,float)) or not math.isfinite(limit) or limit<0:raise ValueError('Safety limit invalid')
        return min(self.speed,limit*3.6)

    def ready_local(self):
        msg=self.local;now=self.get_clock().now().nanoseconds/1e9
        if msg is None:raise ValueError('WAIT LATTICE')
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        obstacle=msg.obstacle_stamp.sec+msg.obstacle_stamp.nanosec/1e9
        if (msg.header.frame_id!=self.frame or msg.map_id!=self.route.map_id
                or [msg.route_header.stamp.sec,msg.route_header.stamp.nanosec]!=self.route_stamp):raise ValueError('Lattice route/map mismatch')
        # A stop result need not carry drivable geometry or an obstacle stamp.
        # Preserve its actual reason (including FINISHED) rather than treating
        # every explicit stop as a missing-data interruption/restart cycle.
        if not msg.valid or msg.blocked:raise ValueError(msg.status or 'Lattice blocked')
        if (time.monotonic()-self.local_rx>.5 or not 0<=now-stamp<=.5
                or not 0<=now-obstacle<=.6):raise ValueError('Lattice/obstacle input stale')
        if not math.isfinite(msg.target_speed_mps) or not 0<msg.target_speed_mps<=self.speed/3.6+.001:raise ValueError('Lattice speed invalid')
        key=(msg.header.stamp.sec,msg.header.stamp.nanosec)
        if self.local_key!=key:
            if not 3<=len(msg.poses)<=1000:raise ValueError('Invalid local path length')
            xy=np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses],float)
            distance=np.linalg.norm(np.diff(xy,axis=0),axis=1)
            if not np.isfinite(xy).all() or np.any(distance<1e-5) or distance.max()>1.5:raise ValueError('Invalid local path geometry')
            previous=self.local_follower
            self.local_follower=Follower(np.column_stack([xy,np.zeros(len(xy)),np.full(len(xy),msg.map_id)]),self.speed,self.wheelbase,self.max_steer,sign=1,command_limit=self.steering_limit,
                curvature_lookahead=self.curvature_lookahead,turn_preview_angle=self.turn_preview_angle,minimum_lookahead=self.minimum_lookahead,terminal=msg.terminal,
                steering_rate_per_second=self.steering_rate_per_second)
            self.local_follower.steer=self.last_emitted_steer
            if previous is not None:
                # A refreshed geometry is not a restart of motion supervision.
                self.local_follower.last_position=previous.last_position
                self.local_follower.last_motion_stamp=previous.last_motion_stamp
                self.local_follower.last_speed=previous.last_speed
                self.local_follower.fault=previous.fault
                # The fast executor often republishes the same path with a
                # cropped prefix. Rebase progress only on verified identical
                # segments; a genuinely changed path gets a fresh projection.
                matches=np.flatnonzero(np.linalg.norm(previous.xy-xy[0],axis=1)<1e-6)
                for begin in matches:
                    count=min(len(xy),len(previous.xy)-begin)
                    if (count>=2 and np.allclose(xy[:count],previous.xy[begin:begin+count],rtol=0.,atol=1e-6)
                            and previous.arc[begin]<=previous.progress<=previous.arc[begin+count-1]):
                        self.local_follower.started=previous.started
                        self.local_follower.progress=previous.progress-previous.arc[begin]
                        break
            self.local_key=key
        return self.local_follower,msg.target_speed_mps*3.6

    def values(self):
        pose=fresh_state(self,self.state,self.rx,self.frame)
        if self.route is None or self.state.map_id!=self.route.map_id:
            raise ValueError('Route missing or map changed')
        return np.array(pose,float)

    def activate(self):
        if not self.drive_enabled:raise ValueError('Preview only: restart with drive_enabled:=true')
        pose=self.values()
        self.ready_safety()
        if self.lattice_enabled:follower,_=self.ready_local()
        else:self.make_follower();follower=self.follower
        # Validate entry without spending an extra steering-rate step. Only a
        # published active command advances the actuator's steering memory.
        steer=follower.steer
        stamp=self.state.header.stamp
        _,_,stop=follower.command(pose,self.state.map_id,.05,stamp.sec+stamp.nanosec/1e9)
        follower.steer=steer
        if stop:raise ValueError(follower.reason)
        self.active=True;self.started=True;self.data_hold.cancel();self.obstacle_hold.cancel()
        self.last_stop_reason=''
        self.command_speed=max(0.,min(self.speed,pose[3]*3.6))
        self.reason='ACTIVE: MGeo route following'

    def start(self,req,res):
        try:
            # Explicit restart may clear a motion fault after repositioning.
            self.local_follower=None;self.local_key=None
            self.activate();res.success=True
        except ValueError as error:
            self.active=False;self.command_speed=0.;self.reason=str(error);res.success=False
        res.message=self.reason;return res

    def stop(self,req,res):
        self.data_hold.cancel();self.obstacle_hold.cancel()
        self.active=False;self.command_speed=0.;self.auto_pending_until=0.;self.reason='Stopped by user'
        res.success=True;res.message=self.reason;return res

    def status_service(self,req,res):
        res.success=True;res.message=self.status_text();return res

    def status_text(self):
        return json.dumps({'source_node':'path_tracker','message':self.reason,'active':self.active,'started':self.started,'last_stop_reason':self.last_stop_reason,'data_hold':bool(self.data_hold.deadline),'obstacle_wait':bool(self.obstacle_hold.deadline),
                           'active_target_speed_mps':self.command_speed/3.6 if self.active else 0.,
                           'controller_inhibited':not self.active,'fsm_stop_input':None,
                           'fixed_speed':self.fixed_speed,'max_speed_kmh':self.speed,'drive_enabled':self.drive_enabled,'auto_start':self.auto_start,'lattice_enabled':self.lattice_enabled,
                           'hold_steering_on_stop':self.hold_steering_on_stop,'last_emitted_steer':self.last_emitted_steer,
                           'steering_rate_per_second':self.steering_rate_per_second,
                           'safety':self.safety_status,'route_stamp':self.route_stamp})

    def tick(self):
        was_active=self.active
        now=time.monotonic();dt=min(.2,max(.001,now-self.last));self.last=now
        speed=0.;angle=0.;stop=True
        if self.auto_pending_until:
            if time.monotonic()>self.auto_pending_until:
                self.auto_pending_until=0.;self.reason='Automatic start timed out: local plan not ready'
            else:
                try:self.activate();self.auto_pending_until=0.
                except ValueError as error:
                    reason=str(error)
                    if reason=='BLOCKED' or reason.startswith('BLOCKED:'):
                        # A newly requested auto mission can begin with a car
                        # blocking it. Keep the obstacle wait armed, rather than
                        # silently abandoning the mission after one second.
                        self.obstacle_hold.deadline=float('inf')
                        self.auto_pending_until=0.;self.started=True
                    self.reason='WAIT AUTO START: '+reason
        if self.route is not None and self.follower is not None:
            try:
                pose=self.values()
                if self.lattice_enabled:follower,cap=self.ready_local()
                else:follower=self.follower;cap=self.profile.at(follower.progress)
                cap=min(cap,self.ready_safety())
                follower.steer=self.last_emitted_steer
                stamp=self.state.header.stamp
                speed,steer,stop=follower.command(pose,self.state.map_id,dt,stamp.sec+stamp.nanosec/1e9)
                if stop:self.data_hold.cancel();self.obstacle_hold.cancel()
                hold=self.obstacle_hold if self.obstacle_hold.deadline else self.data_hold
                if not stop and hold.waiting(now):
                    stamp=self.local.obstacle_stamp
                    if hold.ready(now,(stamp.sec,stamp.nanosec)):
                        self.activate()
                    else:
                        speed=0.;steer=0.;stop=True
                        self.reason='HOLD: waiting for fresh safe plans (0.3s, >=2 scans)'
                if not stop:
                    speed=cap if self.fixed_speed and follower.reason!='ALIGN_STEERING' else min(speed,cap)
                    angle=steer*math.radians(self.max_steer)
                    if self.active:
                        speed=min(speed,self.command_speed+dt*(7.2 if self.fixed_speed else 3.6))
                        self.command_speed=speed
                    self.reason=('ACTIVE' if self.active else 'PREVIEW')+f': {follower.reason}, target={speed:.2f}km/h'
                else:
                    self.active=False;self.command_speed=0.
                    if not (self.data_hold.deadline or self.obstacle_hold.deadline):self.reason=follower.reason
                target=PoseStamped();target.header.frame_id=self.frame
                target.header.stamp=self.get_clock().now().to_msg()
                target.pose.position.x=float(follower.target[0])
                target.pose.position.y=float(follower.target[1]);target.pose.orientation.w=1.
                self.target_pub.publish(target)
            except ValueError as error:
                reason=str(error)
                retryable=reason in ('Safety feedback missing/stale','Safety input missing/stale','Lattice/obstacle input stale','STOP: Obstacle input stale',
                                     'Vehicle state stale','STOP: Vehicle state stale','STOP: Pose gap at scan time')
                if reason in ('Vehicle state missing or invalid','STOP: Vehicle state missing or invalid'):
                    retryable=self.state is not None and self.state.status==CmdAndPoseVel.STALE
                automatic=self.auto_start and self.drive_enabled and self.lattice_enabled
                blocked=reason=='BLOCKED' or reason.startswith('BLOCKED:')
                if automatic and blocked and (was_active or self.obstacle_hold.deadline or self.data_hold.waiting(now)):
                    self.data_hold.cancel()
                    self.obstacle_hold.deadline=float('inf')
                    self.obstacle_hold.since=None;self.obstacle_hold.scan=None;self.obstacle_hold.scans=0
                elif automatic and retryable:
                    was_waiting=bool(self.obstacle_hold.deadline)
                    self.obstacle_hold.cancel()
                    self.data_hold.interrupted(now,was_active or was_waiting)
                else:self.data_hold.cancel();self.obstacle_hold.cancel()
                self.active=False;self.command_speed=0.;self.reason=reason
        if was_active and not self.active:
            self.last_stop_reason=self.reason
            self.get_logger().warning('Driving stopped: '+self.reason)
        msg=VehicleControl();msg.header.frame_id=self.frame;msg.header.stamp=self.get_clock().now().to_msg()
        msg.map_id=self.route.map_id if self.route is not None else -1
        if stop or not self.active:
            angle=self.last_emitted_steer*math.radians(self.max_steer) if self.hold_steering_on_stop else 0.
        msg.target_speed_mps=float(speed/3.6);msg.steering_tire_angle=float(angle)
        msg.stop=stop;msg.active=self.active
        self.publisher.publish(msg)
        self.last_emitted_steer=float(np.clip(angle/math.radians(self.max_steer),-self.steering_limit,self.steering_limit))
        for follower in (self.follower,self.local_follower):
            if follower is not None:follower.steer=self.last_emitted_steer
        self.status_pub.publish(String(data=self.status_text()))

    def destroy_node(self):
        msg=VehicleControl();msg.header.frame_id=self.frame;msg.header.stamp=self.get_clock().now().to_msg()
        if self.context.ok():
            self.publisher.publish(msg)  # bridge also monitors command timeout
        return super().destroy_node()


def main(args=None):
    run(PathTracker,args)
