"""MGeo route -> Pure Pursuit command; activation requires an explicit service."""
import json
import math
import time

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from vehicle_state_interface_msgs.msg import CmdAndPoseVel, RoutePlan, VehicleControl

from .common import fresh_state, parameter, run
from .follower_core import Follower
from .speed_profile import SpeedProfile


class PathTracker(Node):
    def __init__(self):
        super().__init__('path_tracker')
        self.frame=parameter(self,'frame_id','mgeo_local')
        self.drive_enabled=parameter(self,'drive_enabled',False)
        self.auto_start=parameter(self,'auto_start',False)
        self.speed=parameter(self,'max_speed_kmh',3.0)
        self.corner=parameter(self,'corner_speed_kmh',3.0)
        self.wheelbase=parameter(self,'wheelbase',2.7)
        self.max_steer=parameter(self,'max_steer_deg',36.25)
        if not all(math.isfinite(x) and x>0 for x in (self.speed,self.corner,self.wheelbase,self.max_steer)):
            raise ValueError('Vehicle and speed parameters must be positive and finite')
        if not self.corner<=self.speed<=10:raise ValueError('Expected corner <= max speed <=10km/h')
        self.state=None;self.rx=0.;self.route=None;self.follower=None;self.profile=None
        self.active=False;self.started=False;self.command_speed=0.;self.last=time.monotonic()
        self.reason='WAIT ROUTE';self.route_stamp=None
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher=self.create_publisher(VehicleControl,'/vehicle/control_cmd',10)
        self.target_pub=self.create_publisher(PoseStamped,'/planning/lookahead',10)
        self.status_pub=self.create_publisher(String,'/navigation/controller_status',qos)
        self.create_subscription(CmdAndPoseVel,'/vehicle/state',self.on_state,10)
        self.create_subscription(RoutePlan,'/planning/route',self.on_route,qos)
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
        self.follower=Follower(data,self.speed,self.wheelbase,self.max_steer,sign=1)
        self.profile=SpeedProfile(xy,self.speed,self.corner,deceleration=.5)

    def on_route(self,msg):
        self.active=False;self.started=False;self.command_speed=0.;self.follower=None
        self.route=None;self.route_stamp=[msg.header.stamp.sec,msg.header.stamp.nanosec]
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
                    self.activate()
                except ValueError as error:
                    self.reason='READY: auto start blocked: '+str(error)
        except ValueError as error:
            self.route=None;self.reason=str(error)

    def values(self):
        pose=fresh_state(self,self.state,self.rx,self.frame)
        if self.route is None or self.state.map_id!=self.route.map_id:
            raise ValueError('Route missing or map changed')
        return np.array(pose,float)

    def activate(self):
        if not self.drive_enabled:raise ValueError('Preview only: restart with drive_enabled:=true')
        pose=self.values();self.make_follower()
        _,_,stop=self.follower.command(pose,self.state.map_id,.05)
        if stop:raise ValueError(self.follower.reason)
        self.active=True;self.started=True
        self.command_speed=max(0.,min(self.speed,pose[3]*3.6))
        self.reason='ACTIVE: MGeo route following'

    def start(self,req,res):
        try:
            self.activate();res.success=True
        except ValueError as error:
            self.active=False;self.command_speed=0.;self.reason=str(error);res.success=False
        res.message=self.reason;return res

    def stop(self,req,res):
        self.active=False;self.command_speed=0.;self.reason='Stopped by user'
        res.success=True;res.message=self.reason;return res

    def status_service(self,req,res):
        res.success=True;res.message=self.status_text();return res

    def status_text(self):
        return json.dumps({'message':self.reason,'active':self.active,'started':self.started,
                           'drive_enabled':self.drive_enabled,'auto_start':self.auto_start,'route_stamp':self.route_stamp})

    def tick(self):
        now=time.monotonic();dt=min(.2,max(.001,now-self.last));self.last=now
        speed=0.;angle=0.;stop=True
        if self.route is not None and self.follower is not None:
            try:
                pose=self.values()
                speed,steer,stop=self.follower.command(pose,self.state.map_id,dt)
                if not stop:
                    speed=min(speed,self.profile.at(self.follower.progress))
                    angle=steer*math.radians(self.max_steer)
                    if self.active:
                        speed=min(speed,self.command_speed+dt*3.6)
                        self.command_speed=speed
                    self.reason=('ACTIVE' if self.active else 'PREVIEW')+f': TRACK, target={speed:.2f}km/h'
                else:
                    self.active=False;self.command_speed=0.;self.reason=self.follower.reason
                target=PoseStamped();target.header.frame_id=self.frame
                target.header.stamp=self.get_clock().now().to_msg()
                target.pose.position.x=float(self.follower.target[0])
                target.pose.position.y=float(self.follower.target[1]);target.pose.orientation.w=1.
                self.target_pub.publish(target)
            except ValueError as error:
                self.active=False;self.command_speed=0.;self.reason=str(error)
        msg=VehicleControl();msg.header.frame_id=self.frame;msg.header.stamp=self.get_clock().now().to_msg()
        msg.map_id=self.route.map_id if self.route is not None else -1
        msg.target_speed_mps=float(speed/3.6);msg.steering_tire_angle=float(angle)
        msg.stop=stop;msg.active=self.active
        self.publisher.publish(msg);self.status_pub.publish(String(data=self.status_text()))

    def destroy_node(self):
        msg=VehicleControl();msg.header.frame_id=self.frame;msg.header.stamp=self.get_clock().now().to_msg()
        if self.context.ok():
            self.publisher.publish(msg)  # bridge also monitors command timeout
        return super().destroy_node()


def main(args=None):
    run(PathTracker,args)
