"""Opt-in ROS command -> MORAI UDP; preview never sends simulator commands."""
import math
import socket
import struct
import time
import json

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from vehicle_state_interface_msgs.msg import CmdAndPoseVel, VehicleControl, TrackedObstacles
from std_msgs.msg import String
from std_srvs.srv import Trigger
from morai_common.occupancy import decode_occupancy,stamp_seconds
from morai_common.safety import VehicleEnvelope,braking_envelope


def control_packet(speed_mps, angle_rad, stop, packet_length, steer_sign=-1,
                   max_steer_deg=36.25,steering_command_limit=1.):
    """Convert SI commands into the existing MORAI velocity-mode packet."""
    if not all(math.isfinite(x) for x in (speed_mps, angle_rad, max_steer_deg)):
        raise ValueError('Nonfinite command')
    if max_steer_deg <= 0 or packet_length not in (181, 245):
        raise ValueError('Unknown layout or invalid steering limit')
    if not 0<steering_command_limit<=1:raise ValueError('Invalid normalized steering limit')
    steering = max(-steering_command_limit, min(steering_command_limit, steer_sign*angle_rad/math.radians(max_steer_deg)))
    payload = struct.pack('<BBBfffff', 2, 4, 1 if stop else 2,
                          0. if stop else max(0., speed_mps*3.6),
                          0., 0., 1. if stop else 0., 0. if stop else steering)
    if packet_length == 245:
        payload += struct.pack('<f', 0.)
    return b'#MoraiCtrlCmd$' + struct.pack('<I', len(payload)) + bytes(12) + payload + b'\r\n'


class VehicleCommandBridge(Node):
    def __init__(self):
        super().__init__('vehicle_command_bridge')
        defaults = {'drive_enabled': False, 'sim_ip': '127.0.0.1', 'command_port': 9093,
                    'max_speed_kmh': 30.0, 'max_steer_deg': 36.25, 'steer_sign': -1,
                    'stale_timeout': .3, 'frame_id': 'mgeo_local',
                    'safety_enabled':False,'wheelbase':2.7,'front':3.5,'rear':1.2,'half_width':1.05,
                    'steering_command_limit':1.,'safety_reaction_s':.35,'safety_deceleration_mps2':2.,'safety_clearance_m':1.5}
        self.cfg = {key: self.declare_parameter(key, value, ParameterDescriptor(read_only=True)).value
                    for key, value in defaults.items()}
        if not 1 <= self.cfg['command_port'] <= 65535:
            raise ValueError('Invalid command port')
        for key in ('max_speed_kmh', 'max_steer_deg', 'stale_timeout','front','rear','half_width','safety_reaction_s','safety_deceleration_mps2','safety_clearance_m'):
            if not math.isfinite(self.cfg[key]) or self.cfg[key] <= 0:
                raise ValueError('Invalid ' + key)
        if self.cfg['max_speed_kmh'] > 40 or self.cfg['steer_sign'] not in (-1, 1):
            raise ValueError('MORAI simulation speed limit must be <=40km/h; steering sign must be -1 or 1')
        self.state = self.command = None
        self.state_rx = self.command_rx = 0.
        self.active = False
        self.blocked = False
        self.brake_until = 0.
        self.active_map = None
        self.layout = None
        self.tracked=None;self.tracked_rx=0.;self.safety_latched=False;self.curvature=0.;self.last_pose=None;self.last_safety=None
        self.envelope=VehicleEnvelope(front=self.cfg['front'],rear=self.cfg['rear'],half_width=self.cfg['half_width'],
                                      wheelbase=self.cfg['wheelbase'],max_steer_deg=self.cfg['max_steer_deg'],steering_command_limit=self.cfg['steering_command_limit'])
        self.envelope.route_curvature_limit
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.create_subscription(CmdAndPoseVel, '/vehicle/state', self.on_state, 10)
        self.create_subscription(VehicleControl, '/vehicle/control_cmd', self.on_command, 10)
        self.create_subscription(TrackedObstacles,'/perception/planning_obstacles',self.on_obstacles,1)
        self.safety_pub=self.create_publisher(String,'/safety/status',10)
        self.safe_command_pub=self.create_publisher(VehicleControl,'/safety/safe_control_cmd',10)
        self.create_service(Trigger,'/safety/reset',self.reset_safety)
        self.create_timer(.05, self.tick)
        self.get_logger().info('UDP command bridge: drive_enabled=' + str(self.cfg['drive_enabled']))

    def on_state(self, msg):
        self.state, self.state_rx = msg, time.monotonic()
        if msg.status==CmdAndPoseVel.VALID and msg.status_packet_length in (181,245):self.layout=msg.status_packet_length
        q=msg.pose.orientation;p=msg.pose.position;t=stamp_seconds(msg.header.stamp)
        if msg.status!=CmdAndPoseVel.VALID or not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w,msg.twist.linear.x)):
            self.last_pose=None;self.curvature=0.;return
        if abs(msg.twist.linear.x)<.5:self.curvature=0.
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),q.w*q.w+q.x*q.x-q.y*q.y-q.z*q.z)
        if self.last_pose is not None:
            old_t,x,y,old_yaw,map_id=self.last_pose;dt=t-old_t
            if map_id!=msg.map_id or math.hypot(p.x-x,p.y-y)>max(2.,abs(msg.twist.linear.x)*max(dt,0.)+1.):
                self.curvature=0.
            elif .01<=dt<=.3 and abs(msg.twist.linear.x)>.5:
                turn=(yaw-old_yaw+math.pi)%(2*math.pi)-math.pi
                measured=turn/dt/abs(msg.twist.linear.x)
                self.curvature=.7*self.curvature+.3*measured
        self.last_pose=(t,p.x,p.y,yaw,msg.map_id)

    def on_obstacles(self,msg):self.tracked=msg;self.tracked_rx=time.monotonic()

    def safety(self,command):
        if not self.cfg['safety_enabled']:return {'input_valid':True,'reason':'DISABLED','emergency':False,'emergency_latched':False,'safe_speed_limit_mps':self.cfg['max_speed_kmh']/3.6,'speed_cap_mps':command.target_speed_mps if command else 0.}
        try:
            state=self.state;now=self.get_clock().now().nanoseconds/1e9
            if (state is None or state.status!=CmdAndPoseVel.VALID or not self.recent(state.header.stamp)
                    or time.monotonic()-self.state_rx>self.cfg['stale_timeout']):raise ValueError('Vehicle state missing/stale')
            if state.header.frame_id!=self.cfg['frame_id'] or state.map_id<0:raise ValueError('Vehicle state frame/map invalid')
            if self.tracked is None or time.monotonic()-self.tracked_rx>.5:raise ValueError('Canonical obstacle input missing/stale')
            objects,_=decode_occupancy(self.tracked,now,self.cfg['frame_id'],state.map_id,max_age=.5)
            z=state.pose.position.z
            objects=[o for o in objects if o['center'][2]-o['size'][2]/2<=z+2.1 and o['center'][2]+o['size'][2]/2>=z+.1]
            q=state.pose.orientation;p=state.pose.position;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),q.w*q.w+q.x*q.x-q.y*q.y-q.z*q.z)
            if not .99<=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w<=1.01:raise ValueError('Vehicle rotation invalid')
            result=braking_envelope([p.x,p.y,yaw,state.twist.linear.x],objects,self.envelope,
                command.target_speed_mps if command is not None else 0.,self.curvature,now-stamp_seconds(self.tracked.header.stamp),
                self.cfg['safety_reaction_s'],self.cfg['safety_deceleration_mps2'],self.cfg['safety_clearance_m'])
            if result['emergency'] and command is not None and command.active:self.safety_latched=True
            result.update(input_valid=True,emergency_latched=self.safety_latched)
            result['safe_speed_limit_mps']=min(result['safe_speed_limit_mps'],self.cfg['max_speed_kmh']/3.6)
            if self.safety_latched:result.update(reason='EMERGENCY_LATCH: manual reset required',speed_cap_mps=0.)
        except ValueError as error:
            result={'input_valid':False,'reason':str(error),'emergency':False,'emergency_latched':self.safety_latched,'safe_speed_limit_mps':0.,'speed_cap_mps':0.}
        self.last_safety=result;return result

    def reset_safety(self,request,response):
        result=self.last_safety
        allowed=(result is not None and result['input_valid'] and not result['emergency'] and self.state is not None
                 and abs(self.state.twist.linear.x)<.1 and (self.command is None or not self.command.active))
        if allowed:self.safety_latched=False;self.blocked=False
        response.success=bool(allowed);response.message='Safety latch reset' if allowed else 'Stop with fresh inputs and clear braking space before reset'
        return response

    def on_command(self, msg):
        self.command, self.command_rx = msg, time.monotonic()

    def recent(self, stamp):
        sec = stamp.sec + stamp.nanosec / 1e9
        return sec > 0 and abs(self.get_clock().now().nanoseconds/1e9-sec) <= self.cfg['stale_timeout']

    def send(self, speed=0., angle=0., stop=True):
        if self.layout not in (181, 245):
            return
        try:
            data = control_packet(speed, angle, stop, self.layout,
                                  self.cfg['steer_sign'], self.cfg['max_steer_deg'],self.cfg['steering_command_limit'])
            self.sock.sendto(data, (self.cfg['sim_ip'], self.cfg['command_port']))
        except OSError as error:
            self.get_logger().error('UDP send failed: ' + str(error))
            self.active = False

    def tick(self):
        safety=self.safety(self.command)
        self.safety_pub.publish(String(data=json.dumps(safety)))
        if not self.cfg['drive_enabled']:
            return
        now = time.monotonic()
        s, c = self.state, self.command
        valid = (s is not None and c is not None
                 and s.status == CmdAndPoseVel.VALID
                 and s.status_packet_length in (181, 245)
                 and now-self.state_rx <= self.cfg['stale_timeout']
                 and now-self.command_rx <= self.cfg['stale_timeout']
                 and self.recent(s.header.stamp) and self.recent(c.header.stamp)
                 and s.header.frame_id == c.header.frame_id == self.cfg['frame_id']
                 and s.map_id == c.map_id
                 and (not self.active or s.map_id == self.active_map)
                 and math.isfinite(c.target_speed_mps) and c.target_speed_mps >= 0
                 and math.isfinite(c.steering_tire_angle))
        if valid and not c.active:
            self.blocked = False
        guarded=not safety['input_valid'] or safety['emergency_latched'] or safety['emergency']
        if c is not None:
            safe=VehicleControl();safe.header=c.header;safe.map_id=c.map_id;safe.active=bool(valid and c.active and not guarded and not self.blocked)
            safe.target_speed_mps=min(c.target_speed_mps,safety['speed_cap_mps']) if safe.active else 0.;safe.steering_tire_angle=c.steering_tire_angle;safe.stop=c.stop or not safe.active
            self.safe_command_pub.publish(safe)
        if guarded:
            if self.active:self.get_logger().warning('Independent safety stop: '+safety['reason'])
            self.active=False
            if c is not None and c.active:self.blocked=True
            self.send();return
        if valid and c.active and not c.stop and not self.blocked and not guarded:
            self.layout = s.status_packet_length
            self.active_map = s.map_id
            self.active = True
            self.brake_until = 0.
            self.send(min(c.target_speed_mps, self.cfg['max_speed_kmh']/3.6,safety['speed_cap_mps']),
                      c.steering_tire_angle, False)
        else:
            if self.active:
                self.blocked = True
                self.active = False
                self.brake_until = now + 1.
                self.get_logger().warning('Stopped: disengaged or stale/invalid state/command')
            if now < self.brake_until:
                self.send()

    def destroy_node(self):
        if self.cfg['drive_enabled'] and (self.active or time.monotonic() < self.brake_until):
            for _ in range(5):
                self.send()
        self.sock.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleCommandBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
