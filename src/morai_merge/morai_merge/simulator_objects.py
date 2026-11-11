"""MORAI 26.R1 nearest-20 Object Info, confined to merge planning.

Protocol: https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/udp-1
The 2160-byte installation uses 20 * 106-byte records, not the older 68-byte
example. This is simulator truth enumeration, never lidar visibility evidence.
"""
from collections import deque
from dataclasses import dataclass
import math
import socket
import struct
import threading
import numpy as np
from morai_common.udp_timing import enable_kernel_timing,kernel_metadata,sensor_timestamp_ns


@dataclass(frozen=True)
class ObjectFrame:
    source_ns: int
    receipt_ns: int
    records: tuple
    packet: bytes | None = None


def parse_objects(packet,receipt_ns):
    if (len(packet)!=2160 or packet[:14]!=b'#MoraiObjInfo$' or packet[-2:]!=b'\r\n'
            or struct.unpack_from('<I',packet,14)[0]!=2128):
        raise ValueError('INVALID_MORAI_OBJECT_LAYOUT')
    source_ns=sensor_timestamp_ns(packet[30:38]);records=[];seen=set()
    for i in range(20):
        raw=packet[38+i*106:38+(i+1)*106]
        if not any(raw):continue
        identifier,kind=struct.unpack_from('<hh',raw)
        values=struct.unpack_from('<16f',raw,4)
        # Padding is the entire zeroed record, not an ID comparison. A placed
        # actor with ID 0 and valid nonzero geometry must remain an obstacle.
        if identifier in seen or kind not in (-1,0,1,2):
            raise ValueError('INVALID_MORAI_OBJECT_ID_OR_TYPE')
        if not all(math.isfinite(v)for v in values):raise ValueError('NONFINITE_MORAI_OBJECT')
        x,y,z,heading,sx,sy,sz,front,wb,rear,vx,vy,vz,ax,ay,az=values
        if (max(abs(x),abs(y),abs(z))>1e7 or abs(heading)>3600
                or not all(0<v<=200 for v in (sx,sy,sz))
                or max(abs(vx),abs(vy),abs(vz))>720
                or max(abs(ax),abs(ay),abs(az))>100):
            raise ValueError('INVALID_MORAI_OBJECT_GEOMETRY_OR_MOTION')
        link=raw[68:].split(b'\0',1)[0].decode('ascii',errors='strict')
        if any(ord(c)<32 for c in link):raise ValueError('INVALID_MORAI_OBJECT_LINK')
        seen.add(identifier)
        records.append(dict(id=identifier,kind=kind,position=(x,y,z),heading_deg=heading,
            size=(sx,sy,sz),overhang=(front,wb,rear),velocity=(vx/3.6,vy/3.6,vz/3.6),
            acceleration=(ax,ay,az),link=link))
    return ObjectFrame(source_ns,int(receipt_ns),tuple(records),bytes(packet))


class ObjectReceiver:
    """Read-only socket; duplicate source stamps cannot refresh a snapshot."""
    def __init__(self,bind_ip='127.0.0.1',port=7505,peer_ip='127.0.0.1',peer_port=7605):
        self.lock=threading.RLock()
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        try:
            enable_kernel_timing(self.sock);self.sock.bind((bind_ip,port));self.sock.setblocking(False)
        except Exception:self.sock.close();raise
        self.peer=(peer_ip,peer_port);self.frames=deque(maxlen=20)
        self.last_source_ns=None;self.advancing=0;self.error='WAIT_SIMULATOR_OBJECTS'
        self.received=0;self.invalid=0;self.duplicates=0;self.drops=0;self.clock_fault=False

    def reset_route(self):
        with self.lock:self._reset_route()

    def _reset_route(self):
        self.frames.clear();self.last_source_ns=None;self.advancing=0;self.clock_fault=False
        self.error='WAIT_POST_ROUTE_SIMULATOR_OBJECTS'

    def receive(self):
        with self.lock:self._receive()

    def snapshot(self):
        with self.lock:return tuple(self.frames),self.clock_fault,self.advancing,self.error

    def _receive(self):
        for _ in range(100):
            try:packet,ancillary,flags,peer=self.sock.recvmsg(4096,socket.CMSG_SPACE(16)+socket.CMSG_SPACE(4))
            except BlockingIOError:break
            if peer[0]!=self.peer[0]or (self.peer[1]and peer[1]!=self.peer[1]):continue
            try:
                if flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC):raise ValueError('TRUNCATED_SIMULATOR_OBJECT_PACKET')
                stamp,drops=kernel_metadata(ancillary)
                frame=parse_objects(packet,stamp)
                if drops is not None:self.drops=drops
                if self.last_source_ns is not None and frame.source_ns<self.last_source_ns:
                    self.clock_fault=True;raise ValueError('SIMULATOR_CLOCK_RESET_REQUIRES_NEW_ROUTE')
                if self.clock_fault:raise ValueError('SIMULATOR_CLOCK_RESET_REQUIRES_NEW_ROUTE')
                if frame.source_ns==self.last_source_ns:self.duplicates+=1;continue
                self.last_source_ns=frame.source_ns;self.received+=1;self.advancing+=1
                self.frames.append(frame);self.error=None
            except (ValueError,UnicodeError)as error:
                self.invalid+=1;self.frames.clear();self.advancing=0
                self.error=str(error)

    def close(self):self.sock.close()


def verified_motion(record,frame,previous):
    """Verify the vector frame from a short position history.

    MORAI reports physical simulation velocity, while its Unix packet clock
    continues in wall time during render/physics lag. Use displacement to check
    direction and presence of motion, not to equate those two clock rates.
    The fitted wall-time rate is used only to align observation timestamps.
    """
    raw=np.asarray(record['velocity'][:2]);speed=float(np.linalg.norm(raw))
    zero=np.zeros(2);unknown=(zero,False,max(.5,speed),'UNVERIFIED',zero)
    if previous is None:return unknown
    history=previous if isinstance(previous,(list,tuple))else [previous]
    times=[0.];positions=[record['position'][:2]]
    for old_frame in history:
        dt=(frame.source_ns-old_frame.source_ns)/1e9
        if not .015<=dt<=.35:continue
        old=next((r for r in old_frame.records if r['id']==record['id']and r['kind']==record['kind']),None)
        if old is not None:times.append(-dt);positions.append(old['position'][:2])
    if len(times)<2:return unknown
    times=np.asarray(times);centered=times-times.mean();positions=np.asarray(positions)
    observed=np.sum(centered[:,None]*positions,axis=0)/float(centered@centered)
    observed_speed=float(np.linalg.norm(observed))
    if speed<.1 and observed_speed<.75:
        return raw,True,.25+observed_speed,'ENU_VERIFIED',observed
    if observed_speed<.1 or speed<.1 or observed_speed>max(3.,2*speed+1.):
        return zero,False,max(.5,speed,observed_speed),'MOTION_DISAGREEMENT',zero
    angle=math.radians(record['heading_deg']);c,s=math.cos(angle),math.sin(angle)
    body=raw@np.array([[c,s],[-s,c]])
    def error(v):return math.acos(float(np.clip(v@observed/(speed*observed_speed),-1.,1.)))
    errors=[error(raw),error(body)];best=int(np.argmin(errors))
    separation=math.acos(float(np.clip(raw@body/(speed*speed),-1.,1.)))
    if min(errors)>math.radians(15.):return zero,False,max(.5,speed),'MOTION_DISAGREEMENT',zero
    if max(errors)<math.radians(15.)and separation>math.radians(5.)and abs(errors[0]-errors[1])<math.radians(5.):
        return unknown
    sigma=.25+(float(np.linalg.norm(raw-body))if separation<=math.radians(5.)else 0.)
    return (raw if best==0 else body),True,sigma,('ENU_VERIFIED'if best==0 else 'BODY_ROTATED_VERIFIED'),observed


def simulator_scene(frame,now,transform,previous=None):
    """Conservative oriented footprints and SI motion in the vehicle map frame.

    Vehicle position reference differs between models. Cover both a centred
    bounding box and a rear-axle reference when overhang metadata is coherent.
    Non-vehicle boxes use a symmetric square to cover axis/reference ambiguity.
    """
    age=now-frame.receipt_ns/1e9
    if not 0<=age<=.3:raise ValueError('SIMULATOR_OBJECTS_STALE')
    ox,oy,oz,yaw_offset=transform;angle=math.radians(yaw_offset)
    c,s=math.cos(angle),math.sin(angle);rotation=np.array([[c,-s],[s,c]])
    decoded=[];gap=[]
    for record in frame.records:
        if record['kind']==-1:continue
        sx,sy,sz=record['size'];front,wb,rear=record['overhang']
        if record['kind']==1:
            total=front+wb+rear
            if min(front,wb,rear)<0 or wb<.5:
                raise ValueError('UNVERIFIED_SIMULATOR_VEHICLE_DIMENSIONS')
            if abs(total-sx)<=.5:length,width=sx,sy
            elif abs(total-sy)<=.5:length,width=sy,sx
            else:raise ValueError('UNVERIFIED_SIMULATOR_VEHICLE_DIMENSIONS')
            ahead=max(length/2,front+wb);behind=max(length/2,rear);half_width=width/2
        else:ahead=behind=half_width=max(sx,sy)
        yaw=math.radians(record['heading_deg'])+angle
        c,s=math.cos(yaw),math.sin(yaw);axes=np.array([[c,-s],[s,c]])
        velocity,verified,base_sigma,velocity_frame,position_rate=verified_motion(record,frame,previous)
        velocity=velocity@rotation.T;position_rate=position_rate@rotation.T
        acceleration=float(np.linalg.norm(record['acceleration'][:2]))
        position=np.asarray(record['position']);xy=position[:2]@rotation.T+[ox,oy]+position_rate*age
        polygon=np.array([[-behind,-half_width],[ahead,-half_width],[ahead,half_width],[-behind,half_width]])@axes.T+xy
        identifier=0x40000000+(record['id']&0xffff)
        uncertainty=.25+.5*acceleration*age*age
        sigma=base_sigma+acceleration*age
        center=np.r_[np.mean(polygon,axis=0),position[2]+oz]
        decoded.append(dict(id=identifier,source_id=record['id']&0xffff,center=center,
            size=np.array([ahead+behind,2*half_width,sz]),yaw=yaw,polygon=polygon,velocity=velocity,
            velocity_uncertainty=sigma,turn_rate=0.,extra_padding=uncertainty,
            partial=not verified,surface_only=False,last_observed=frame.receipt_ns/1e9,
            velocity_frame=velocity_frame))
        gap.append(dict(id=identifier,polygon=polygon,velocity=velocity,uncertainty_m=uncertainty,
            velocity_uncertainty_mps=sigma,height_m=float(center[2]),motion_verified=verified,
            coasting=False,partial=not verified,observation_velocity=position_rate,state_time_s=now))
    return decoded,gap


def enumeration_coverage(frame,target,pose,now,maximum=150.):
    """Nearest-20 source completeness, explicitly distinct from optical range.

    A full list may omit further objects with unknown footprint sizes. Do not
    invent a clear radius from the last returned centre in that case.
    """
    if not 0<=now-frame.receipt_ns/1e9<=.3:raise ValueError('SIMULATOR_OBJECTS_STALE')
    complete=len(frame.records)<20
    at=target.project(pose[:2],unique=True)
    return dict(valid=complete,occluded=not complete,
        front_m=min(maximum,target.length-at.station)if complete else 0.,
        rear_m=min(maximum,at.station)if complete else 0.,
        source='SIMULATOR_NEAREST20_ENUMERATION',object_count=len(frame.records),
        saturated=not complete,reason='COMPLETE_SIMULATOR_ENUMERATION'if complete else 'SIMULATOR_NEAREST20_SATURATED',
        stamp_s=frame.receipt_ns/1e9,source_stamp_s=frame.source_ns/1e9,
        enumeration_horizon_m=maximum)


def matched_truth(obj,simulator,tolerance=.35):
    matches=[]
    for truth in simulator:
        if (not truth.get('motion_verified')or obj.get('height_m')is None
                or abs(float(obj['height_m'])-truth['height_m'])>2.):continue
        polygon=truth['polygon'];points=np.asarray(obj.get('observed_points',[]),float)
        if not (points.ndim==2 and points.shape[1]==2 and len(points)>=2 and np.isfinite(points).all()):
            points=obj['polygon']
        # A serialized footprint is still a scan-time measurement when raw
        # support was unavailable. Align truth to that timestamp in BOTH cases;
        # comparing an older static scan with current truth invents a stopped
        # duplicate of a moving car.
        if 'observation_stamp_s'in obj and 'state_time_s'in truth:
            dt=float(obj['observation_stamp_s'])-truth['state_time_s']
            if not math.isfinite(dt)or abs(dt)>.5:continue
            polygon=polygon+np.asarray(truth.get('observation_velocity',[0.,0.]))*dt
        a=polygon[0];axes=np.stack([polygon[1]-a,polygon[3]-a])
        lengths=np.linalg.norm(axes,axis=1);axes=axes/lengths[:,None]
        projected=(points-a)@axes.T
        uncertainty=float(truth.get('uncertainty_m',0.))
        if not math.isfinite(uncertainty)or not 0<=uncertainty<=.5:continue
        margin=tolerance+uncertainty
        if np.all(projected>=-margin)and np.all(projected<=lengths+margin):matches.append(truth)
    return matches[0]if len(matches)==1 else None


def fuse_gap_objects(lidar,simulator):
    """Replace only uniquely matched gap tracks; collision shapes are retained."""
    return [obj for obj in lidar if matched_truth(obj,simulator)is None]+simulator
