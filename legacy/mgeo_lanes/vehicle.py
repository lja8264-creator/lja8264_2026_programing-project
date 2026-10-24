#!/usr/bin/env python3
"""MORAI status -> MGeo car marker; requires an explicit coordinate transform."""
import argparse,json,math,socket,struct,time
from pathlib import Path


def parse_status(packet):
    if len(packet) not in (181,245) or packet[:11]!=b'#MoraiInfo$' or packet[-2:]!=b'\r\n':return None
    if struct.unpack_from('<I',packet,11)[0]!=len(packet)-29:return None
    pose=struct.unpack_from('<6f',packet,77)
    if not all(math.isfinite(x) for x in pose):return None
    return pose,packet[27:35]


def transform_pose(pose,offset,yaw_offset):
    yaw=math.radians(yaw_offset);c,s=math.cos(yaw),math.sin(yaw)
    x,y,z,roll,pitch,heading=pose
    return (c*x-s*y+offset[0],s*x+c*y+offset[1],z+offset[2],math.radians(heading+yaw_offset))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    group=p.add_mutually_exclusive_group(required=True)
    group.add_argument('--offset',nargs=3,type=float,metavar=('DX','DY','DZ'),help='MGeo position = rotated MORAI position + offset')
    group.add_argument('--sim-origin',nargs=3,type=float,metavar=('EAST','NORTH','ALT'),help='Use only when simulator and MGeo share the same projected CRS and axes')
    p.add_argument('--yaw-offset',type=float,default=0)
    p.add_argument('--corner-speed',type=float,default=20.)
    p.add_argument('--speed',type=float,default=50.,help='Maximum target speed in km/h (0 < speed <= 50)')
    p.add_argument('--navigate',action='store_true')
    p.add_argument('--drive-enabled',action='store_true')
    p.add_argument('--status-port',type=int,default=9094)
    p.add_argument('--map',type=Path,default=Path(__file__).resolve().parents[1]/'maps/kcity_mgeo')
    a=p.parse_args()
    if not math.isfinite(a.corner_speed) or a.corner_speed<=0:p.error('corner-speed must be positive')
    if not math.isfinite(a.speed) or not 0<a.speed<=50:p.error('speed must be 0 < km/h <= 50')
    if a.sim_origin and a.yaw_offset:p.error('sim-origin assumes identical axes; do not combine with yaw-offset')
    if not all(math.isfinite(x) for x in (a.offset or a.sim_origin)+[a.yaw_offset]):p.error('Non-finite transform')
    if a.sim_origin:
        origin=json.loads((a.map/'global_info.json').read_text())['local_origin_in_global']
        a.offset=[x-y for x,y in zip(a.sim_origin,origin)]
    import rclpy
    from visualization_msgs.msg import Marker,MarkerArray
    from rclpy.qos import QoSProfile,DurabilityPolicy
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:sock.bind(('0.0.0.0',a.status_port))
    except OSError as exc: p.error(f'{exc}: close other status receivers on {a.status_port}')
    sock.setblocking(False)
    rclpy.init();n=rclpy.create_node('morai_mgeo_vehicle')
    nav=None
    if a.navigate:
        from navigation import Navigation
        nav=Navigation(n,a.map,a.drive_enabled,a.speed,min(a.corner_speed,a.speed))
    pub=n.create_publisher(MarkerArray,'/mgeo/vehicle',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    last=None;stamp=None;rx=0.;last_log=0.
    def tick():
        nonlocal last,stamp,rx,last_log
        for _ in range(100):
            try:packet,_=sock.recvfrom(4096)
            except BlockingIOError:break
            parsed=parse_status(packet)
            if parsed is None or parsed[1]==stamp:continue
            last,stamp=parsed;rx=time.monotonic()
            if nav is not None:
                speed=struct.unpack_from('<f',packet,37)[0]/3.6
                if math.isfinite(speed):
                    nav.update(transform_pose(last,a.offset,a.yaw_offset),speed,struct.unpack_from('<i',packet,41)[0],len(packet))
        now=time.monotonic();array=MarkerArray()
        if last is not None:
            x,y,z,yaw=transform_pose(last,a.offset,a.yaw_offset);fresh=now-rx<.5
            for ident,kind in [(0,Marker.ARROW),(1,Marker.TEXT_VIEW_FACING)]:
                m=Marker();m.header.frame_id='mgeo_local';m.header.stamp=n.get_clock().now().to_msg()
                m.ns='ego';m.id=ident;m.type=kind;m.action=Marker.ADD
                m.pose.position.x=x;m.pose.position.y=y;m.pose.position.z=z+1.
                m.pose.orientation.w=1.;m.color.a=1.;m.color.r=0. if fresh else 1.;m.color.g=1. if fresh else 0.;m.color.b=1. if fresh else 0.
                if ident==0:
                    m.scale.x=5.;m.scale.y=1.5;m.scale.z=1.5
                    m.pose.orientation.z=math.sin(yaw/2);m.pose.orientation.w=math.cos(yaw/2)
                else:
                    m.scale.z=3.;m.pose.position.z+=3.
                    m.text=f'EGO {x:.1f}, {y:.1f}'+('' if fresh else ' STATUS MISSING')
                    if nav is not None:m.text+='\n'+nav.reason
                array.markers.append(m)
            pub.publish(array)
        if now-last_log>3:
            print('STATUS OK' if last is not None and now-rx<.5 else 'WAIT/STALE STATUS',flush=True);last_log=now
    timer=n.create_timer(.05,tick)
    print(f'Car transform offset={a.offset}, yaw={a.yaw_offset}. No automatic snapping.',flush=True)
    try:rclpy.spin(n)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        if nav is not None:nav.close()
        clear=Marker();clear.header.frame_id='mgeo_local';clear.action=Marker.DELETEALL
        pub.publish(MarkerArray(markers=[clear]));sock.close();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
