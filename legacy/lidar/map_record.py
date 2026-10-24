#!/usr/bin/env python3
"""Low-speed MORAI ground-truth pose point-cloud accumulator (not SLAM)."""
import argparse
import json
import math
from pathlib import Path
import socket
import struct
import time
import numpy as np


def rotation(degrees):
    r,p,y=np.radians(degrees); cr,sr=np.cos(r),np.sin(r);cp,sp=np.cos(p),np.sin(p);cy,sy=np.cos(y),np.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                     [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])


def parse(packet):
    if len(packet) not in (181,245) or packet[:11]!=b'#MoraiInfo$' or packet[-2:]!=b'\r\n':return None
    if struct.unpack_from('<I',packet,11)[0]!=len(packet)-29:return None
    pose=np.array(struct.unpack_from('<6f',packet,77),dtype=float)
    speed=struct.unpack_from('<f',packet,37)[0]
    if not np.isfinite(pose).all() or not math.isfinite(speed):return None
    return pose,speed,struct.unpack_from('<i',packet,41)[0],struct.unpack_from('<II',packet,27)


def transform(points,pose,origin,xyz,rpy):
    body=points[:,:3]@rotation(rpy).T+xyz
    world=body@rotation(pose[3:]).T+pose[:3]-origin
    return np.column_stack((world,points[:,3])).astype(np.float32)


def save_pcd(path,points):
    temp=path.with_suffix('.pcd.tmp')
    with temp.open('wb') as out:
        out.write(('VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                   f'COUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                   f'POINTS {len(points)}\nDATA binary\n').encode())
        out.write(np.asarray(points,dtype='<f4').tobytes())
    temp.replace(path)


def filter_features(points, pose, xyz, rpy, max_range=25., ground_z=None,
                    ground_band=.20, max_height=3., lane_intensity=180., features="structures"):
    """Height/intensity candidates, not semantic lane or obstacle detection.

    Level the sensor points using current vehicle roll/pitch. Ground height is
    relative to the vehicle origin; adjust for the actual vehicle/map surface.
    """
    body=points[:,:3]@rotation(rpy).T+xyz
    level=body@rotation([pose[3],pose[4],0]).T
    distance=np.linalg.norm(body[:,:2],axis=1)
    if ground_z is None:
        candidates=level[(distance>3)&(distance<15)&(level[:,2]>-1.5)&(level[:,2]<.5),2]
        if len(candidates)>=30:
            bins=np.arange(-1.5,.55,.05)
            hist,edges=np.histogram(candidates,bins=bins)
            k=int(np.argmax(hist));ground_z=float((edges[k]+edges[k+1])/2)
        else:ground_z=0.
    height=level[:,2]-ground_z
    ground=np.abs(height)<=ground_band
    keep=((distance>2.5)&(distance<max_range)&(height<=max_height)&
          ((height>ground_band)|(ground&(points[:,3]>=lane_intensity))))
    if features == "lanes":
        keep &= ground & (points[:,3]>=lane_intensity)
    return points[keep]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=Path('maps')/time.strftime('kk-city_%Y%m%d_%H%M%S'))
    p.add_argument('--status-port',type=int,default=9094)
    p.add_argument('--sensor-xyz',type=float,nargs=3,default=[1.066,-.005,1.535])
    p.add_argument('--sensor-rpy',type=float,nargs=3,default=[0,0,0])
    p.add_argument('--voxel',type=float,default=.20)
    p.add_argument('--max-points',type=int,default=300000)
    p.add_argument('--range',type=float,default=25.)
    p.add_argument('--ground-z',type=float,default=None,help='Ground height relative to vehicle origin; default estimates local ground')
    p.add_argument('--ground-band',type=float,default=.20)
    p.add_argument('--max-height',type=float,default=3.)
    p.add_argument('--lane-intensity',type=float,default=180.,help='Ground reflectivity candidate threshold, not lane classification')
    p.add_argument('--features',choices=['structures','lanes'],default='structures')
    p.add_argument('--scan-hz',type=float,default=2.)
    p.add_argument('--save-scans',action='store_true',help='Save filtered scans; off by default to reduce disk/CPU load')
    p.add_argument('--duration',type=float,default=0,help='0=until Ctrl+C')
    a=p.parse_args()
    if not .03<=a.voxel<=1 or a.max_points<1000 or a.duration<0 or not np.isfinite(a.sensor_xyz+a.sensor_rpy+[a.duration]).all():p.error('Invalid parameters')
    if not np.isfinite([a.range,0. if a.ground_z is None else a.ground_z,a.ground_band,a.max_height,a.lane_intensity,a.scan_hz]).all() or not (3<a.range<=100 and 0<a.ground_band<a.max_height and 0<a.scan_hz<=10 and 0<=a.lane_intensity<=255):p.error('Invalid filter parameters')
    import rclpy
    from sensor_msgs.msg import PointCloud2,PointField
    from sensor_msgs_py.point_cloud2 import read_points_numpy,create_cloud
    from std_msgs.msg import Header
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:sock.bind(('0.0.0.0',a.status_port))
    except OSError:p.error(f'Port {a.status_port} in use: close practice1/linetrack1 follow first.')
    sock.setblocking(False)
    try:a.output.mkdir(parents=True,exist_ok=False)
    except OSError as exc:sock.close();p.error(str(exc))
    (a.output/'scans').mkdir()
    rclpy.init();node=rclpy.create_node('morai_map_recorder')
    pub=node.create_publisher(PointCloud2,'/morai_mapping/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(['x','y','z','intensity'])]
    voxels={};origin=None;last=None;rx=0.;last_stamp=None;map_id=None;fault=None;count=0;skipped=0;latest=None;last_publish=0.;last_save=time.monotonic();last_log=0.;cloud_seen=0.
    raw=(a.output/'status.jsonl').open('w')
    manifest=(a.output/'scans.jsonl').open('w')
    def receive(msg):
        nonlocal latest,cloud_seen
        cloud_seen=time.monotonic();latest=(msg,cloud_seen)
    # Keep only newest scan; do not build a DDS backlog while saving/publishing.
    sensor_qos=QoSProfile(depth=1,reliability=qos_profile_sensor_data.reliability)
    sub=node.create_subscription(PointCloud2,'/velodyne_points',receive,sensor_qos)
    def snapshot():
        points=np.array(list(voxels.values()),dtype=np.float32).reshape(-1,4)
        save_pcd(a.output/'map.pcd',points)
        info={'map_name':'kk-city','vehicle':'2016_hyundai_ioniq','origin_xyz':None if origin is None else origin.tolist(),
              'sensor_xyz':a.sensor_xyz,'sensor_rpy_deg':a.sensor_rpy,'map_id':map_id,'scans':count,'skipped':skipped,
              'points':len(points),'fault':fault,'voxel_m':a.voxel,'frame':'morai_mapping',
              'filter':{'features':a.features,'range_m':a.range,'ground_z_m':a.ground_z,'ground_band_m':a.ground_band,
                        'max_height_m':a.max_height,'lane_intensity':a.lane_intensity,
                        'scan_hz':a.scan_hz,'save_filtered_scans':a.save_scans},
              'method':'nearest host receipt pose, max 0.15s difference; no deskew, no SLAM, no lane extraction'}
        (a.output/'metadata.json').write_text(json.dumps(info,indent=2))
        return points
    start=time.monotonic()
    last_process=-float('inf');input_points=0;kept_points=0
    print(f'Saving to {a.output.resolve()} | manual driving <= 5 km/h | Ctrl+C saves map',flush=True)
    try:
        while rclpy.ok() and (not a.duration or time.monotonic()-start<a.duration):
            for _ in range(200):
                try:packet,_=sock.recvfrom(4096)
                except BlockingIOError:break
                result=parse(packet)
                if result is None or result[3]==last_stamp:continue
                pose,speed,mid,stamp=result;now=time.monotonic()
                if map_id is not None and mid!=map_id:fault='MAP CHANGED: restart recording'
                if last is not None and np.linalg.norm(pose[:3]-last[0][:3])>max(2.,abs(speed)/3.6*(now-rx)+1.):fault='POSITION JUMP: restart recording'
                if origin is None:origin=pose[:3].copy();map_id=mid
                last=(pose,speed);rx=now;last_stamp=stamp
                raw.write(json.dumps({'host_monotonic':now,'sim_stamp':stamp,'pose_xyz_rpy_deg':pose.tolist(),'speed_kmh':speed,'map_id':mid})+'\n')
            rclpy.spin_once(node,timeout_sec=.01)
            now=time.monotonic()
            if latest is not None:
                msg,cloud_rx=latest;latest=None
                if now-last_process<1/a.scan_hz:continue
                last_process=now
                if fault or last is None or abs(cloud_rx-rx)>.15 or now-rx>.3 or abs(last[1])>5:
                    skipped+=1
                else:
                    pts=read_points_numpy(msg,field_names=['x','y','z','intensity'],skip_nans=True).reshape(-1,4)
                    pts=pts[np.isfinite(pts).all(axis=1)]
                    input_points=len(pts)
                    pts=filter_features(pts,last[0],np.array(a.sensor_xyz),a.sensor_rpy,
                                        a.range,a.ground_z,a.ground_band,a.max_height,a.lane_intensity,a.features)
                    kept_points=len(pts)
                    world=transform(pts,last[0],origin,np.array(a.sensor_xyz),a.sensor_rpy)
                    keys=np.floor(world[:,:3]/a.voxel).astype(np.int64)
                    _,indices=np.unique(keys,axis=0,return_index=True)
                    for i in indices:
                        key=tuple(keys[i])
                        if key not in voxels:
                            if len(voxels)>=a.max_points:fault='MAP SIZE LIMIT: finish and start another area';break
                            voxels[key]=world[i]
                    if a.save_scans:
                        np.savez(a.output/'scans'/f'{count:06d}.npz',points=pts,pose=last[0])
                    manifest.write(json.dumps({'scan':count,'cloud_stamp':[msg.header.stamp.sec,msg.header.stamp.nanosec],
                        'cloud_host_monotonic':cloud_rx,'pose_host_monotonic':rx,'pose_stamp':last_stamp})+'\n')
                    count+=1
            if now-last_publish>2:
                points=np.array(list(voxels.values()),dtype=np.float32).reshape(-1,4)
                header=Header(frame_id='morai_mapping',stamp=node.get_clock().now().to_msg())
                pub.publish(create_cloud(header,fields,points));last_publish=now
                raw.flush();manifest.flush()
            if now-last_save>30:snapshot();last_save=now
            if now-last_log>2:
                state=fault or ('WAIT STATUS' if now-rx>.3 else 'WAIT LIDAR' if now-cloud_seen>1 else 'SLOW DOWN' if last and abs(last[1])>5 else 'RECORDING')
                print(f'{state} | scans={count} points={len(voxels)} filter={input_points}->{kept_points} skipped={skipped}',flush=True);last_log=now
    except KeyboardInterrupt:pass
    finally:
        snapshot();raw.close();manifest.close();sock.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        print(f'Saved: {a.output.resolve()}/map.pcd ({count} scans)',flush=True)

if __name__=='__main__':main()
