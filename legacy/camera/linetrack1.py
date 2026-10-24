#!/usr/bin/env python3
"""MORAI 경로 기록/추종 (지도 탐색기가 아닌 기록한 전역 경로 추종).

같은 폴더의 practice1.py에서 검증한 UDP 프로토콜만 재사용한다.
python3 linetrack1.py record                 # Keyboard 모드로 수동 운전
python3 linetrack1.py follow                 # 경로/명령 미리보기
python3 linetrack1.py follow --drive          # 실제 MORAI 제어 송신
기본 경로: 이 파일 옆 route.csv. --route 다른이름.csv 로 별도 기록 가능.

상태: MORAI Ego Vehicle Status Destination 127.0.0.1:9094
제어: MORAI MoraiCmdController Host 127.0.0.1:9093
practice1.py는 종료해야 한다(9094 중복 수신 불가).
Q/ESC: 종료 및 주행 모드에서는 제동. SPACE: 일시정지, R: 재개.
장애물/신호등 인식 없음. 같은 맵의 경로 2m 이내에서 진행 방향을 맞출 것.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import socket
import struct
import time

import cv2
import numpy as np
from practice1 import ctrl_packet, parse_status


def angle_wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def load_route(path):
    with open(path, newline='') as f:
        rows=list(csv.DictReader(f))
    if len(rows)<5:
        raise ValueError('최소 5개 경유점이 필요합니다.')
    data=np.array([[float(r[k]) for k in ('x','y','yaw','map_id')] for r in rows])
    if not np.isfinite(data).all():
        raise ValueError('유효하지 않은 좌표입니다.')
    if len(np.unique(data[:,3]))!=1:
        raise ValueError('서로 다른 맵이 포함된 경로입니다.')
    distances=np.linalg.norm(np.diff(data[:,:2],axis=0),axis=1)
    if np.any(distances>3):
        raise ValueError('3m 이상 끊어진 경로입니다. 다시 기록하세요.')
    data=data[np.r_[True,distances>.02]]
    if len(data)<5:
        raise ValueError('중복 좌표를 제외하면 경로가 너무 짧습니다.')
    if np.linalg.norm(np.diff(data[:,:2],axis=0),axis=1).sum()<3:
        raise ValueError('3m 이상의 경로를 기록하세요.')
    return data


class Follower:
    def __init__(self, route, speed=5, wheelbase=2.7, max_steer=36.25, sign=-1):
        self.route=route;self.xy=route[:,:2]
        self.lengths=np.linalg.norm(np.diff(self.xy,axis=0),axis=1)
        self.arc=np.r_[0,np.cumsum(self.lengths)]
        self.progress=0.;self.speed=speed;self.wheelbase=wheelbase
        self.max_steer=math.radians(max_steer);self.sign=sign
        self.started=False;self.done=False;self.fault=False;self.steer=0.
        self.reason='WAIT';self.target=self.xy[0].copy();self.cross_track=0.
        self.last_position=None

    def stop(self, reason):
        self.reason=reason
        return 0.,0.,True

    def command(self, pose, map_id, dt):
        if self.done:return self.stop('FINISHED')
        if self.fault:return self.stop('FAULT: reposition near route and restart')
        if map_id!=int(self.route[0,3]):return self.stop('WRONG MAP')
        if not self.started:
            # 처음 한 번만 전체 경로에서 방향이 맞는 최근접 선분에 진입한다.
            vectors=np.diff(self.xy,axis=0)
            t=np.clip(np.sum((pose[:2]-self.xy[:-1])*vectors,axis=1)
                      /self.lengths**2,0,1)
            projections=self.xy[:-1]+t[:,None]*vectors
            distance=np.linalg.norm(projections-pose[:2],axis=1)
            heading=np.arctan2(vectors[:,1],vectors[:,0])
            error=np.abs(angle_wrap(heading-pose[2]))
            candidates=np.flatnonzero((distance<=2)&(error<=math.radians(45)))
            if not len(candidates):
                if distance.min()>2:
                    return self.stop(f'ROUTE {distance.min():.1f}m away (need <=2m)')
                return self.stop('Align with route direction (within 45deg)')
            # 겹치는 구간은 방향도 비교하고, 동점이면 먼저 기록한 구간을 선택한다.
            scores=distance[candidates]+.5*error[candidates]
            index=int(candidates[np.argmin(scores)])
            self.progress=float(self.arc[index]+t[index]*self.lengths[index])
            self.target=projections[index].copy()
            self.started=True
        if self.last_position is not None:
            if np.linalg.norm(pose[:2]-self.last_position)>max(2,abs(pose[3])*dt+1):
                self.fault=True;return self.stop('Position jumped')
        self.last_position=pose[:2].copy()
        # 진행도 주변 선분만 탐색. 교차로에서 경로 뒤쪽 구간으로 건너뛰지 않는다.
        start=max(0,int(np.searchsorted(self.arc,self.progress))-2)
        limit=self.progress+max(2,abs(pose[3])*dt+1)
        end=min(len(self.lengths),int(np.searchsorted(self.arc,limit))+1)
        a=self.xy[start:end];v=self.xy[start+1:end+1]-a
        t=np.clip(np.sum((pose[:2]-a)*v,axis=1)/np.sum(v*v,axis=1),0,1)
        projections=a+t[:,None]*v
        distances=np.linalg.norm(projections-pose[:2],axis=1)
        j=int(np.argmin(distances));self.cross_track=float(distances[j])
        if self.cross_track>2.0:
            self.fault=True;return self.stop('Off route >2m')
        candidate=self.arc[start+j]+t[j]*self.lengths[start+j]
        self.progress=max(self.progress,min(candidate,limit))
        remaining=self.arc[-1]-self.progress
        if remaining<.65 and np.linalg.norm(self.xy[-1]-pose[:2])<.8:
            self.done=True;return self.stop('FINISHED')
        lookahead=max(2.,2.+abs(pose[3])*.8)
        target_s=min(self.arc[-1],self.progress+lookahead)
        self.target=np.array([np.interp(target_s,self.arc,self.xy[:,i]) for i in (0,1)])
        delta=self.target-pose[:2];c=math.cos(pose[2]);s=math.sin(pose[2])
        tx=c*delta[0]+s*delta[1];ty=-s*delta[0]+c*delta[1]
        if tx<=.1:
            self.fault=True;return self.stop('Target behind vehicle')
        alpha=math.atan2(2*self.wheelbase*ty,tx*tx+ty*ty)
        desired=float(np.clip(self.sign*alpha/self.max_steer,-.6,.6))
        self.steer=float(np.clip(desired,self.steer-.7*dt,self.steer+.7*dt))
        # 곡선과 종점 부근 감속. 마지막 구간에서 영구 정체하지 않도록 최저 0.8km/h.
        speed=min(self.speed/(1+3*abs(self.steer)),max(.8,remaining*1.5))
        self.reason='TRACK'
        return speed,self.steer,False


def draw(points, pose, follower, lines):
    canvas=np.zeros((700,900,3),np.uint8)
    for i,line in enumerate(lines):
        cv2.putText(canvas,line,(15,28+i*28),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,255),1)
    pts=np.asarray(points,dtype=float).reshape(-1,2)
    if pose is not None:pts=np.vstack((pts,pose[:2]))
    if len(pts):
        lo=pts.min(axis=0);hi=pts.max(axis=0);span=np.maximum(hi-lo,1)
        scale=min(840/span[0],460/span[1]);origin=(lo+hi)/2
        def screen(p):
            q=(np.asarray(p)-origin)*scale
            return tuple(np.rint([450+q[0],450-q[1]]).astype(int))
        if len(points)>1:
            cv2.polylines(canvas,[np.array([screen(p) for p in points])],False,(220,220,220),2)
            cv2.circle(canvas,screen(points[0]),6,(0,255,0),-1)
            cv2.circle(canvas,screen(points[-1]),6,(0,0,255),-1)
        if pose is not None:
            x,y=screen(pose[:2]);cv2.circle(canvas,(x,y),6,(0,255,255),-1)
            cv2.arrowedLine(canvas,(x,y),(int(x+20*math.cos(pose[2])),int(y-20*math.sin(pose[2]))),(0,255,255),2)
        if follower is not None:cv2.circle(canvas,screen(follower.target),5,(255,150,0),-1)
    return canvas


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('mode',choices=['record','follow'])
    parser.add_argument('--route',type=Path,default=Path(__file__).with_name('route.csv'))
    parser.add_argument('--drive',action='store_true',help='follow에서 실제 제어 송신')
    parser.add_argument('--rviz',action='store_true',help='RViz 경로/차량 위치 표시')
    parser.add_argument('--ros-only',action='store_true',help='ROS 토픽 발행만 수행 (RViz 창 없음)')
    parser.add_argument('--headless',action='store_true',help='OpenCV 창 없이 실행, Ctrl+C로 종료')
    parser.add_argument('--map-name',default='unknown',help='녹화한 MORAI 맵 이름')
    parser.add_argument('--status-port',type=int,default=9094)
    parser.add_argument('--ctrl-port',type=int,default=9093)
    parser.add_argument('--sim-ip',default='127.0.0.1')
    parser.add_argument('--spacing',type=float,default=.5,help='기록 간격(m)')
    parser.add_argument('--speed',type=float,default=5,help='최대 목표 속도(km/h)')
    parser.add_argument('--wheelbase',type=float,default=2.7)
    parser.add_argument('--max-steer-deg',type=float,default=36.25)
    parser.add_argument('--steer-sign',type=int,choices=[-1,1],default=-1)
    args=parser.parse_args(argv)
    if args.mode=='record' and args.drive:parser.error('record는 제어를 송신하지 않습니다.')
    if not .1<=args.spacing<=1 or not 0<args.speed<=10 or args.wheelbase<=0 or args.max_steer_deg<=0:
        parser.error('spacing 0.1~1m, speed 0~10km/h 및 양수 차량 치수를 사용하세요.')
    route=None;follower=None
    if args.mode=='follow':
        try:route=load_route(args.route)
        except (OSError,ValueError,KeyError) as e:parser.error(str(e))
        follower=Follower(route,args.speed,args.wheelbase,args.max_steer_deg,args.steer_sign)
    elif args.route.exists():
        parser.error('이미 경로 파일이 있습니다. --route 새파일.csv 를 지정하세요(덮어쓰기 방지).')
    viewer=None
    if args.rviz or args.ros_only:
        try:
            from route_rviz import RouteView
            viewer=RouteView(open_window=args.rviz)
        except (ImportError, OSError) as exc:
            parser.error(f'ROS/RViz 실행 실패: {exc}. practice1.py record/follow 명령을 사용하세요.')
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sender=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:sock.bind(('0.0.0.0',args.status_port))
    except OSError as e:
        if viewer is not None:viewer.close()
        sock.close();sender.close();parser.error(f'{e}: practice1.py 등 기존 상태 수신 프로그램을 먼저 종료하세요.')
    sock.setblocking(False)
    output=None;writer=None;points=[];last_saved=None;pose=None;map_id=None;record_map=None
    last_rx=-1e9;stamp=None;sequence=0;recorded_seq=-1;paused=False;record_fault=False
    now=time.monotonic();last_tick=now;last_draw=now;last_log=now;speed=steer=0.;reason='WAIT STATUS'
    try:
        if args.mode=='record':
            output=open(args.route,'x',newline='');writer=csv.writer(output)
            writer.writerow(['x','y','yaw','map_id']);output.flush()
        print(f'{args.mode.upper()} {"DRIVE" if args.drive else "NO CONTROL"} | {args.route}',flush=True)
        print('Q: 종료 / SPACE: 일시정지 / R: 재개. record는 MORAI Keyboard 모드 사용.',flush=True)
        while True:
            for _ in range(100):
                try:packet,_=sock.recvfrom(4096)
                except BlockingIOError:break
                sample=parse_status(packet)
                if sample is None or packet[27:35]==stamp:continue
                stamp=packet[27:35];pose=sample;map_id=struct.unpack_from('<i',packet,41)[0]
                last_rx=time.monotonic();sequence+=1
            now=time.monotonic();fresh=pose is not None and now-last_rx<.3
            if args.mode=='record' and fresh and sequence!=recorded_seq:
                recorded_seq=sequence
                if record_map is None:record_map=map_id
                distance=0 if last_saved is None else float(np.linalg.norm(pose[:2]-last_saved[:2]))
                if map_id!=record_map or (last_saved is not None and distance>3):
                    record_fault=True
                if not paused and not record_fault:
                    if last_saved is None or distance>=args.spacing:
                        if pose[3]<-.05:
                            record_fault=True
                        else:
                            writer.writerow([f'{pose[0]:.6f}',f'{pose[1]:.6f}',f'{pose[2]:.8f}',map_id]);output.flush()
                            points.append(pose[:2].copy());last_saved=pose.copy()
                reason='RECORD FAULT: jump/map/reverse; end and inspect route' if record_fault else ('PAUSED' if paused else 'RECORDING')
            if now-last_tick>=.05:
                dt=min(now-last_tick,.2);last_tick=now
                speed=steer=0.;stop=True
                if not fresh:reason='STOP: STATUS MISSING'
                elif paused:reason='PAUSED'
                elif follower is not None:
                    speed,steer,stop=follower.command(pose,map_id,dt);reason=follower.reason
                if args.drive:
                    sender.sendto(ctrl_packet(speed,steer,stop),(args.sim_ip,args.ctrl_port))
            if now-last_draw>=.1:
                last_draw=now
                display=points if route is None else route[:,:2]
                details=f'points {len(points)}' if follower is None else f'progress {follower.progress:.1f}/{follower.arc[-1]:.1f}m | error {follower.cross_track:.2f}m'
                actual=0 if pose is None else pose[3]*3.6
                lines=[f'{args.mode.upper()} | {"DRIVE" if args.drive else "NO CONTROL"} | {reason}',
                       f'status {"OK" if fresh else "MISSING"} | actual {actual:.1f} target {speed:.1f}km/h | steer {steer:+.3f}',
                       (f'POSITION X={pose[0]:.2f}m  Y={pose[1]:.2f}m  Yaw={math.degrees(pose[2]):.2f}deg'
                        + (' [STALE]' if not fresh else '') if pose is not None else 'POSITION: waiting for status'),
                       details,
                       ('JOIN: within 2m of route, heading within 45deg'
                        if route is not None else 'Green: start / Red: end / Yellow: car'),
                       'SPACE pause | R resume | Q quit']
                if not args.headless:
                    cv2.imshow('linetrack1 - route',draw(display,pose,follower,lines))
                if viewer is not None:
                    viewer.update(display,pose,None if follower is None else follower.target,
                                  fresh,f'{reason} | {actual:.1f} km/h')
            if now-last_log>3:
                last_log=now;print(f'{reason} | target={speed:.1f}km/h',flush=True)
            key=-1 if args.headless else cv2.waitKey(1)&255
            if key in (27,ord('q')):break
            if key==32:paused=True
            if key==ord('r'):paused=False
            time.sleep(.002)
    except KeyboardInterrupt:pass
    finally:
        try:
            if args.drive:
                for _ in range(10):
                    sender.sendto(ctrl_packet(0,0,True),(args.sim_ip,args.ctrl_port));time.sleep(.02)
        finally:
            if output is not None:
                output.flush();os.fsync(output.fileno());output.close()
                print(f'저장 완료: {args.route}, {len(points)} points',flush=True)
                metadata={'map_name':args.map_name,'map_id':record_map,'points':len(points),
                          'spacing_m':args.spacing,'coordinates':'MORAI status XY metres, yaw radians',
                          'record_fault':record_fault,'created_local':time.strftime('%Y-%m-%dT%H:%M:%S')}
                with args.route.with_suffix(args.route.suffix+'.json').open('w') as meta:
                    json.dump(metadata,meta,ensure_ascii=False,indent=2)
            sock.close();sender.close();cv2.destroyAllWindows()
            if viewer is not None:viewer.close()


if __name__=='__main__':main()
