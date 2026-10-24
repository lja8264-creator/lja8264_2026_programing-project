#!/usr/bin/env python3
"""MORAI 차선 추종 및 Autoware 글로벌 경로 계획 실행기.

python3 practice1.py                     # 화면/명령 미리보기 (송신 없음)
python3 practice1.py --drive --ctrl-port 9093 --status-port 9094
python3 practice1.py autoware --goal X Y Z YAW_DEG
python3 practice1.py autoware --waypoint X Y Z YAW_DEG --goal X Y Z YAW_DEG

autoware 모드: 공식 AD API로 Mission Planner에 경로를 요청한다.
Autoware, Lanelet2 지도, localization, AD API가 별도로 실행되어야 한다.
좌표는 Autoware map 기준이다. MORAI 좌표와의 변환/정합이 먼저 필요하다.
이 모드는 카메라/UDP 제어를 실행하지 않으며 차를 자동으로 출발시키지 않는다.

MORAI 설정:
 Camera UDP Destination: 127.0.0.1:9092 (기존 viewer 종료 필요)
 Ego Ctrl Cmd / MoraiCmdController UDP Host: 127.0.0.1:9093
 Ego Vehicle Status UDP Destination: 127.0.0.1:9094 (Host는 다른 포트)
 외부 제어 모드 / 평평한 도로 / 아래 카메라 보정값과 실제 센서 설정 일치 필요.
 Q/ESC: 종료 및 브레이크. SPACE: 정지 잠금, R: 재개 대기.
 장애물/신호등/교차로 경로 선택은 구현하지 않은 시뮬레이터 연습 코드.
 프로토콜: https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/24.R2/udp-1
"""
import argparse
import math
import socket
import struct
import time
import sys
import importlib.util
import os
import subprocess
from pathlib import Path
from contextlib import ExitStack

import cv2
import numpy as np
from linedetect_opencv import CameraReceiver, LaneDetector, BEV_CALIBRATION_X, ROAD_HEIGHT_RATIO


class Detector(LaneDetector):
    def search(self, binary):
        self.fits, debug = super().search(binary)
        return self.fits, debug


def ctrl_packet(speed, steer, stop=False):
    # MORAI Ego Ctrl Cmd: mode, gear, longCmdType, velocity, acceleration,
    # accel pedal, brake pedal, normalized steering. Little endian.
    payload = struct.pack('<BBBfffff', 2, 4, 1 if stop else 2,
                          max(0.0, speed), 0.0, 0.0, 1.0 if stop else 0.0,
                          float(np.clip(steer, -1, 1)))
    return b'#MoraiCtrlCmd$' + struct.pack('<I', len(payload)) + bytes(12) + payload + b'\r\n'


def parse_status(packet):
    # 구버전 181바이트와 26.R1의 245바이트 지원. 위치/속도/yaw 오프셋은 동일.
    # https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/udp-1
    if len(packet) not in (181, 245) or not packet.startswith(b'#MoraiInfo$') or packet[-2:] != b'\r\n':
        return None
    if struct.unpack_from('<I', packet, 11)[0] != len(packet) - 29:
        return None
    speed = struct.unpack_from('<f', packet, 37)[0] / 3.6
    x, y = struct.unpack_from('<ff', packet, 77)
    yaw = math.radians(struct.unpack_from('<f', packet, 97)[0])
    if not np.isfinite([speed, x, y, yaw]).all() or abs(speed) > 100:
        return None
    return np.array([x, y, yaw, speed])


def rotation(yaw):
    return np.array([[math.cos(yaw), -math.sin(yaw)],
                     [math.sin(yaw), math.cos(yaw)]])


class Controller:
    def __init__(self, args):
        self.args = args
        self.width = None
        self.width_time = -1e9
        self.path_world = None
        self.path_time = -1e9
        self.good_frames = 0
        self.last_center = None
        self.last_steer = 0.0
        self.halted = False
        self.ready = False
        self.state = 'WAIT'
        self.reason = 'Waiting for lanes'
        self.distance_scale = 1.0
        self.scale_samples = []
        self.scale_ready = False

    def ground_lane(self, fit, h, w):
        if fit is None:
            return None
        coef, lo, hi = fit
        if hi-lo < h*0.3:
            return None
        ys = np.linspace(lo, hi, 60)
        xs = np.polyval(coef, ys/(h-1))
        src = np.column_stack((BEV_CALIBRATION_X*(w-1),
                               [h-round(h*ROAD_HEIGHT_RATIO)]*2 + [h-1]*2)).astype(np.float32)
        dst = np.float32([[w*.2,0],[w*.8,0],[w*.8,h-1],[w*.2,h-1]])
        uv = cv2.perspectiveTransform(np.column_stack((xs,ys)).astype(np.float32)[None],
                                      cv2.getPerspectiveTransform(dst,src))[0]
        # 平坦 도로의 pinhole 투영. 카메라 x=앞, y=왼쪽, z=위.
        f = w/(2*math.tan(math.radians(self.args.fov)/2))
        vertical = (uv[:,1]-h/2)/f
        pitch = math.radians(self.args.pitch_down)
        down = math.sin(pitch)+vertical*math.cos(pitch)
        forward = math.cos(pitch)-vertical*math.sin(pitch)
        valid = down > .02
        scale = self.args.camera_height * self.distance_scale / np.maximum(down,.02)
        x = self.args.camera_forward + scale*forward
        y = self.args.camera_left - scale*(uv[:,0]-w/2)/f
        valid &= (x > .3) & (x < 30) & (np.abs(y) < 12)
        if valid.sum() < 15:
            return None
        pts = np.column_stack((x[valid],y[valid]));pts=pts[np.argsort(pts[:,0])]
        return pts

    def observe(self, fits, shape, pose, now):
        h,w=shape[:2]
        lanes=[self.ground_lane(f,h,w) for f in fits]
        center=None; state='LOST'
        self.reason = 'Need both lanes to start'
        if all(p is not None for p in lanes):
            left,right=lanes
            lo=max(left[0,0],right[0,0]); hi=min(left[-1,0],right[-1,0])
            if hi-lo > .5:
                x=np.linspace(lo,hi,40)
                ly=np.interp(x,left[:,0],left[:,1]);ry=np.interp(x,right[:,0],right[:,1])
                widths=ly-ry
                if not self.scale_ready:
                    measured=float(np.median(widths))
                    # 직선 구간에 정지한 상태에서만 한 번 보정한다.
                    stable=(abs(pose[3]) < .2 and .6 < measured < 6
                            and np.ptp(widths) < measured*.15
                            and abs(ly[-1]-ly[0]) < .25
                            and abs(ry[-1]-ry[0]) < .25)
                    if stable:
                        self.scale_samples.append(measured)
                        self.scale_samples=self.scale_samples[-15:]
                    else:
                        self.scale_samples=[]
                    self.state='CALIBRATING'
                    self.reason=f'Width calibration {len(self.scale_samples)}/15: stop on straight lane'
                    if len(self.scale_samples)==15:
                        samples=np.array(self.scale_samples)
                        if np.ptp(samples) < np.median(samples)*.05:
                            self.distance_scale=self.args.lane_width/float(np.median(samples))
                            self.scale_ready=True
                            print(f'거리 축척 보정: x{self.distance_scale:.3f}, '
                                  f'기준 차로 폭 {self.args.lane_width:.2f}m',flush=True)
                        else:
                            self.scale_samples=[]
                    return
                self.reason = f'Lane width {widths.min():.2f}-{widths.max():.2f}m (need 2.3-4.8m)'
                if np.all((widths>2.3)&(widths<4.8)) and np.ptp(widths)<1.0:
                    center=np.column_stack((x,(ly+ry)/2));state='TRACK'
                    measured=float(np.median(widths))
                    self.width=measured if self.width is None else .9*self.width+.1*measured
                    self.width_time=now
                    self.reason = 'Lane geometry OK'
            else:
                self.reason = 'Lane overlap too short'
        elif any(p is not None for p in lanes) and self.width is not None and now-self.width_time<2:
            side=0 if lanes[0] is not None else 1
            lane=lanes[side]; dx=np.gradient(lane[:,0]);dy=np.gradient(lane[:,1])
            norm=np.maximum(np.hypot(dx,dy),1e-6)
            # 차선 접선의 수직 방향으로 폭의 절반 이동.
            normal=np.column_stack((-dy/norm,dx/norm))
            center=lane+normal*(self.width/2)*(-1 if side==0 else 1)
            center=center[np.argsort(center[:,0])];state='SINGLE'
            self.reason = 'Single lane estimate'
        if center is not None:
            world=center @ rotation(pose[2]).T + pose[:2]
            # 급격히 다른 경로는 추종하지 않는다. 정상 프레임 연속 확보 후 복귀.
            if self.last_center is not None and now-self.path_time<.5:
                old=(self.last_center-pose[:2]) @ rotation(pose[2])
                xx=max(center[0,0],old[0,0])
                if xx<min(center[-1,0],old[-1,0]):
                    if abs(np.interp(xx,center[:,0],center[:,1])-np.interp(xx,old[:,0],old[:,1]))>.7:
                        self.good_frames=0;self.state='REJECT';self.reason='Path jumped >0.7m';return
            self.good_frames+=1
            if self.good_frames >= 5 and state == 'TRACK':
                self.ready = True
            # 처음 출발/정지 복귀는 양쪽 차선으로만 허용.
            if self.path_world is None and state!='TRACK':
                self.good_frames=0;return
            self.path_world=world;self.last_center=world.copy();self.path_time=now
            self.state=state
        else:
            if not self.scale_ready:
                self.scale_samples=[]
            self.good_frames=0;self.state='LOST'

    def command(self, pose, now, frame_age, status_age, dt):
        if self.halted or pose is None or status_age>.3 or frame_age>.3:
            self.reason = 'SPACE stop locked' if self.halted else 'Camera/status timeout'
            self.state='STOP: stream';self.path_world=None;self.good_frames=0
            self.ready=False
            return 0.0,0.0,True
        age=now-self.path_time
        if not self.scale_ready:
            self.state='CALIBRATING';self.ready=False
            return 0.0,0.0,True
        if self.path_world is None or age>.6:
            self.state='STOP: lane';self.path_world=None;self.good_frames=0
            self.ready=False
            return 0.0,0.0,True
        if not self.ready:
            self.reason = f'Waiting for stable lanes: {self.good_frames}/5'
            return 0.0,0.0,True
        local=(self.path_world-pose[:2]) @ rotation(pose[2])
        local=local[local[:,0]>.5]
        if len(local)<3:
            self.path_world=None;return 0.0,0.0,True
        lookahead=max(3.0,abs(pose[3])*.8+2)
        target=local[np.argmin(np.abs(np.hypot(local[:,0],local[:,1])-lookahead))]
        angle=math.atan2(2*self.args.wheelbase*target[1],float(target@target))
        steer=self.args.steer_sign*angle/math.radians(self.args.max_steer_deg)
        steer=float(np.clip(steer,-.5,.5))
        steer=float(np.clip(steer,self.last_steer-.6*dt,self.last_steer+.6*dt));self.last_steer=steer
        speed=self.args.speed if self.state=='TRACK' else min(3.0,self.args.speed)
        speed/=1+3*abs(steer)
        if self.state in ('LOST','REJECT'):
            self.state='COAST';speed=min(speed,2.0)*max(0,1-age/.6)
        if self.state=='COAST':speed=min(speed,2.0)*max(0,1-age/.6)
        return speed,steer,False


def main():
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--drive',action='store_true',help='실제로 MORAI 제어 패킷 송신')
    parser.add_argument('--camera-port',type=int,default=9092)
    parser.add_argument('--ctrl-port',type=int,default=9093)
    parser.add_argument('--status-port',type=int,default=9094)
    parser.add_argument('--sim-ip',default='127.0.0.1')
    parser.add_argument('--speed',type=float,default=5,help='정상 목표 속도 km/h (최대 10)')
    parser.add_argument('--lane-width',type=float,default=3.33,
                        help='정지한 직선 구간의 실제 좌우 차선 간 폭(m), 축척 초기 보정용')
    parser.add_argument('--camera-height',type=float,default=.31,
                        help='도로 표면부터 카메라 광학 중심까지 실제 높이(m). 센서 로컬 z와 다를 수 있음')
    parser.add_argument('--camera-forward',type=float,default=3.698)
    parser.add_argument('--camera-left',type=float,default=-.004)
    parser.add_argument('--pitch-down',type=float,default=0)
    parser.add_argument('--fov',type=float,default=90,help='수평 FOV degrees')
    parser.add_argument('--wheelbase',type=float,default=2.7)
    parser.add_argument('--max-steer-deg',type=float,default=36.25)
    parser.add_argument('--steer-sign',type=int,choices=(-1,1),default=-1,
                        help='양수=우조향인 MORAI UDP 기준 -1')
    args=parser.parse_args()
    if not 0<args.speed<=10 or not 1<args.fov<179 or args.camera_height<=0 or args.wheelbase<=0 or args.max_steer_deg<=0 or not 2.3<args.lane_width<4.8:
        parser.error('속도(0~10), FOV, 카메라 높이 및 차량 치수를 확인하세요.')
    control=Controller(args);decoder=CameraReceiver();detector=Detector()
    pose=None;last_status=last_frame=-1e9;last_tick=time.monotonic()
    latest=None;sequence=processed=0
    last_bad_status_log=-1e9
    with ExitStack() as stack:
        camera=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
        status=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
        sender=stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
        try:
            camera.bind(('0.0.0.0',args.camera_port));status.bind(('0.0.0.0',args.status_port))
        except OSError as exc:
            parser.exit(1,f'{exc}\n기존 linedetect 프로그램을 Q로 종료하고 포트를 확인하세요.\n')
        camera.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,4*1024*1024)
        camera.setblocking(False);status.setblocking(False)
        print('DRIVE' if args.drive else 'PREVIEW (제어 송신 없음)',flush=True)
        print('카메라/차량 상태 대기. SPACE: 정지, R: 복귀, Q: 종료',flush=True)
        canvas=np.zeros((285,900,3),np.uint8)
        try:
            while True:
                # 최대 패킷 수를 제한하여 카메라 폭주에도 정지/제어 주기 유지.
                for _ in range(100):
                    try:packet,_=camera.recvfrom(65535)
                    except BlockingIOError:break
                    frame=decoder.feed(packet)
                    if frame is not None:
                        if latest is None:
                            print(f'카메라 연결: {frame.shape[1]}x{frame.shape[0]}',flush=True)
                        latest=frame;sequence+=1;last_frame=time.monotonic()
                for _ in range(100):
                    try:packet,_=status.recvfrom(2048)
                    except BlockingIOError:break
                    sample=parse_status(packet)
                    if sample is None and time.monotonic()-last_bad_status_log>5:
                        print(f'상태 패킷 해석 실패: 길이={len(packet)}, '
                              f'헤더={packet[:11]!r}. 차량 상태 메시지/버전을 확인하세요.',flush=True)
                        last_bad_status_log=time.monotonic()
                    if sample is not None:
                        if pose is None:print('Ego Vehicle Status 연결됨',flush=True)
                        pose=sample;last_status=time.monotonic()
                now=time.monotonic()
                if latest is not None and processed!=sequence:
                    view,debug=detector.process(latest);processed=sequence
                    if pose is not None and now-last_status<.3:
                        control.observe(detector.fits,latest.shape,pose,now)
                    cv2.imshow('practice1 - lanes',view);cv2.imshow('practice1 - bird eye',debug)
                if now-last_tick>=.05:
                    dt=min(now-last_tick,.2);last_tick=now
                    speed,steer,stop=control.command(pose,now,now-last_frame,now-last_status,dt)
                    if args.drive:sender.sendto(ctrl_packet(speed,steer,stop),(args.sim_ip,args.ctrl_port))
                    canvas[:]=0
                    for i,line in enumerate([('DRIVE' if args.drive else 'PREVIEW')+' | '+control.state,
                                             f'target {speed:.1f} km/h | steering {steer:+.3f}',
                                             f'camera {"OK" if now-last_frame<.3 else "MISSING"} / status {"OK" if now-last_status<.3 else "MISSING"}',
                                             control.reason,
                                             'SPACE: STOP   R: resume   Q: quit']):
                        cv2.putText(canvas,line,(15,40+i*45),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,255),1)
                    cv2.imshow('practice1 - control',canvas)
                key=cv2.waitKey(1)&255
                if key in (27,ord('q')):break
                if key==32:control.halted=True
                if key==ord('r'):
                    control.halted=False;control.path_world=None;control.good_frames=0;control.ready=False
                time.sleep(.002)
        except KeyboardInterrupt:
            pass
        finally:
            if args.drive:
                for _ in range(10):
                    sender.sendto(ctrl_packet(0,0,True),(args.sim_ip,args.ctrl_port));time.sleep(.02)
            cv2.destroyAllWindows()


def autoware_global_plan(argv):
    """공식 SetRoutePoints 클라이언트 재사용. 탐색은 실제 Autoware에서 수행.

    동일 구현을 ROS 패키지와 이 파일에서 실행하여 API 처리가 달라지는 것을 방지.
    카메라 수신기와 Controller를 만들지 않으므로 기존 UDP 수신과 충돌하지 않는다.
    """
    root = Path(__file__).resolve().parents[2]
    runtime_env = root / 'autoware_runtime' / 'env.sh'
    if runtime_env.is_file() and os.environ.get('MORAI_AUTOWARE_ENV') != str(runtime_env):
        # Pass paths/arguments separately: goal values never become shell code.
        env = os.environ.copy()
        env['MORAI_AUTOWARE_ENV'] = str(runtime_env)
        return subprocess.call(
            ['bash', '-c', 'source "$1" || exit; shift; exec /usr/bin/python3 "$@"',
             'morai-autoware', str(runtime_env), str(Path(__file__).resolve()),
             'autoware', *argv], env=env)
    source = (root / 'autoware_ws' / 'src' /
              'morai_global_planner' / 'morai_global_planner' / 'plan_route.py')
    if not source.is_file():
        print(f'Autoware 경로 요청 모듈이 없습니다: {source}', file=sys.stderr)
        return 2
    spec = importlib.util.spec_from_file_location('morai_autoware_route_client', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.main(argv)


if __name__=='__main__':
    if len(sys.argv) > 1 and sys.argv[1] in ('record', 'follow'):
        if ('--rviz' in sys.argv or '--ros-only' in sys.argv) and os.environ.get('MORAI_ROUTE_ROS') != '1':
            env = os.environ.copy(); env['MORAI_ROUTE_ROS'] = '1'
            raise SystemExit(subprocess.call(
                ['bash', '-c', 'source /opt/ros/jazzy/setup.bash || exit; exec /usr/bin/python3 "$@"',
                 'morai-route', str(Path(__file__).resolve()), *sys.argv[1:]], env=env))
        from linetrack1 import main as route_main
        raise SystemExit(route_main(sys.argv[1:]))
    if len(sys.argv) > 1 and sys.argv[1] == 'autoware':
        raise SystemExit(autoware_global_plan(sys.argv[2:]))
    main()
