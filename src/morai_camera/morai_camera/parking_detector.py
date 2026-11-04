"""Read-only ROS adapter for camera parking markings from parking_sensor_last."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .parking_core import load_cameras, GroundView, EvidenceTracker, marking_candidates
from .parking_tracking import GroundMotionTracker
from .parking_selection import NearestSlotSelector


def draw_polygon(image, points, observed, color):
    points = np.rint(points).astype(int)
    for i in range(4):
        a, b = points[i], points[(i+1)%4]
        if observed[i]:
            cv2.line(image, tuple(a), tuple(b), color, 2, cv2.LINE_AA)
        else:
            for t in np.arange(0., 1., .15):
                p = np.rint(a+(b-a)*t).astype(int)
                q = np.rint(a+(b-a)*min(t+.07,1.)).astype(int)
                cv2.line(image, tuple(p), tuple(q), color, 1, cv2.LINE_AA)


class ParkingDetector(Node):
    def __init__(self, sensor_file, display=True, output_dir=None):
        super().__init__('parking_marking_detector')
        cv2.setNumThreads(1)
        self.sensor_file = str(Path(sensor_file).resolve())
        self.sensor_sha256 = hashlib.sha256(Path(sensor_file).read_bytes()).hexdigest()
        models = load_cameras(sensor_file)
        self.bridge = CvBridge()
        self.display = display
        self.output_dir = Path(output_dir) if output_dir else None
        if self.output_dir:
            self.output_dir.mkdir(parents=True, exist_ok=True)
        self.started = time.monotonic()
        self.last_report = self.last_snapshot = 0.
        self.window = 'Parking recognition - parking_sensor_last'
        self.latest_ms = 0.
        self.selector = NearestSlotSelector()
        self.target_preview = self.selector.empty()
        self.streams = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        for name in ('right','left','rear_mount','front','front_original'):
            if name not in models:
                continue
            stream = dict(model=models[name],ground=GroundView(models[name]), tracker=EvidenceTracker(),
                motion=GroundMotionTracker(), motion_status='WAITING',
                latest=None, received=None, processed_stamp=None, slots=[], overlay=None, bev=None,
                base_overlay=None,
                frames=0, rejected=0, error=None, input_age=None, frame_id=None)
            self.streams[name] = stream
            stream['subscription'] = self.create_subscription(Image,
                f'/parking/camera/{name}/image_raw', lambda m,s=stream:self.receive(s,m), qos)
        self.publisher = self.create_publisher(String, '/parking/slots', 1)
        self.status_publisher = self.create_publisher(String, '/parking/recognition_status', 1)
        self.target_publisher = self.create_publisher(String, '/parking/target_preview', 1)
        self.image_publisher = self.create_publisher(Image, '/parking/recognition/image_raw', qos)
        if display:
            cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(self.window,1290,760)
        self.create_timer(.2,self.process)
        self.get_logger().info(f'Camera markings only; sensor={self.sensor_file}; no vehicle command publishers')

    def receive(self, stream, msg):
        # One latest message per camera. Reception of duplicates cannot extend evidence freshness.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        old = stream['latest']
        if old is not None:
            previous = old.header.stamp.sec + old.header.stamp.nanosec*1e-9
            if stamp == previous:
                return
        stream.update(latest=msg,received=time.monotonic())

    def invalidate(self, stream, reason):
        stream['tracker'].reset()
        stream['motion'].reset()
        stream.update(slots=[],error=reason,overlay=None,base_overlay=None,bev=None,motion_status=reason)

    def process(self):
        begin = time.perf_counter()
        now_mono = time.monotonic()
        now = self.get_clock().now().nanoseconds*1e-9
        for name,s in self.streams.items():
            msg = s['latest']
            if msg is None or now_mono-s['received'] > .6:
                self.invalidate(s,'WAITING_FOR_CAMERA' if msg is None else 'STALE_CAMERA')
                continue
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            s['input_age'] = now-stamp
            if now-stamp > .6 or stamp-now > .1:
                self.invalidate(s,'STALE_OR_FUTURE_STAMP')
                continue
            if s['processed_stamp'] == stamp:
                continue
            s['processed_stamp'] = stamp
            try:
                frame = self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
                bev,mask = s['ground'].warp(frame)
                motion = s['motion'].update(bev,mask,stamp)
                candidates = marking_candidates(mask,valid_mask=s['ground'].valid)
                tracked = s['tracker'].update(candidates,stamp,now,motion=motion,mask=mask)
                overlay = frame.copy(); slots = []
                for c in tracked:
                    ground = s['ground'].to_ground(c['polygon_bev'])
                    pixels,valid = s['model'].project(ground)
                    if not valid.all() or not np.isfinite(pixels).all():
                        continue
                    color = (255,220,0) if c['state']=='MARKING_CONFIRMED' else (0,165,255)
                    draw_polygon(overlay,pixels,c['observed_edges'],color)
                    draw_polygon(bev,c['polygon_bev'],c['observed_edges'],color)
                    kind = 'MARKING' if c['state']=='MARKING_CONFIRMED' else 'PARTIAL' if c['state']=='PARTIAL_MARKING' else 'CANDIDATE'
                    label = f"{name}:{c['id']} {kind}"
                    p = np.rint(pixels.mean(axis=0)).astype(int)
                    p = (int(np.clip(p[0]-40,0,frame.shape[1]-170)),int(np.clip(p[1],20,frame.shape[0]-5)))
                    cv2.putText(overlay,label,p,cv2.FONT_HERSHEY_SIMPLEX,.40,(0,0,0),3,cv2.LINE_AA)
                    cv2.putText(overlay,label,p,cv2.FONT_HERSHEY_SIMPLEX,.40,color,1,cv2.LINE_AA)
                    direction = ground[1]-ground[0]
                    slots.append(dict(id=f"{name}:{c['id']}",camera=name,input_stamp_sec=stamp,
                        state=c['state'],occupancy='UNKNOWN',confidence=c['confidence'],
                        observations=c['observations'],painted_edges=int(c['painted_edges']),
                        observation_source=c['observation_source'],
                        geometry_smoothed=c['geometry_smoothed'],prediction_age_sec=c['prediction_age_sec'],
                        extent_complete=c.get('extent_complete',True),
                        observed_edges=c['observed_edges'],polygon_image_px=pixels.round(2).tolist(),
                        corners_ground_estimate_m=ground.round(3).tolist(),
                        center_ground_estimate_m=ground.mean(axis=0).round(3).tolist(),
                        yaw_ground_estimate_rad=float(np.arctan2(direction[1],direction[0])),
                        width_estimate_m=c['width_m'],
                        depth_estimate_m=c['depth_m'] if c.get('extent_complete',True) else None,
                        visible_depth_estimate_m=c['depth_m']))
                s.update(slots=slots,overlay=overlay,base_overlay=overlay.copy(),bev=bev,error=None,frames=s['frames']+1,
                         motion_status=s['motion'].status,
                         frame_id=msg.header.frame_id)
            except (ValueError,TypeError,cv2.error,CvBridgeError) as exc:
                s['rejected'] += 1
                self.invalidate(s,str(exc))
        self.latest_ms = (time.perf_counter()-begin)*1000
        slots = [c for s in self.streams.values() for c in s['slots']]
        self.target_preview = self.selector.update(slots,now)
        self.target_preview['stamp_sec'] = now
        self.target_publisher.publish(String(data=json.dumps(self.target_preview,allow_nan=False)))
        selected = self.target_preview['selected_preview']
        for name,s in self.streams.items():
            if s['base_overlay'] is not None:
                s['overlay'] = s['base_overlay'].copy()
            if selected and selected['camera']==name and s['overlay'] is not None:
                points = np.array(selected['polygon_image_px'])
                draw_polygon(s['overlay'],points,selected['observed_edges'],(230,80,255))
                p = np.rint(points.mean(axis=0)).astype(int)
                label = f"TARGET PREVIEW ~{selected['distance_estimate_m']:.1f}m"
                cv2.putText(s['overlay'],label,(max(0,int(p[0])-80),max(20,int(p[1])-15)),
                    cv2.FONT_HERSHEY_SIMPLEX,.42,(0,0,0),3,cv2.LINE_AA)
                cv2.putText(s['overlay'],label,(max(0,int(p[0])-80),max(20,int(p[1])-15)),
                    cv2.FONT_HERSHEY_SIMPLEX,.42,(230,80,255),1,cv2.LINE_AA)
        payload = dict(schema_version=2,stamp_sec=now,sensor_file=self.sensor_file,
            sensor_sha256=self.sensor_sha256,frame_id='sensor_config_vehicle_ground_estimate',
            axes='x forward, y left, z up; origin from sensor config; z=0 assumed',
            input_stamp_basis='receiver host decode time; not camera exposure time',
            geometry_calibration_validated=False,ready_for_planning=False,
            occupancy_available=False,slots=slots,
            target_preview=self.target_preview,
            cameras={name:dict(input_stamp_sec=s['processed_stamp'],input_age_sec=s['input_age'],
                receive_age_sec=None if s['received'] is None else now_mono-s['received'],
                input_frame_id=s['frame_id'],processed_frames=s['frames'],rejected_frames=s['rejected'],
                status=s['error'] or 'LIVE',markings=len(s['slots']),motion_status=s['motion_status']) for name,s in self.streams.items()})
        self.publisher.publish(String(data=json.dumps(payload,allow_nan=False)))
        status = dict(stamp_sec=now,processing_ms=round(self.latest_ms,2),
            confirmed=sum(c['state']=='MARKING_CONFIRMED' for c in slots),candidates=len(slots),
            paint_rechecked=sum(c['observation_source']=='PAINT_RECHECK' for c in slots),
            smoothed=sum(c['geometry_smoothed'] for c in slots),
            selected_preview_id=None if selected is None else selected['id'],
            cameras=payload['cameras'],occupancy='UNKNOWN',ready_for_planning=False)
        self.status_publisher.publish(String(data=json.dumps(status,allow_nan=False)))
        canvas = self.render(status)
        if self.image_publisher.get_subscription_count():
            annotated = self.bridge.cv2_to_imgmsg(canvas,encoding='bgr8')
            annotated.header.stamp = self.get_clock().now().to_msg()
            annotated.header.frame_id = 'parking_recognition_mosaic'
            self.image_publisher.publish(annotated)
        if self.output_dir and now_mono-self.last_snapshot >= 5:
            cv2.imwrite(str(self.output_dir/'latest.tmp.png'),canvas)
            (self.output_dir/'latest.tmp.png').replace(self.output_dir/'latest.png')
            for filename,value in (('latest.json',payload),('status.json',status)):
                temporary = self.output_dir/(filename+'.tmp')
                temporary.write_text(json.dumps(value,indent=2,allow_nan=False))
                temporary.replace(self.output_dir/filename)
            self.last_snapshot = now_mono
        if self.display:
            cv2.imshow(self.window,canvas)
            if cv2.waitKey(1)&0xff in (27,ord('q')) or cv2.getWindowProperty(self.window,cv2.WND_PROP_VISIBLE)<1:
                self.context.try_shutdown()
        if now_mono-self.last_report >= 5:
            self.get_logger().info(f"markings={status['confirmed']} candidates={len(slots)} processing={self.latest_ms:.1f}ms | "+
                ' '.join(f"{n}={s['error'] or len(s['slots'])}" for n,s in self.streams.items()))
            self.last_report = now_mono

    def render(self,status):
        canvas = np.zeros((760,1290,3),np.uint8)
        for index,(name,s) in enumerate(self.streams.items()):
            x,y = index%3*430,index//3*350
            if s['overlay'] is not None:
                canvas[y+25:y+348,x:x+430] = cv2.resize(s['overlay'],(430,323))
            else:
                cv2.putText(canvas,s['error'] or 'WAITING',(x+15,y+170),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,165,255),1)
            text = f"{name}: {len(s['slots'])} | {s['input_age']*1000:.0f}ms" if s['input_age'] is not None else f'{name}: waiting'
            cv2.putText(canvas,text,(x+8,y+18),cv2.FONT_HERSHEY_SIMPLEX,.49,(240,240,240),1)
        right = self.streams.get('right')
        if right and right['bev'] is not None:
            canvas[385:643,860:1290] = cv2.resize(right['bev'],(430,258))
            cv2.putText(canvas,'RIGHT - ground estimate',(868,374),cv2.FONT_HERSHEY_SIMPLEX,.48,(240,240,240),1)
        cv2.putText(canvas,f"Markings: {status['confirmed']} | cyan=repeated evidence | orange=candidate/partial | dashed=inferred edge",
                    (12,720),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,220,0),1)
        target=self.target_preview['selected_preview']
        footer=(f"Purple=target PREVIEW {target['id']} ~{target['distance_estimate_m']:.1f}m | " if target else 'No confirmed target | ')
        cv2.putText(canvas,footer+'Occupancy UNKNOWN | Ground calibration unverified | No driving commands | Q: close',
                    (12,747),cv2.FONT_HERSHEY_SIMPLEX,.50,(230,230,230),1)
        return canvas


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensor-file',required=True)
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--output-dir')
    options,ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = None
    try:
        node = ParkingDetector(options.sensor_file,not options.headless,options.output_dir)
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.display:
                cv2.destroyAllWindows()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
