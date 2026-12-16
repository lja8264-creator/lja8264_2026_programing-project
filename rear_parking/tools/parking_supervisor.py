#!/usr/bin/env python3
"""Parking mode supervisor (stage 1: PREVIEW, sends no vehicle command).

- Parking sign: `parking` detections from the existing sign model (/perception/speed_sign_detections),
  confirmed by repeated frames and only near the known (fixed) sign position.
- Bay search: the 17 RL-parkable bays of the surveyed lot (configs/v18/morai_lot_main.json) are
  checked with raw LiDAR. A bay is FREE only with ground returns inside it (it was actually seen)
  and no object returns; OCCUPIED with object returns; otherwise UNKNOWN (never chosen).
- Choice: FREE bays, preferring ones whose neighbours are also free (tight starts are the RL
  model's weak case).

Topics: /parking/supervisor_status (JSON), /parking/bay_states (MarkerArray).
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import os
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from vehicle_state_interface_msgs.msg import CmdAndPoseVel
from visualization_msgs.msg import Marker, MarkerArray

ROOT = Path(__file__).resolve().parents[1]
LOT = ROOT / 'configs/v18/morai_lot_main.json'


def shrink(poly, margin):
    c = poly.mean(axis=0)
    out = []
    for p in poly:
        v = p - c; n = np.linalg.norm(v)
        out.append(c + v * max(0., (n - margin)) / max(n, 1e-6))
    return np.asarray(out)


def inside_convex(pts, poly):
    """pts (N,2), convex poly (M,2) in either winding."""
    sign = None; mask = np.ones(len(pts), bool)
    area = 0.
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]; area += a[0] * b[1] - b[0] * a[1]
    s = 1. if area > 0 else -1.
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cross = (b[0] - a[0]) * (pts[:, 1] - a[1]) - (b[1] - a[1]) * (pts[:, 0] - a[0])
        mask &= s * cross >= 0
    return mask


class Bay:
    def __init__(self, item, origin, yaw):
        c, s = math.cos(yaw), math.sin(yaw); R = np.array([[c, -s], [s, c]])
        local = np.asarray(item['polygon'], float)
        self.id = item['id']; self.style = item['parking_style']
        self.poly = local @ R.T + origin
        self.inner = shrink(self.poly, .35)
        self.center = self.poly.mean(axis=0)
        self.hist = deque(maxlen=15)  # ground hits, object hits, monotonic receipt
        self.state = 'UNKNOWN'

    def reset(self):
        self.hist.clear()
        self.state = 'UNKNOWN'

    def in_range(self, pose, radius):
        return pose is not None and math.hypot(self.center[0] - pose[0], self.center[1] - pose[1]) <= radius

    def observe(self, ground, objects, *, close=True):
        self.hist.append((ground, objects, time.monotonic(), close))
        self.update_state()

    def update_state(self):
        cutoff = time.monotonic() - 1.0
        while self.hist and self.hist[0][2] < cutoff:
            self.hist.popleft()
        recent = list(self.hist)[-5:]
        if sum(close and objects >= 8 for _, objects, _, close in recent) >= 3:
            self.state = 'OCCUPIED'
        elif (len(recent) >= 3 and sum(g for g, _, _, _ in recent) >= 40
              and all(objects <= 2 for _, objects, _, _ in self.hist)
              and all(g > 0 for g, _, _, _ in recent[-3:])):
            self.state = 'FREE'
        else:
            self.state = 'UNKNOWN'


class Supervisor(Node):
    def __init__(self, a):
        super().__init__('parking_supervisor')
        self.a = a
        lot = json.loads(LOT.read_text())
        origin = np.asarray(lot['meta']['world_origin'], float); yaw = float(lot['meta']['world_yaw'])
        self.bays = [Bay(b, origin, yaw) for b in lot['bays']
                     if b['catalog_state'] == 'selectable' and b['parking_style'] in ('perpendicular', 'angled')]
        self.lot_center = np.mean([b.center for b in self.bays], axis=0)
        c, s_ = math.cos(yaw), math.sin(yaw); R = np.array([[c, -s_], [s_, c]])
        self.aisles = [np.asarray(a, float) @ R.T + origin for a in lot['aisle_polygons'][:5]]
        self.cand = None; self.cand_since = None; self.runner = None; self.runner_log = None
        self.park_result = None; self.sign_max_conf = 0.; self.started = time.time(); self.retried = False
        self.state = None; self.mode = 'DRIVE'
        self.sign_hits = deque(maxlen=a.sign_window); self.sign_last = None; self.sign_confirmed_at = None
        self.scans = 0; self.cloud_ms = 0.; self.ground_h = 0.
        best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CmdAndPoseVel, '/vehicle/state', self.on_state, best)
        self.create_subscription(PointCloud2, '/velodyne_points', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(String, '/perception/speed_sign_detections', self.on_sign, 10)
        self.status_pub = self.create_publisher(String, '/parking/supervisor_status', 10)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, '/parking/bay_states', latch)
        self.create_timer(.5, self.report)
        self.get_logger().info(f'parking supervisor PREVIEW: {len(self.bays)} RL bays, sign '
                               f'{"at " + str(a.sign_xy) if a.sign_xy else "position not set (any place)"}')

    # ---- inputs ----
    def on_state(self, msg):
        self.state = msg if msg.status == CmdAndPoseVel.VALID else None
        self.state_rx = time.monotonic()

    def pose(self):
        s = self.state
        if s is None or time.monotonic() - self.state_rx > .5: return None
        q = s.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return s.pose.position.x, s.pose.position.y, yaw

    def on_sign(self, msg):
        try: ev = json.loads(msg.data)
        except ValueError: return
        allp = [float(d.get('confidence', 0)) for d in ev.get('detections', []) if d.get('class_name') == 'parking']
        if allp: self.sign_max_conf = max(self.sign_max_conf, max(allp))
        dets = [d for d in ev.get('detections', []) if d.get('class_name') == 'parking'
                and float(d.get('confidence', 0)) >= self.a.sign_conf]
        p = self.pose()
        near = True
        if self.a.sign_xy and p is not None:
            near = math.hypot(p[0] - self.a.sign_xy[0], p[1] - self.a.sign_xy[1]) <= self.a.sign_radius
        self.sign_hits.append(bool(dets) and near)
        if dets: self.sign_last = dict(t=round(time.time(), 2), conf=round(max(float(d['confidence']) for d in dets), 3), near=near)
        if self.mode == 'DRIVE' and sum(self.sign_hits) >= self.a.sign_confirm:
            self.mode = 'PARKING_SIGN_CONFIRMED'; self.sign_confirmed_at = time.time()
            self.get_logger().warning(f'PARKING sign confirmed ({sum(self.sign_hits)}/{len(self.sign_hits)} frames) '
                                      f'-> parking mode (preview)')

    def on_cloud(self, msg):
        p = self.pose()
        if p is None or msg.header.frame_id != self.a.cloud_frame: return
        x, y, yaw = p
        if math.hypot(x - self.lot_center[0], y - self.lot_center[1]) > self.a.lot_radius:
            return   # far from the lot: no processing
        t0 = time.perf_counter()
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if pts.size == 0: return
        pts = pts.astype(np.float64)
        bx = pts[:, 0] + self.a.sensor_x; by = pts[:, 1] + self.a.sensor_y; h = pts[:, 2] + self.a.sensor_z
        rng = np.hypot(bx, by); keep = (rng > 2.5) & (rng < self.a.max_range)
        bx, by, h = bx[keep], by[keep], h[keep]
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * bx - s * by; wy = y + s * bx + c * by
        # Ground height from the scan itself (MORAI cloud z is not exactly sensor_z below the
        # sensor): lower percentile of mid-range returns, where the road dominates.
        mid = (rng[keep] > 4.) & (rng[keep] < 15.)
        if mid.sum() > 200:
            self.ground_h = float(np.percentile(h[mid], 20))
        rel = h - self.ground_h
        ground = np.abs(rel) < .15; obj = (rel > .3) & (rel < 2.2)
        W = np.stack([wx, wy], 1)
        hits_g = []; hits_o = []
        for b in self.bays:
            # Judge a bay only from close range: at 20 m a VLP-16 sees a few ground rings and can
            # call an occupied bay free (seen: bay_15..17 FREE while MORAI showed them taken).
            if not b.in_range(p, self.a.judge_range):
                b.reset()
                continue
            m = np.abs(W[:, 0] - b.center[0]) < 4.
            m &= np.abs(W[:, 1] - b.center[1]) < 4.
            if not m.any():
                b.observe(0, 0)
                continue
            inside = np.zeros(len(W), bool); inside[m] = inside_convex(W[m], b.inner)
            b.observe(int((inside & ground).sum()), int((inside & obj).sum()),
                      close=b.in_range(p, self.a.occupied_range))
            hits_g.append(W[inside & ground][:150]); hits_o.append(W[inside & obj][:300])
        self.last_hits = (np.concatenate(hits_g) if hits_g else np.zeros((0, 2)),
                          np.concatenate(hits_o) if hits_o else np.zeros((0, 2)))
        self.scans += 1; self.cloud_ms = (time.perf_counter() - t0) * 1e3

    # ---- output ----
    def choose(self):
        p = self.pose()
        for b in self.bays:
            if b.in_range(p, self.a.judge_range):
                b.update_state()
                if b.state == 'OCCUPIED' and not b.in_range(p, self.a.occupied_range):
                    b.state = 'UNKNOWN'
            else:
                b.reset()
        free = [b for b in self.bays if b.state == 'FREE']
        def neighbours(b):
            return [o for o in self.bays if o is not b and np.linalg.norm(o.center - b.center) < 3.4]
        scored = []
        for b in free:
            nb = neighbours(b)
            score = .5 * sum(1 for o in nb if o.state == 'FREE') - .5 * sum(1 for o in nb if o.state == 'OCCUPIED')
            # Nearest visible free bay first (short approach, fresh evidence): -1 point per 5 m.
            if p is not None: score -= math.hypot(b.center[0] - p[0], b.center[1] - p[1]) / 5.
            scored.append((round(score, 2), b.id))
        scored.sort(reverse=True)
        return scored

    def in_lot(self, p):
        q = np.array([[p[0], p[1]]])
        return any(inside_convex(q, a)[0] for a in self.aisles)

    def autopark(self, p, ranked):
        """Free bay visible while stopped inside the lot -> hand over to the RL parking runner."""
        if self.runner is not None:
            rc = self.runner.poll()
            if rc is None: return
            # The runner exits 0 after errors too: judge by its last status banner.
            import re
            codes = re.findall(r'\[v1\.8 MORAI \| ([A-Z_0-9]+)\]', Path(self.runner_log.name).read_text(errors='replace'))
            last = codes[-1] if codes else f'EXIT_{rc}'
            self.park_result = last
            self.mode = 'PARKED' if last == 'PARKED_SUCCESS' else 'PARK_FAILED'
            text = Path(self.runner_log.name).read_text(errors='replace')
            if self.mode == 'PARK_FAILED' and '수신 대기' in text and not self.retried:
                self.retried = True; self.mode = 'DRIVE'; self.cand = None
                self.get_logger().warning('runner could not read vehicle state yet: retrying once')
            self.get_logger().warning(f'RL parking runner finished: {self.park_result}')
            self.runner = None
            if self.runner_log: self.runner_log.close(); self.runner_log = None
            return
        if p is None or not ranked:
            self.cand = None
        if not self.a.auto_park or self.mode in ('PARKED', 'PARK_FAILED') or p is None or self.state is None:
            return
        if time.time() - self.started < 10.:
            return   # let the whole stack (DDS discovery, telemetry) come up before handing over
        if not self.in_lot(p) or not ranked:
            self.cand = None; return
        best = ranked[0][1]
        if best != self.cand: self.cand, self.cand_since = best, time.time(); return
        if time.time() - self.cand_since < self.a.confirm_s: return
        if abs(self.state.twist.linear.x) > .3:
            self.mode = 'WAIT_STOP_TO_PARK'; return
        log_dir = ROOT / 'reports' / f'v18_autopark_{int(time.time())}'; log_dir.mkdir(parents=True, exist_ok=True)
        self.runner_log = open(log_dir / 'runner.log', 'a')
        cmd = [str(ROOT / 'scripts/start_morai_v18_sac.sh'), '--no-rviz', '--target', best, '--one-shot']
        self.runner = subprocess.Popen(cmd, cwd=ROOT.parent, stdout=self.runner_log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        self.mode = 'PARKING'; self.park_target = best
        self.get_logger().warning(f'Free bay {best} confirmed {self.a.confirm_s:.0f}s while stopped in the lot '
                                  f'-> RL parking (pid {self.runner.pid}, log {log_dir})')

    def destroy_node(self):
        if self.runner is not None and self.runner.poll() is None:
            try: os.killpg(self.runner.pid, signal.SIGINT); self.runner.wait(10)
            except (ProcessLookupError, subprocess.TimeoutExpired): pass
        super().destroy_node()

    def report(self):
        p = self.pose()
        ranked = self.choose()
        self.autopark(p, ranked)
        d = dict(mode=self.mode, preview=not self.a.auto_park, target=getattr(self, 'park_target', None),
                 park_result=self.park_result, in_lot=None if p is None else bool(self.in_lot(p)),
                 sign_max_conf=round(self.sign_max_conf, 3), pose=None if p is None else [round(p[0], 2), round(p[1], 2)],
                 lot_distance_m=None if p is None else round(math.hypot(p[0] - self.lot_center[0], p[1] - self.lot_center[1]), 1),
                 sign_hits=f'{sum(self.sign_hits)}/{len(self.sign_hits)}', sign_last=self.sign_last,
                 bays={b.id: b.state for b in self.bays}, ranked_free=ranked[:5],
                 chosen=ranked[0][1] if ranked else None, scans=self.scans, cloud_ms=round(self.cloud_ms, 1), ground_h=round(self.ground_h, 2))
        self.status_pub.publish(String(data=json.dumps(d)))
        arr = MarkerArray(); now = self.get_clock().now().to_msg()
        colors = dict(FREE=(0.1, 0.9, 0.2), OCCUPIED=(0.95, 0.15, 0.1), UNKNOWN=(0.6, 0.6, 0.6))
        chosen = getattr(self, 'park_target', None) or d['chosen']
        for i, b in enumerate(self.bays):
            m = Marker(); m.header.frame_id = 'mgeo_local'; m.header.stamp = now
            m.ns = 'parking_bay_state'; m.id = i; m.type = Marker.LINE_STRIP; m.action = Marker.ADD
            m.scale.x = .25 if b.id == chosen else .12; m.pose.orientation.w = 1.
            r, g, bl = (0.2, 0.6, 1.0) if b.id == chosen else colors[b.state]
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, bl, 1.
            for q in list(b.poly) + [b.poly[0]]:
                m.points.append(Point(x=float(q[0]), y=float(q[1]), z=.15))
            t = Marker(); t.header = m.header; t.ns = 'parking_bay_label'; t.id = i; t.type = Marker.TEXT_VIEW_FACING
            t.pose.position.x, t.pose.position.y, t.pose.position.z = float(b.center[0]), float(b.center[1]), .8
            t.pose.orientation.w = 1.; t.scale.z = .8; t.color.r = t.color.g = t.color.b = t.color.a = 1.
            g = sum(h[0] for h in b.hist); o = sum(h[1] for h in b.hist)
            # RViz text cannot draw Hangul: ASCII labels
            t.text = (f'{b.id.replace("angled_", "A").replace("bay_", "B")} {b.state}'
                      + (' <TARGET>' if b.id == chosen else '') + f'\nfloor {g} / object {o}')
            t.scale.z = .7
            arr.markers += [m, t]
        # LiDAR returns that decided the states (latest scan): green = floor inside a bay, red = object
        gpts, opts = getattr(self, 'last_hits', (np.zeros((0, 2)), np.zeros((0, 2))))
        for k, (pts, rgb, z) in enumerate(((gpts, (0.1, 1.0, 0.3), .05), (opts, (1.0, 0.1, 0.1), .6))):
            q = Marker(); q.header.frame_id = 'mgeo_local'; q.header.stamp = now; q.ns = 'parking_bay_hits'; q.id = k
            q.type = Marker.POINTS; q.scale.x = q.scale.y = .12; q.pose.orientation.w = 1.
            q.color.r, q.color.g, q.color.b = rgb; q.color.a = 1.
            q.points = [Point(x=float(a), y=float(b_), z=z) for a, b_ in pts]
            arr.markers.append(q)
        # judging range around the car
        if p is not None:
            c = Marker(); c.header.frame_id = 'mgeo_local'; c.header.stamp = now; c.ns = 'parking_judge_range'; c.id = 0
            c.type = Marker.LINE_STRIP; c.scale.x = .08; c.pose.orientation.w = 1.; c.color.r = c.color.g = 1.; c.color.a = .6
            c.points = [Point(x=p[0] + self.a.judge_range * math.cos(i * math.pi / 30), y=p[1] + self.a.judge_range * math.sin(i * math.pi / 30), z=.1) for i in range(61)]
            arr.markers.append(c)
        self.marker_pub.publish(arr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sign-xy', type=float, nargs=2, default=None, help='fixed parking sign position (mgeo_local)')
    ap.add_argument('--sign-radius', type=float, default=60.)
    ap.add_argument('--sign-conf', type=float, default=.5)
    ap.add_argument('--sign-window', type=int, default=5)
    ap.add_argument('--sign-confirm', type=int, default=3)
    ap.add_argument('--lot-radius', type=float, default=90., help='process LiDAR only this close to the lot')
    ap.add_argument('--max-range', type=float, default=22.)
    ap.add_argument('--judge-range', type=float, default=12.)
    ap.add_argument('--occupied-range', type=float, default=6.)
    ap.add_argument('--cloud-frame', default='velodyne')
    ap.add_argument('--auto-park', action=argparse.BooleanOptionalAction, default=True,
                    help='free bay seen while stopped inside the lot -> RL parking')
    ap.add_argument('--confirm-s', type=float, default=2.0)
    ap.add_argument('--sensor-x', type=float, default=1.07)
    ap.add_argument('--sensor-y', type=float, default=-.01)
    ap.add_argument('--sensor-z', type=float, default=1.33)
    a, ros = ap.parse_known_args()
    rclpy.init(args=ros); n = Supervisor(a)
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
