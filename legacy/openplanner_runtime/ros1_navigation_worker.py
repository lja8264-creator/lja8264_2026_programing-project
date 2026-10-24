#!/usr/bin/env python3
"""Reuse MGeo routing and recorded-route following through a local socket.

This worker computes commands only. The ROS 1 frontend owns simulator UDP.
"""
import argparse
import json
import math
from pathlib import Path
import socket
import sys
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'mgeo_lanes'))
sys.path.insert(0, str(ROOT / '__pycache__/camera'))
from planner import Planner
from linetrack1 import Follower


class NavigationEngine:
    def __init__(self, map_folder, speed=3., drive_enabled=False):
        self.planner = Planner(Path(map_folder) / 'link_set.json')
        self.speed = speed
        self.drive_enabled = drive_enabled
        self.follower = None
        self.map_id = None
        self.generation = 0
        self.active = False
        self.last_tick = None
        self.command_speed = 0.
        self.reason = 'WAIT GOAL'

    @staticmethod
    def vehicle(request, now):
        status = request['vehicle']
        pose = np.array(status['pose'], dtype=float)
        age = now - float(status['received_at'])
        if pose.shape != (4,) or not np.isfinite(pose).all():
            raise ValueError('Invalid vehicle pose')
        if not math.isfinite(age) or not 0 <= age <= .3:
            raise ValueError('Vehicle status is stale; need <=0.3 seconds')
        if status['packet_length'] not in (181, 245):
            raise ValueError('Unknown status packet format')
        if abs(pose[3]) > 100:
            raise ValueError('Invalid speed')
        return pose, int(status['map_id'])

    def clear(self):
        self.active = False
        self.follower = None
        self.map_id = None
        self.generation += 1
        self.reason = 'WAIT GOAL'

    def request(self, request, now=None, monotonic=None):
        now = time.time() if now is None else now
        monotonic = time.monotonic() if monotonic is None else monotonic
        op = request['op']
        if op == 'status':
            return {'active': self.active, 'ready': self.follower is not None,
                    'generation': self.generation, 'reason': self.reason,
                    'speed_limit': self.speed, 'drive_enabled': self.drive_enabled}
        if op == 'stop':
            self.active = False
            self.command_speed = 0.
            self.reason = 'STOPPED'
            return {'reason': self.reason}
        if op == 'clear':
            self.clear()
            return {'reason': self.reason, 'generation': self.generation}
        if op == 'plan':
            # A failed replan must never leave an older route startable.
            self.clear()
            pose, map_id = self.vehicle(request, now)
            goal = np.asarray(request['goal'], dtype=float)
            if goal.shape != (3,) or not np.isfinite(goal).all():
                raise ValueError('Invalid goal')
            xy, ids = self.planner.route(pose, goal)
            directions = np.arctan2(np.gradient(xy[:, 1]), np.gradient(xy[:, 0]))
            route = np.column_stack((xy, directions, np.full(len(xy), map_id)))
            follower = Follower(route, speed=self.speed)
            follower.command(pose, map_id, .05)
            if not follower.started or follower.fault:
                raise ValueError(follower.reason)
            self.follower = follower
            self.map_id = map_id
            self.reason = 'READY: confirm route, then START'
            return {'points': xy.tolist(), 'links': ids, 'nodes': self.planner.last_nodes,
                    'generation': self.generation, 'reason': self.reason,
                    'length_m': float(follower.arc[-1])}
        if op not in ('start', 'tick'):
            raise ValueError('Unknown request')
        try:
            pose, map_id = self.vehicle(request, now)
            if self.follower is None or request['generation'] != self.generation:
                raise ValueError('A current route is required')
            if map_id != self.map_id:
                raise ValueError('Map changed; plan again')
            if op == 'start':
                if not self.drive_enabled:
                    raise ValueError('Drive mode is disabled')
                if self.follower.done or self.follower.fault:
                    raise ValueError('Plan again after finished/fault')
                if abs(pose[3]) > 2:
                    raise ValueError('Stop the vehicle before engaging')
                # Recheck actual route entry at engagement, not just planning time.
                check = Follower(self.follower.route.copy(), speed=self.speed)
                check.command(pose, map_id, .05)
                if not check.started or check.fault:
                    raise ValueError(check.reason)
                self.follower = check
                self.active = True
                self.command_speed = max(0., pose[3] * 3.6)
                self.last_tick = monotonic
                self.reason = 'DRIVING'
                return {'reason': self.reason}
            if not self.active:
                raise ValueError('Not engaged')
            elapsed = monotonic - self.last_tick
            self.last_tick = monotonic
            if not 0 <= elapsed <= .3:
                raise ValueError('Control update timed out; stopped')
            speed, steer, stop = self.follower.command(pose, map_id, max(.001, elapsed))
            if stop:
                self.active = False
                self.command_speed = 0.
            else:
                speed = min(speed, self.speed, self.command_speed + max(.001, elapsed) * 3.6)
                self.command_speed = speed
            self.reason = self.follower.reason
            return {'speed': speed, 'steer': steer, 'stop': stop,
                    'target': self.follower.target.tolist(), 'reason': self.reason,
                    'progress_m': float(self.follower.progress)}
        except (ValueError, KeyError, TypeError):
            self.active = False
            self.command_speed = 0.
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', type=Path, required=True)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--speed', type=float, default=3.)
    parser.add_argument('--drive-enabled', action='store_true')
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0 < args.speed <= 3:
        parser.error('Initial speed limit must be 0 < km/h <= 3')
    engine = NavigationEngine(args.map, args.speed, args.drive_enabled)
    server = socket.socket(socket.AF_UNIX)
    server.bind(str(args.socket))
    args.socket.chmod(0o600)
    server.listen(4)
    lock = threading.Lock()

    def serve(conn):
        try:
            conn.settimeout(1.)
            raw = b''
            while not raw.endswith(b'\n'):
                part = conn.recv(65536)
                if not part or len(raw) > 65536:
                    raise ValueError('Invalid request size')
                raw += part
            with lock:
                try:
                    result = dict(engine.request(json.loads(raw)), ok=True)
                except (ValueError, KeyError, TypeError, OverflowError) as error:
                    result = {'ok': False, 'error': str(error)}
            conn.sendall((json.dumps(result, allow_nan=False) + '\n').encode())
        except (OSError, ValueError):
            pass
        finally:
            conn.close()

    try:
        while True:
            conn, _ = server.accept()
            threading.Thread(target=serve, args=(conn,), daemon=True).start()
    finally:
        server.close()
        args.socket.unlink(missing_ok=True)


if __name__ == '__main__':
    main()
