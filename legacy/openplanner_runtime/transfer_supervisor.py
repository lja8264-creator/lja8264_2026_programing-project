#!/usr/bin/env python3
"""Host-side ROS 2 lifecycle service for the ROS 1 Runtime Manager.

The connected manager client owns the session. Disconnecting stops its entire
process group. Only two fixed launch modes are accepted; no arbitrary commands.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time

ROOT = Path(__file__).resolve().parents[1]


class Supervisor:
    def __init__(self, launch=None, camera=False):
        self.camera = camera
        self.launch = launch or ["bash", str(ROOT / "autoware_transfer/start.sh")]
        self.lock = threading.Lock()
        self.proc = None
        self.mode = None
        self.drive_owner = None

    def start(self, mode):
        if (self.camera and mode != "preview") or mode not in ("preview", "drive-enabled", "mgeo"):
            raise ValueError("Unknown mode")
        with self.lock:
            if self.proc is not None:
                raise ValueError("A Runtime Manager transfer session is already running")
            record = ROOT / "autoware_transfer/running.json"
            if not self.camera and record.exists():
                pid = json.loads(record.read_text())["pid"]
                cmdline = Path("/proc/%s/cmdline" % pid)
                if cmdline.exists() and b"autoware_transfer/start.sh" in cmdline.read_bytes():
                    raise ValueError("Close the existing transfer session before starting from Runtime Manager")
            launch = ["bash", str(ROOT / "mgeo_lanes/runtime_session.sh")] if mode == "mgeo" else self.launch
            args = launch + (["--drive-enabled"] if mode == "drive-enabled" else [])
            log = ROOT / "openplanner_runtime/transfer.log"
            with log.open("a") as output:
                self.proc = subprocess.Popen(args, stdout=output, stderr=subprocess.STDOUT,
                                             start_new_session=True)
            self.mode = mode
            return self.proc

    def stop(self, proc):
        with self.lock:
            if self.proc is not proc:
                return
            # start.sh handles TERM and gives the control bridge time to brake.
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    pass
            # ROS launch grandchildren can outlive the shell; clean only our group.
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                try:
                    os.killpg(proc.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(.05)
            else:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            self.proc = None

    def mgeo_command(self, name):
        from mgeo_runtime_command import command
        return command(name)

    def handle_drive(self, conn):
        with self.lock:
            if self.proc is None or self.proc.poll() is not None or self.mode != "mgeo":
                raise ValueError("Start MGeo map + planner first")
            if self.drive_owner is not None:
                raise ValueError("MGeo DRIVE is already engaged")
            proc = self.proc
            result = self.mgeo_command("start")
            if not result["ok"]:
                raise ValueError(result["error"])
            self.drive_owner = conn
        try:
            conn.sendall(b'{"ok":true}\n')
            conn.settimeout(0.5)
            while proc.poll() is None:
                try:
                    if not conn.recv(1):
                        break
                except socket.timeout:
                    continue
        finally:
            with self.lock:
                try:
                    if self.proc is proc:
                        self.mgeo_command("stop")
                finally:
                    self.drive_owner = None

    def handle(self, conn):
        proc = None
        try:
            conn.settimeout(5)
            raw = b""
            while not raw.endswith(b"\n") and len(raw) < 256:
                part = conn.recv(256)
                if not part:
                    return
                raw += part
            mode = json.loads(raw)["mode"]
            if mode == "mgeo-drive":
                self.handle_drive(conn)
                return
            proc = self.start(mode)
            conn.sendall(b'{"ok":true}\n')
            conn.settimeout(0.5)
            while proc.poll() is None:
                try:
                    if not conn.recv(1):
                        break
                except socket.timeout:
                    continue
        except (ValueError, KeyError, OSError) as error:
            try:
                conn.sendall((json.dumps({"ok": False, "error": str(error)}) + "\n").encode())
            except OSError:
                pass
        finally:
            if proc is not None:
                self.stop(proc)
            conn.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True)
    parser.add_argument("--camera", action="store_true")
    parser.add_argument("--owner", type=int)
    args = parser.parse_args()
    path = Path(args.socket)
    server = socket.socket(socket.AF_UNIX)
    server.bind(str(path))
    path.chmod(0o600)
    server.listen(4)
    server.settimeout(0.5)
    supervisor = Supervisor(["/usr/bin/python3", str(ROOT / "__pycache__/camera/linedetect_opencv.py")] if args.camera else None, camera=args.camera)
    done = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: done.set())
    workers = []
    try:
        while not done.is_set():
            if args.owner and not Path("/proc/%s" % args.owner).exists():
                break
            try:
                conn, _ = server.accept()
            except socket.timeout:
                continue
            worker = threading.Thread(target=supervisor.handle, args=(conn,), daemon=True)
            worker.start()
            workers.append(worker)
    finally:
        server.close()
        if supervisor.proc is not None:
            supervisor.stop(supervisor.proc)
        for worker in workers:
            worker.join(timeout=1)
        path.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
