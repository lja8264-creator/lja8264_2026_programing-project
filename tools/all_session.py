"""Start the simulator project displays; retain separately started sessions."""
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
LOG = ROOT / 'log/all'
LOG.mkdir(parents=True, exist_ok=True)
RECORD = LOG / 'session.json'


def identity(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else fields[19]
    except FileNotFoundError:
        return None


def alive(row):
    return row['identity'] is not None and identity(row['pid']) == row['identity']


def locked(name):
    with (ROOT / name).open('a') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def main():
    with (LOG / 'manager.lock').open('a') as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        rows = json.loads(RECORD.read_text()) if RECORD.exists() else {}
        action = sys.argv[1] if len(sys.argv) > 1 else 'start'
        if action == 'stop':
            for name, row in reversed(list(rows.items())):
                if alive(row):
                    os.killpg(row['pid'], signal.SIGINT)
                    print(f'{name}: 종료 요청')
            deadline = time.monotonic() + 15
            while any(alive(row) for row in rows.values()) and time.monotonic() < deadline:
                time.sleep(.2)
            print('별도로 실행한 주행 세션과 MORAI는 유지됩니다.')
            return
        if action == 'status':
            for name, row in rows.items():
                print(f"{name}: {'RUNNING' if alive(row) else 'STOPPED'} ({row['pid']})")
            return
        if action != 'start':
            raise SystemExit('사용법: ./run_all.sh [start|status|stop]')
        for required in ('models/traffic_6class/best.pt', '.venv-traffic/bin/python'):
            if not (ROOT / required).exists():
                raise SystemExit(f'필요 파일 없음: {required}')

        def launch(name, command, lock=None):
            if name in rows and alive(rows[name]):
                print(f'{name}: 이미 실행 중', flush=True)
                return
            if lock and locked(lock):
                print(f'{name}: 기존 실행 사용', flush=True)
                return
            with (LOG / f'{name}.log').open('a') as output:
                process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                                           stdout=output, stderr=subprocess.STDOUT,
                                           start_new_session=True, close_fds=True)
            rows[name] = dict(pid=process.pid, identity=identity(process.pid))
            RECORD.write_text(json.dumps(rows, indent=2))
            time.sleep(.7)
            if process.poll() is not None:
                raise SystemExit(f'{name} 실행 실패: {LOG / (name + ".log")}')
            print(f'{name}: 시작 (PID {process.pid})', flush=True)

        launch('navigation', ['bash', str(ROOT / 'run_lattice_follow.sh')], '.navigation.lock')
        launch('parking', ['bash', str(ROOT / 'run_parking_camera.sh')], '.parking_camera.lock')
        # Parking owns the front UDP receiver; inference consumes its ROS topic.
        front_port = next(camera['port'] for camera in json.loads((ROOT / 'config/parking_cameras.json').read_text())['cameras'] if camera['id'] == 1)
        deadline = time.monotonic() + 10
        while True:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                try:
                    probe.bind(('0.0.0.0', front_port))
                except OSError:
                    break
            if time.monotonic() >= deadline:
                raise SystemExit('전방 카메라 수신기 준비 실패. parking.log를 확인하세요.')
            time.sleep(.2)
        launch('traffic', ['bash', str(ROOT / 'run_traffic_camera.sh'), 'start_camera:=false', f'camera_port:={front_port}'], '.traffic_camera.lock')
        launch('lane', ['ros2', 'run', 'morai_camera', 'lane_detector', '--ros-args', '-p', 'show_window:=true'])
        print(f'전체 실행 준비 완료. 로그: {LOG}\n유효한 경유점 경로가 준비되면 자동으로 추종합니다.', flush=True)


if __name__ == '__main__':
    main()
