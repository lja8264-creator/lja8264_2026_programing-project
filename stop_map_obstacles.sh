#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python3 - "$workspace/.map_obstacles.pid" <<'PY'
from pathlib import Path
import os,signal,sys,time,fcntl
record=Path(sys.argv[1])
if not record.exists():
    print('실행 중인 통합 세션 기록이 없습니다.');raise SystemExit(0)
pid=int(record.read_text().strip())
try:cmd=Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
except FileNotFoundError:
    print('통합 세션은 이미 종료됐습니다.');raise SystemExit(0)
if b'morai_bringup' not in cmd or b'map_obstacles.launch.py' not in cmd:
    raise SystemExit('Recorded PID is no longer the map session; nothing stopped.')
os.kill(pid,signal.SIGINT)
print('지도·라이다 종료를 기다리는 중입니다...',flush=True)
# The launcher and children inherit these locks. Wait for the whole session,
# not merely for SIGINT delivery, before allowing an immediate restart.
handles=[(record.parent/name).open('a') for name in ('.navigation.lock','.lidar.lock')]
deadline=time.monotonic()+15
while True:
    acquired=[]
    try:
        for handle in handles:
            fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB);acquired.append(handle)
        break
    except BlockingIOError:
        if time.monotonic()>=deadline:
            raise SystemExit('15초 내 종료되지 않았습니다. 기존 세션 로그를 확인하세요. 새 세션은 아직 시작하지 마세요.')
        time.sleep(.1)
    finally:
        for handle in acquired:fcntl.flock(handle,fcntl.LOCK_UN)
for handle in handles:handle.close()
if record.exists() and record.read_text().strip()==str(pid):record.unlink()
print('종료 완료. 이제 run_map_obstacles.sh로 다시 실행할 수 있습니다.')
PY
