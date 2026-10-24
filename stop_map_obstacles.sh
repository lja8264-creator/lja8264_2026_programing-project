#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python3 - "$workspace/.map_obstacles.pid" <<'PY'
from pathlib import Path
import os,signal,sys
record=Path(sys.argv[1])
if not record.exists():raise SystemExit('No combined 3D map session recorded.')
pid=int(record.read_text().strip())
try:cmd=Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
except FileNotFoundError:raise SystemExit('3D map session already stopped.')
if b'morai_bringup' not in cmd or b'map_obstacles.launch.py' not in cmd:
    raise SystemExit('Recorded PID is no longer the map session; nothing stopped.')
os.kill(pid,signal.SIGINT)
print('Stopping 3D map and LiDAR scene. Source/map files are preserved.')
PY
