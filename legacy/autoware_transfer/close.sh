#!/usr/bin/env bash
set -e
transfer_close_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
python3 - "$transfer_close_dir" <<'PY'
import json,os,signal,sys
from pathlib import Path
root=Path(sys.argv[1]);record=root/'running.json'
if not record.exists():raise SystemExit('No launcher record; close the original start.sh terminal with Ctrl+C.')
pid=json.loads(record.read_text())['pid']
try:cmd=Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0',b' ').decode()
except FileNotFoundError:raise SystemExit('Preview launcher already stopped. Files preserved.')
if 'autoware_transfer/start.sh' not in cmd:raise SystemExit('Launcher PID no longer matches; no process was stopped.')
os.kill(pid,signal.SIGTERM)
print('Closing transfer session. Files preserved.')
PY
