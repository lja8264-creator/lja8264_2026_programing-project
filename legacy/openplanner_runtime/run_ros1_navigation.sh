#!/usr/bin/env bash
set -euo pipefail
runtime_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 9>"$runtime_dir/.ros1-navigation.lock"
if ! flock -n 9; then
  exec "$runtime_dir/tools/root/usr/bin/proot" -r "$runtime_dir/rootfs" \
    -b /dev -b /proc -b /sys -b /tmp -b /etc/hosts -b /etc/resolv.conf \
    -b "$runtime_dir/shared:/home/autoware/shared_dir" -w /home/autoware \
    /usr/bin/env -i HOME=/home/autoware PATH=/usr/bin:/bin ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 \
    /bin/bash -c 'source /opt/ros/melodic/setup.bash; source /home/autoware/Autoware/install/setup.bash; exec python /home/autoware/shared_dir/show-navigation-controls.py'
fi
navigation_dir="$(mktemp -d /tmp/morai-ros1-navigation.XXXXXX)"
worker_pid=''
frontend_pid=''
rviz_pid=''
cleanup() {
  trap '' INT TERM
  if [[ -n "$frontend_pid" ]]; then
    kill -INT -- "-$frontend_pid" 2>/dev/null || true
    for ((i=0; i<40; i++)); do
      kill -0 "$frontend_pid" 2>/dev/null || break
      sleep .05
    done
    kill -TERM -- "-$frontend_pid" 2>/dev/null || true
  fi
  if [[ -n "$worker_pid" ]]; then kill -TERM "$worker_pid" 2>/dev/null || true; fi
  if [[ -n "$rviz_pid" ]]; then kill -TERM -- "-$rviz_pid" 2>/dev/null || true; fi
  rm -rf -- "$navigation_dir"
}
trap cleanup EXIT
trap 'exit 0' INT TERM
python3 - <<'PY'
from pathlib import Path
import socket, xmlrpc.client
socket.setdefaulttimeout(2)
try:
    result = xmlrpc.client.ServerProxy('http://127.0.0.1:11311').getPid('/navigation_start')
    assert result[0] == 1
except Exception:
    raise SystemExit('Start Runtime Manager (ROS 1 master) first.')
for proc in Path('/proc').iterdir():
    if not proc.name.isdigit(): continue
    try: argv = (proc/'cmdline').read_bytes().split(b'\0')
    except OSError: continue
    active = (b'--drive' in argv or b'--drive-enabled' in argv)
    known = any(v.endswith((b'/vehicle.py', b'/control_bridge.py', b'/practice1.py', b'/linetrack1.py')) for v in argv)
    if known and active:
        raise SystemExit('Close the other MORAI controller before ROS 1 navigation: PID ' + proc.name)
PY
python3 "$runtime_dir/ros1_navigation_worker.py" --socket "$navigation_dir/planner.sock" \
  --map "$runtime_dir/../maps/pg_kcity_mgeo_extracted_v1" --speed 3 --drive-enabled \
  >> "$runtime_dir/ros1-navigation-worker.log" 2>&1 9>&- &
worker_pid=$!
for ((i=0; i<100; i++)); do
  [[ -S "$navigation_dir/planner.sock" ]] && break
  kill -0 "$worker_pid" 2>/dev/null || { cat "$runtime_dir/ros1-navigation-worker.log"; exit 1; }
  sleep .05
done
[[ -S "$navigation_dir/planner.sock" ]] || { echo 'Planner failed to start'; exit 1; }
args=(-r "$runtime_dir/rootfs" -b /dev -b /proc -b /sys -b /tmp -b /etc/hosts -b /etc/resolv.conf
      -b "$runtime_dir/shared:/home/autoware/shared_dir" -w /home/autoware)
args+=(-b "${XAUTHORITY:-$HOME/.Xauthority}:/home/autoware/.Xauthority")
"$runtime_dir/tools/root/usr/bin/proot" "${args[@]}" /usr/bin/env -i \
  HOME=/home/autoware PATH=/usr/bin:/bin ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 \
  /bin/bash -c 'source /opt/ros/melodic/setup.bash; source /home/autoware/Autoware/install/setup.bash; exec python /home/autoware/shared_dir/setup-navigation-model.py' 9>&-
setsid "$runtime_dir/tools/root/usr/bin/proot" "${args[@]}" /usr/bin/env -i \
  HOME=/home/autoware PATH=/usr/bin:/bin ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 \
  DISPLAY="${DISPLAY:-:0}" XAUTHORITY=/home/autoware/.Xauthority \
  /bin/bash -c 'source /opt/ros/melodic/setup.bash; source /home/autoware/Autoware/install/setup.bash; exec /opt/ros/melodic/lib/rviz/rviz -d /home/autoware/shared_dir/pg-kcity-route-navigation.rviz __name:=morai_ros1_navigation_rviz' \
  >> "$runtime_dir/ros1-navigation-rviz.log" 2>&1 9>&- &
rviz_pid=$!
owner_pid="$(pgrep -f '^python.* /home/autoware/Autoware/install/runtime_manager/lib/runtime_manager/runtime_manager_dialog.py$' | head -1 || true)"
frontend_args=(--socket "$navigation_dir/planner.sock" --drive-enabled)
if [[ -n "$owner_pid" ]]; then frontend_args+=(--owner "$owner_pid"); fi
setsid "$runtime_dir/tools/root/usr/bin/proot" "${args[@]}" /usr/bin/env -i \
  HOME=/home/autoware PATH=/usr/bin:/bin ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 \
  DISPLAY="${DISPLAY:-:0}" XAUTHORITY=/home/autoware/.Xauthority \
  /bin/bash -c 'nav_args=("$@"); set --; source /opt/ros/melodic/setup.bash; source /home/autoware/Autoware/install/setup.bash; exec python /home/autoware/shared_dir/ros1-route-navigation.py "${nav_args[@]}"' \
  nav "${frontend_args[@]}" 9>&- &
frontend_pid=$!
wait "$frontend_pid"
