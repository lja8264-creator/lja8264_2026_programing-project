#!/usr/bin/env bash
set -euo pipefail
runtime_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec 9>"$runtime_dir/.manager.lock"
if ! flock -n 9; then
  echo 'Runtime Manager가 이미 실행 중입니다. 처음 창이 뜨기까지 약 30~60초 기다려 주세요.'
  exit 0
fi
if [[ ! -f "$runtime_dir/rootfs/home/autoware/Autoware/install/setup.bash" ]]; then
  echo 'Autoware 설치가 필요합니다: python3 openplanner_runtime/install_runtime.py' >&2
  exit 1
fi
mkdir -p "$runtime_dir/shared" "$runtime_dir/rootfs/home/autoware/.ros"
python3 "$runtime_dir/configure_transfer.py"
transfer_session_dir="$(mktemp -d /tmp/morai-runtime-manager.XXXXXX)"
transfer_socket="$transfer_session_dir/transfer.sock"
python3 "$runtime_dir/transfer_supervisor.py" --socket "$transfer_socket" &
transfer_supervisor_pid=$!
python3 "$runtime_dir/transfer_supervisor.py" --socket "$transfer_socket.bev" --camera --owner "$$" &
bev_supervisor_pid=$!
runtime_pid=''
cleanup() {
  if [[ -n "$runtime_pid" ]]; then kill -TERM -- "-$runtime_pid" 2>/dev/null || true; fi
  kill -TERM "$bev_supervisor_pid" 2>/dev/null || true
  wait "$bev_supervisor_pid" 2>/dev/null || true
  kill -TERM "$transfer_supervisor_pid" 2>/dev/null || true
  wait "$transfer_supervisor_pid" 2>/dev/null || true
  rm -rf -- "$transfer_session_dir"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for ((i=0; i<100; i++)); do
  [[ -S "$transfer_socket" ]] && break
  kill -0 "$transfer_supervisor_pid" 2>/dev/null || exit 1
  sleep 0.05
done
[[ -S "$transfer_socket" ]] || { echo 'Transfer supervisor did not start' >&2; exit 1; }
export LD_LIBRARY_PATH="$runtime_dir/tools/root/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
args=(-r "$runtime_dir/rootfs" -b /dev -b /proc -b /sys -b /tmp -b /etc/resolv.conf -b "$runtime_dir/shared:/home/autoware/shared_dir" -w /home/autoware)
if [[ -f "${XAUTHORITY:-$HOME/.Xauthority}" ]]; then
  args+=(-b "${XAUTHORITY:-$HOME/.Xauthority}:/home/autoware/.Xauthority")
fi
setsid "$runtime_dir/tools/root/usr/bin/proot" "${args[@]}" /usr/bin/env -i \
  HOME=/home/autoware USER=autoware LOGNAME=autoware PATH=/usr/local/bin:/usr/bin:/bin \
  DISPLAY="${DISPLAY:-:1}" XAUTHORITY=/home/autoware/.Xauthority \
  ROS_MASTER_URI="${AUTOWARE_ROS_MASTER_URI:-http://localhost:11311}" \
  MORAI_TRANSFER_SOCKET="$transfer_socket" \
  /bin/bash /home/autoware/shared_dir/run-manager.sh 9>&- &
runtime_pid=$!
wait "$runtime_pid"
