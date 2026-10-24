#!/usr/bin/env bash
set -euo pipefail
runtime_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 9>"$runtime_dir/.ros1-obstacles.lock"
flock -n 9 || { echo 'Obstacle display is already running.'; exit 0; }
owner_pid="$(pgrep -f '^python.* /home/autoware/Autoware/install/runtime_manager/lib/runtime_manager/runtime_manager_dialog.py$' | head -1 || true)"
node_args=()
if [[ -n "$owner_pid" ]]; then node_args+=(--owner "$owner_pid"); fi
node_args+=("$@")
"$runtime_dir/tools/root/usr/bin/proot" -r "$runtime_dir/rootfs" -b /dev -b /proc -b /sys -b /tmp \
  -b /etc/hosts -b /etc/resolv.conf -b "$runtime_dir/shared:/home/autoware/shared_dir" -w /home/autoware \
  /usr/bin/env -i HOME=/home/autoware PATH=/usr/bin:/bin ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  /bin/bash -c 'node_args=("$@"); set --; source /opt/ros/melodic/setup.bash; source /home/autoware/Autoware/install/setup.bash; exec python /home/autoware/shared_dir/lidar-obstacle-display.py "${node_args[@]}"' \
  obstacles "${node_args[@]}" 9>&-
