#!/usr/bin/env bash
set -euo pipefail
runtime_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 9>"$runtime_dir/.ros1-lidar.lock"
flock -n 9 || { echo 'ROS 1 LiDAR is already running.'; exit 0; }
args=(-r "$runtime_dir/rootfs" -b /dev -b /proc -b /sys -b /tmp -b /etc/hosts -b /etc/resolv.conf
      -b "$runtime_dir/shared:/home/autoware/shared_dir" -w /home/autoware)
"$runtime_dir/tools/root/usr/bin/proot" "${args[@]}" /usr/bin/env -i \
  HOME=/home/autoware PATH=/usr/bin:/bin ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1 \
  /bin/bash -c 'lidar_args=("$@"); set --; source /opt/ros/melodic/setup.bash; source /home/autoware/Autoware/install/setup.bash; exec roslaunch /home/autoware/shared_dir/morai-ros1-lidar.launch "${lidar_args[@]}"' lidar "$@" 9>&-
