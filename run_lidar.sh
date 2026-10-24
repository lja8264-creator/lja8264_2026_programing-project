#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec 9>"$workspace/.lidar.lock"
if ! flock -n 9; then
  echo 'LiDAR session is already running; use ./stop_lidar.sh first.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
# Reuse only the existing, hash-verified Velodyne debs in a workspace-local prefix.
lidar_vendor="$workspace/vendor/velodyne/root/opt/ros/jazzy"
export AMENT_PREFIX_PATH="$lidar_vendor:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$lidar_vendor/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$lidar_vendor/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-13}"
printf '%s\n' "$$" > "$workspace/.lidar.pid"
exec ros2 launch morai_lidar_perception lidar.launch.py start_driver:=true "$@"
