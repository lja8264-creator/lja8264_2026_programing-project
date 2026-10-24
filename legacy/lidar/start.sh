#!/usr/bin/env bash
set -e
lidar_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$lidar_dir/../autoware_runtime/env.sh"
exec ros2 launch "$lidar_dir/view.launch.py" "$@"
