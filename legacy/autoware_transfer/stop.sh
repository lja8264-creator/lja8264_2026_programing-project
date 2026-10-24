#!/usr/bin/env bash
set -e
transfer_stop_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$transfer_stop_dir/env.sh"
export ROS_DOMAIN_ID=87
ros2 service call /morai_transfer/stop std_srvs/srv/Trigger '{}'
