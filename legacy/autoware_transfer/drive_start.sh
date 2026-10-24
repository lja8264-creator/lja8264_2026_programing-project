#!/usr/bin/env bash
set -e
transfer_drive_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$transfer_drive_dir/env.sh"
export ROS_DOMAIN_ID=87
ros2 service call /morai_transfer/start std_srvs/srv/Trigger '{}'
