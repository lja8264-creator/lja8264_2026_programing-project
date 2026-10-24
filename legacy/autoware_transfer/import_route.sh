#!/usr/bin/env bash
set -e
transfer_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$transfer_dir/env.sh"
export ROS_DOMAIN_ID=87
exec python3 "$transfer_dir/route_client.py" "$@"
