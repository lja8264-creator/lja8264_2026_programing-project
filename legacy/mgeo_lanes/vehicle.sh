#!/usr/bin/env bash
set -e
vehicle_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
exec /usr/bin/python3 "$vehicle_dir/vehicle.py" "$@"
