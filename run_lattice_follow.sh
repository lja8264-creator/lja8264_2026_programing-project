#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$workspace/run_map_obstacles.sh" auto_safety_recovery:=true traffic_light_fsm:=true "$@" max_speed_kmh:=50.0 lidar_x_max:=90.0 minimum_horizon_m:=35.0 maximum_horizon_m:=100.0 horizon_time_s:=8.0 inspection_only:=false follow_lattice_route:=true lattice_enabled:=true fixed_speed:=true drive_enabled:=true auto_start:=true
