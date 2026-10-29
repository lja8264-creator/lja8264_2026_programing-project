#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$workspace/run_map_obstacles.sh" "$@" inspection_only:=false follow_lattice_route:=true lattice_enabled:=true fixed_speed:=true drive_enabled:=true auto_start:=true
