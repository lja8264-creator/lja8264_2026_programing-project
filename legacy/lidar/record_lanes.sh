#!/usr/bin/env bash
set -e
lane_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$lane_dir/record_map.sh" --features lanes --lane-intensity 100 --voxel 0.1 --scan-hz 2 --max-points 150000 "$@"
