#!/usr/bin/env bash
set -e
nav_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$nav_dir/vehicle_kcity.sh" --navigate "$@"
