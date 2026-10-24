#!/usr/bin/env bash
set -e
vehicle_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$vehicle_dir/vehicle.sh" --sim-origin 302459.942 4122635.537 28.991 "$@"
