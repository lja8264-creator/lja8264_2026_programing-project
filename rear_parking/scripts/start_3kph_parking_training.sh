#!/usr/bin/env bash
set -euo pipefail
PARKING_3KPH_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PARKING_3KPH_ROOT"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$PARKING_3KPH_ROOT/.venv-parking/bin/python" -m parking_rl.maneuver_speed_training "$@"
