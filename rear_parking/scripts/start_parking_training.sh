#!/usr/bin/env bash
set -euo pipefail
PARKING_TRAIN_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PARKING_TRAIN_ROOT"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$PARKING_TRAIN_ROOT/.venv-parking/bin/python" -m parking_rl.parking_curriculum launch "$@"
