#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export YOLO_CONFIG_DIR="$workspace/.cache/ultralytics"
python_bin="$workspace/.venv-traffic/bin/python"
if [[ ! -x "$python_bin" ]]; then
  echo '.venv-traffic Python 환경이 없습니다.' >&2
  exit 1
fi
exec "$python_bin" "$workspace/external/MORAI_LABELING_FINAL/LABELING_FINAL.py" "$@"
