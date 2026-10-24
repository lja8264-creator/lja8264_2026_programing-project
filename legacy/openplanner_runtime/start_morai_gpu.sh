#!/usr/bin/env bash
set -euo pipefail
launcher_dir=/home/a/Applications/MORAI/MoraiLauncher_Lin
if ! nvidia-smi >/dev/null 2>&1; then
  echo 'NVIDIA GPU가 아직 인식되지 않습니다. 드라이버 설치 상태와 재부팅 여부를 확인하세요.' >&2
  exit 1
fi
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
export __VK_LAYER_NV_optimus=NVIDIA_only
cd "$launcher_dir"
exec /bin/sh ./MORAISim.sh
