#!/usr/bin/env bash
set -e
aw_view_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$aw_view_dir/env.sh"
if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo '화면 연결이 없습니다. 데스크톱 터미널에서 실행하세요.' >&2
  exit 1
fi
exec ros2 run rviz2 rviz2 -d "$aw_view_dir/autoware.rviz" "$@"
