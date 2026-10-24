#!/usr/bin/env bash
# Source this file. Isolated official deb packages; system /opt/ros remains unchanged.
source /opt/ros/jazzy/setup.bash
aw_local_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/root"
aw_local_prefix="$aw_local_root/opt/ros/jazzy"
export AMENT_PREFIX_PATH="$aw_local_prefix:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$aw_local_prefix:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$aw_local_prefix/lib:$aw_local_root/usr/lib/x86_64-linux-gnu:$aw_local_root/usr/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$aw_local_prefix/lib/python3.12/site-packages:$aw_local_prefix/local/lib/python3.12/dist-packages:$aw_local_root/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
export PATH="$aw_local_prefix/bin:${PATH}"
unset aw_local_root aw_local_prefix
