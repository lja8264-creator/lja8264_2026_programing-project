#!/usr/bin/env bash
# Source this file in each terminal used for decision debugging.
decision_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$decision_workspace/install/setup.bash"
decision_vendor="$decision_workspace/vendor/velodyne/root/opt/ros/jazzy"
export AMENT_PREFIX_PATH="$decision_vendor:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$decision_vendor/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$decision_vendor/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE="$decision_workspace/config/fastdds_local.xml"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset ROS_STATIC_PEERS decision_vendor decision_workspace
