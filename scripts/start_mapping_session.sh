#!/usr/bin/env bash
set -e
source /app/applications/install/bringup/ros_env.sh
source /home/ubuntu/embuddy_ws/install/setup.bash
mkdir -p /home/ubuntu/embuddy_ws/data/operation
export OPENBLAS_NUM_THREADS=1
exec flock -n -E 73 /home/ubuntu/embuddy_ws/data/operation/mapping_session.lock ros2 run embuddy_mapping mapping_session "$@"
