#!/usr/bin/env bash
set -eo pipefail
ws_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
bag_path=${1:-/home/ubuntu/t800_dev/odin_test_20261126_145531/normalized_odom_sample}
capture_dir=${2:-$ws_root/data/offline_$(date +%Y%m%d_%H%M%S)}
source /opt/ros/humble/setup.bash
source "$ws_root/install/setup.bash"
set -u
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI
test -f "$bag_path/metadata.yaml"
mkdir -p "$(dirname "$capture_dir")"
ros2 run embuddy_mapping cloud_accumulator --ros-args \
  -p cloud_topic:=/odin_replay/cloud/slam \
  -p expected_frame:=odin_replay/odom \
  -p duration_sec:=14.0 \
  -p output_dir:="$capture_dir" > "$capture_dir.log" 2>&1 &
collector_pid=$!
player_pid=
cleanup() {
  kill -INT "$collector_pid" 2>/dev/null || true
  if test -n "$player_pid"; then kill -INT "$player_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
ros2 bag play "$bag_path" --clock 100 --delay 2 \
  > "$capture_dir.player.log" 2>&1 &
player_pid=$!
wait "$collector_pid"
wait "$player_pid"
trap - EXIT
cat "$capture_dir/capture.json"
