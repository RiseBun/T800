#!/bin/bash
# 启动 T800 语音对话 ROS2 节点（t800_voice_node）

: "${XDG_RUNTIME_DIR:=/run/user/$(id -u)}"
: "${PULSE_SERVER:=unix:${XDG_RUNTIME_DIR}/pulse/native}"
export XDG_RUNTIME_DIR PULSE_SERVER
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-69}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file:///app/applications/install/bringup/cyclonedds.xml}"

if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [ -f /home/ubuntu/embuddy_ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /home/ubuntu/embuddy_ws/install/setup.bash
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 降低高负载点云后处理进程调度优先级，确保 Orin 满载时音频播放不卡顿（不影响定位精度）
for pname in post_process_no pointcloud_repr; do
  for pid in $(pgrep -u "$(id -u)" -x "$pname" 2>/dev/null || true); do
    renice +10 -p "$pid" >/dev/null 2>&1 || true
  done
done

exec python3 -u "${SCRIPT_DIR}/t800_voice_ros2.py" "$@"
