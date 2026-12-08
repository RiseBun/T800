#!/usr/bin/env bash
set -eo pipefail
EMBUDDY_LIDAR_VIEW_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /app/applications/install/bringup/ros_env.sh
source "$EMBUDDY_LIDAR_VIEW_DIR/../install/setup.bash"
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1
export __GLX_VENDOR_LIBRARY_NAME=mesa
if [ -z "${DISPLAY:-}" ]; then
  echo 'DISPLAY为空：请在MobaXterm启用X11-forwarding后重新连接。' >&2
  exit 1
fi
exec rviz2 -d "$EMBUDDY_LIDAR_VIEW_DIR/../src/embuddy_bringup/rviz/lidar_live_3d.rviz"
