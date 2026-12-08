#!/usr/bin/env bash
# Synthetic Nav2 + command writer laboratory. Never uses the factory ROS domain.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
LAB="${EMBUDDY_NAV_LAB:-/home/ubuntu/embuddy_navigation_lab}"
OVERLAY="${EMBUDDY_NAV2_OVERLAY:-/home/ubuntu/embuddy_nav2_overlay}"
source /app/applications/install/bringup/ros_env.sh
source "$ROOT/install/setup.bash"
if [ ! -f "$OVERLAY/env.sh" ]; then
  echo 'Private Nav2 runtime missing. Prepare it with prepare_nav2_overlay.py first.' >&2
  exit 1
fi
source "$OVERLAY/env.sh"
if [ "${1:-}" = '--build-writer' ]; then
  mkdir -p "$LAB"
  cd "$LAB"
  colcon build --base-paths "$ROOT/src/embuddy_navigation_interfaces" "$ROOT/src/embuddy_command_writer" \
    --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
  exit 0
fi
if [ ! -f "$LAB/install/setup.bash" ]; then
  echo 'Independent writer laboratory is not built. Run navigation_lab.sh --build-writer.' >&2
  exit 1
fi
source "$LAB/install/setup.bash"
unset CYCLONEDDS_URI
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$ROOT/scripts${PYTHONPATH:+:$PYTHONPATH}"
case_name="${1:-straight}"
case "$case_name" in
  straight|left|right|detour|obstacle_resume|obstacle_short_pause|controller_stall|route) ;;
  *) echo 'Unsupported synthetic test case' >&2; exit 1 ;;
esac
output="$ROOT/data/navigation_lab/$(date +%Y%m%d_%H%M%S)_${case_name}_$$"
exec python3 "$ROOT/tests/ros/validate_nav2_closed_loop.py" --case "$case_name" --output "$output"
