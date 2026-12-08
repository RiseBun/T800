#!/usr/bin/env bash
set -e
EMBUDDY_VIEW_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /app/applications/install/bringup/ros_env.sh
source "$EMBUDDY_VIEW_DIR/../install/setup.bash"
export OPENBLAS_NUM_THREADS=1
exec python3 "$EMBUDDY_VIEW_DIR/view_floor_map.py" "${1:-$EMBUDDY_VIEW_DIR/../data/maps/room_20261126_v2}" "${@:2}"
