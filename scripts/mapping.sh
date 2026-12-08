#!/usr/bin/env bash
# One terminal: Odin mapping + RViz; Ctrl+C finalizes the map and raw bag.
set -e
EMBUDDY_SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /app/applications/install/bringup/ros_env.sh
source "$EMBUDDY_SCRIPT_DIR/../install/setup.bash"
export OPENBLAS_NUM_THREADS=1
exec python3 "$EMBUDDY_SCRIPT_DIR/mapping_console.py" "$@"
