#!/usr/bin/env bash
set -e
EMBUDDY_LOCALIZE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /app/applications/install/bringup/ros_env.sh
source "$EMBUDDY_LOCALIZE_DIR/../install/setup.bash"
export OPENBLAS_NUM_THREADS=1
exec python3 "$EMBUDDY_LOCALIZE_DIR/localize_console.py" "$@"
