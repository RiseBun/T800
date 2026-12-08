#!/usr/bin/env bash
set -eo pipefail
EMBUDDY_EXECUTE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /app/applications/install/bringup/ros_env.sh
source "$EMBUDDY_EXECUTE_DIR/../install/setup.bash"
export OPENBLAS_NUM_THREADS=1
exec python3 "$EMBUDDY_EXECUTE_DIR/navigation_executor.py" "$@"
