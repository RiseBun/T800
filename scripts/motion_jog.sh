#!/usr/bin/env bash
set -eo pipefail
EMBUDDY_JOG_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /app/applications/install/bringup/ros_env.sh
exec python3 "$EMBUDDY_JOG_DIR/motion_jog.py" "$@"
