#!/usr/bin/env bash
set -euo pipefail
EMBUDDY_PREVIEW_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$EMBUDDY_PREVIEW_DIR/localize.sh" --navigation-preview "$@"
