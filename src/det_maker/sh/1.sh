#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

# Fixed Windows-side QGC endpoint for this setup (override if needed).
export QGC_PORT="${QGC_PORT:-6666}"
export QGC_HOST="${QGC_HOST:-172.21.48.1}"
export QGC_TARGETS="${QGC_TARGETS:-${QGC_HOST}:${QGC_PORT}}"

exec bash "${PROJECT_DIR}/tools/run_mavros_qgc.sh"
