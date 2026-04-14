#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_DIR="$(cd "${PROJECT_DIR}/../.." && pwd)"

source /opt/ros/noetic/setup.bash
source "${WORKSPACE_DIR}/devel/setup.bash"
source "${PROJECT_DIR}/tools/ros_local_env.sh"

exec python3 "${WORKSPACE_DIR}/src/demo_try/offboard_keyboard.py"
