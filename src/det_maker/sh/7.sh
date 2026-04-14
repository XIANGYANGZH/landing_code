#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_DIR="$(cd "${PROJECT_DIR}/../.." && pwd)"
ARGS=("$@")

# Prevent setup scripts from seeing script CLI args (e.g. --help).
set --

source /opt/ros/noetic/setup.bash
source "${WORKSPACE_DIR}/devel/setup.bash"
source "${PROJECT_DIR}/tools/ros_local_env.sh"

exec rosrun det_maker plot_tracking.py "${ARGS[@]}"
