#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

source /opt/ros/noetic/setup.bash
source "${PROJECT_DIR}/tools/ros_local_env.sh"

exec python3 "${PROJECT_DIR}/scripts/publish_gazebo_vision_pose.py" _max_rate_hz:=60.0
