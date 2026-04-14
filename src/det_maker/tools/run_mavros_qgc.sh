#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_DIR="$(cd "${PROJECT_DIR}/../.." && pwd)"

source /opt/ros/noetic/setup.bash
source "${WORKSPACE_DIR}/devel/setup.bash"
source "${PROJECT_DIR}/tools/ros_local_env.sh"

FCU_URL="${FCU_URL:-udp://:14540@127.0.0.1:14557}"
GCS_URL="${GCS_URL:-udp://@127.0.0.1:14550}"

exec roslaunch det_maker px4.launch fcu_url:="${FCU_URL}" gcs_url:="${GCS_URL}"
