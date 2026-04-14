#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOCAL_SIM_DIR="${PROJECT_DIR}/sim_bundle"
LOCAL_MODEL_ROOT="${LOCAL_SIM_DIR}/models"
LOCAL_PX4_DIR="${LOCAL_SIM_DIR}/px4_sitl"
MODEL_ROOT="${PROJECT_DIR}/gazebo"
WORLD_FILE="${PROJECT_DIR}/gazebo/worlds/landing_zxy_board.world"
TEXTURE_DIR="${MODEL_ROOT}/landing_board_zxy/materials/textures"

PX4_DIR="${PX4_DIR:-/home/zxy/my_project/PX4-Autopilot}"
BUILD_DIR="${PX4_BUILD_DIR:-${PX4_DIR}/build/px4_sitl_default}"

mkdir -p "${TEXTURE_DIR}"

python3 "${SCRIPT_DIR}/generate_multiscale_aruco_board.py" \
  --dictionary-id 20 \
  --layout landing_zxy \
  --board-width-mm 100 \
  --board-height-mm 100 \
  --dpi 600 \
  --output-dir "${TEXTURE_DIR}"

if [[ -x "${LOCAL_PX4_DIR}/bin/px4" ]]; then
  PX4_BIN="${LOCAL_PX4_DIR}/bin/px4"
  PX4_ETC_DIR="${LOCAL_PX4_DIR}/etc"
  PX4_PLUGIN_DIR="${LOCAL_PX4_DIR}/build_gazebo-classic"
  PX4_MODEL_DIR="${LOCAL_MODEL_ROOT}"
else
  PX4_BIN="${BUILD_DIR}/bin/px4"
  PX4_ETC_DIR="${BUILD_DIR}/etc"
  PX4_PLUGIN_DIR="${BUILD_DIR}/build_gazebo-classic"
  PX4_MODEL_DIR="${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
fi

export GAZEBO_MODEL_PATH="${MODEL_ROOT}:${PX4_MODEL_DIR}${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"
export GAZEBO_PLUGIN_PATH="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:/opt/ros/noetic/lib:${PX4_PLUGIN_DIR}${GAZEBO_PLUGIN_PATH:+:${GAZEBO_PLUGIN_PATH}}"
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:/opt/ros/noetic/lib:${PX4_PLUGIN_DIR}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"
export PX4_SIM_MODEL="gazebo-classic_landing_zxy"
export PX4_SIM_WORLD="${WORLD_FILE}"
export ROS_VERSION="${ROS_VERSION:-1}"

rootfs_dir="$(dirname "${PX4_ETC_DIR}")/rootfs"
mkdir -p "${rootfs_dir}"

sim_pid=0
gui_pid=0

cleanup() {
  set +e
  if [[ "${gui_pid}" -gt 0 ]]; then
    kill -9 "${gui_pid}" >/dev/null 2>&1 || true
  fi
  if [[ "${sim_pid}" -gt 0 ]]; then
    kill -9 "${sim_pid}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT

gzserver "${WORLD_FILE}" -s libgazebo_ros_api_plugin.so &
sim_pid=$!

while gz model --verbose --spawn-file="${PX4_MODEL_DIR}/landing_zxy/landing_zxy.sdf" --model-name=landing_zxy -x 1.01 -y 0.98 -z 0.83 2>&1 | grep -q "An instance of Gazebo is not running."; do
  sleep 1
done

if [[ -z "${HEADLESS:-}" ]]; then
  sleep 2
  gzclient --verbose &
  gui_pid=$!
fi

pushd "${rootfs_dir}" >/dev/null
if [[ -n "${NO_PXH:-}" ]]; then
  "${PX4_BIN}" -d "${PX4_ETC_DIR}"
else
  "${PX4_BIN}" "${PX4_ETC_DIR}"
fi
popd >/dev/null
