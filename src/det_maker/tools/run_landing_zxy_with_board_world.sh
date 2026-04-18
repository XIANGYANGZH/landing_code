#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-/home/zxy/my_project/PX4-Autopilot}"
BUILD_DIR="${PX4_BUILD_DIR:-${PX4_DIR}/build/px4_sitl_default}"
MODEL_ROOT="${PROJECT_DIR}/gazebo"
WORLD_FILE="${LANDING_WORLD_FILE:-${PROJECT_DIR}/gazebo/worlds/landing_zxy_board.world}"
TEXTURE_DIR="${MODEL_ROOT}/landing_board_zxy/materials/textures"
BOARD_TEXTURE_FILE="${TEXTURE_DIR}/multiscale_aruco_board.png"
BOARD_CONFIG_FILE="${TEXTURE_DIR}/multiscale_aruco_board_config.yaml"
BOARD_REGENERATE="${LANDING_BOARD_REGENERATE:-0}"
BOARD_LAYOUT="${LANDING_BOARD_LAYOUT:-landing_zxy}"

mkdir -p "${TEXTURE_DIR}"

if [[ "${BOARD_REGENERATE}" == "1" || ! -f "${BOARD_TEXTURE_FILE}" || ! -f "${BOARD_CONFIG_FILE}" ]]; then
  echo "[landing_board] generating texture (layout=${BOARD_LAYOUT})"
  python3 "${SCRIPT_DIR}/generate_multiscale_aruco_board.py" \
    --dictionary-id 20 \
    --layout "${BOARD_LAYOUT}" \
    --board-width-mm 100 \
    --board-height-mm 100 \
    --dpi 600 \
    --output-dir "${TEXTURE_DIR}"
else
  echo "[landing_board] using existing texture: ${BOARD_TEXTURE_FILE}"
  echo "[landing_board] set LANDING_BOARD_REGENERATE=1 to force regeneration"
fi

export GAZEBO_MODEL_PATH="${MODEL_ROOT}${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"
export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"
export PX4_SITL_WORLD="${WORLD_FILE}"
export ROS_VERSION="${ROS_VERSION:-1}"

exec "${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_run.sh" \
  "${BUILD_DIR}/bin/px4" \
  "none" \
  "landing_zxy" \
  "none" \
  "${PX4_DIR}" \
  "${BUILD_DIR}"
