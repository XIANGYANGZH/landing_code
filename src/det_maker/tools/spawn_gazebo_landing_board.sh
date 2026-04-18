#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
MODEL_ROOT="${PROJECT_DIR}/gazebo"
MODEL_DIR="${MODEL_ROOT}/landing_board_zxy"
TEXTURE_DIR="${MODEL_DIR}/materials/textures"
BOARD_TEXTURE_FILE="${TEXTURE_DIR}/multiscale_aruco_board.png"
BOARD_CONFIG_FILE="${TEXTURE_DIR}/multiscale_aruco_board_config.yaml"
BOARD_REGENERATE="${LANDING_BOARD_REGENERATE:-0}"
BOARD_LAYOUT="${LANDING_BOARD_LAYOUT:-landing_zxy}"

WORLD_NAME="${WORLD_NAME:-default}"
MODEL_NAME="${MODEL_NAME:-landing_board_zxy}"
POSE_X="${1:-0.0}"
POSE_Y="${2:-0.0}"
POSE_Z="${3:-0.001}"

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

gz model -m "${MODEL_NAME}" -w "${WORLD_NAME}" -d >/dev/null 2>&1 || true
spawn_output="$(
  gz model -m "${MODEL_NAME}" \
    -w "${WORLD_NAME}" \
    -f "${MODEL_DIR}/model.sdf" \
    -x "${POSE_X}" \
    -y "${POSE_Y}" \
    -z "${POSE_Z}" 2>&1
)"

if [[ "${spawn_output}" == *"An instance of Gazebo is not running."* ]]; then
  echo "${spawn_output}" >&2
  echo "No running Gazebo instance was found. Start Gazebo first, or use tools/run_landing_zxy_with_board_world.sh." >&2
  exit 1
fi

echo "${spawn_output}"
echo "Spawned ${MODEL_NAME} into world ${WORLD_NAME} at (${POSE_X}, ${POSE_Y}, ${POSE_Z})"
echo "Model path: ${MODEL_DIR}"
