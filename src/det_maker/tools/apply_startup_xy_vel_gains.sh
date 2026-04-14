#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_DIR="$(cd "${PROJECT_DIR}/../.." && pwd)"

source /opt/ros/noetic/setup.bash
source "${WORKSPACE_DIR}/devel/setup.bash"
source "${PROJECT_DIR}/tools/ros_local_env.sh"

TARGET_P="${STARTUP_MPC_XY_VEL_P_ACC:-5.0}"
TARGET_D="${STARTUP_MPC_XY_VEL_D_ACC:-0.6}"
TARGET_COM_RC_IN_MODE="${STARTUP_COM_RC_IN_MODE:-1}"
WAIT_TIMEOUT_SEC="${STARTUP_PARAM_WAIT_TIMEOUT_SEC:-180}"
DEADLINE=$((SECONDS + WAIT_TIMEOUT_SEC))

wait_param_exists() {
  local param_id="$1"
  until rosrun mavros mavparam get "${param_id}" >/dev/null 2>&1; do
    if (( SECONDS >= DEADLINE )); then
      echo "[PX4 startup tune] Timeout waiting for param ${param_id}" >&2
      return 1
    fi
    sleep 1
  done
}

set_param_with_retry() {
  local param_id="$1"
  local param_value="$2"
  local attempts=0
  local max_attempts=8
  while (( attempts < max_attempts )); do
    if rosrun mavros mavparam set "${param_id}" "${param_value}" >/dev/null 2>&1; then
      echo "[PX4 startup tune] Set ${param_id}=${param_value}"
      return 0
    fi
    attempts=$((attempts + 1))
    sleep 1
  done
  echo "[PX4 startup tune] Failed to set ${param_id}=${param_value}" >&2
  return 1
}

resolve_param_id() {
  local candidate
  for candidate in "$@"; do
    if rosrun mavros mavparam get "${candidate}" >/dev/null 2>&1; then
      echo "${candidate}"
      return 0
    fi
  done
  return 1
}

echo "[PX4 startup tune] Waiting for MAVROS param service..."
until rosservice type /mavros/param/set >/dev/null 2>&1; do
  if (( SECONDS >= DEADLINE )); then
    echo "[PX4 startup tune] Timeout waiting for /mavros/param/set" >&2
    exit 1
  fi
  sleep 1
done

echo "[PX4 startup tune] Waiting for FCU connection..."
until rostopic echo -n 1 /mavros/state 2>/dev/null | grep -q "connected: True"; do
  if (( SECONDS >= DEADLINE )); then
    echo "[PX4 startup tune] Timeout waiting for /mavros/state connected" >&2
    exit 1
  fi
  sleep 1
done

P_PARAM_ID="$(resolve_param_id MPC_XY_VEL_P_ACC MPC_XY_VEL_P || true)"
D_PARAM_ID="$(resolve_param_id MPC_XY_VEL_D_ACC MPC_XY_VEL_D || true)"

if [[ -z "${P_PARAM_ID}" || -z "${D_PARAM_ID}" ]]; then
  echo "[PX4 startup tune] Could not resolve XY velocity gain param IDs on current firmware." >&2
  exit 1
fi

wait_param_exists "${P_PARAM_ID}"
wait_param_exists "${D_PARAM_ID}"

echo "[PX4 startup tune] Setting ${P_PARAM_ID}=${TARGET_P}"
set_param_with_retry "${P_PARAM_ID}" "${TARGET_P}"
echo "[PX4 startup tune] Setting ${D_PARAM_ID}=${TARGET_D}"
set_param_with_retry "${D_PARAM_ID}" "${TARGET_D}"

echo "[PX4 startup tune] Applying offboard-sim failsafe profile"
set_param_with_retry COM_RC_IN_MODE "${TARGET_COM_RC_IN_MODE}"
set_param_with_retry COM_RCL_EXCEPT 4
set_param_with_retry COM_DLL_EXCEPT 4
set_param_with_retry COM_OF_LOSS_T 10.0
set_param_with_retry COM_OBL_RC_ACT 5

echo "[PX4 startup tune] Startup XY velocity gains applied (COM_RC_IN_MODE=${TARGET_COM_RC_IN_MODE})."
