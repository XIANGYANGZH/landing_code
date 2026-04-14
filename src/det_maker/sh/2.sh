#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

STARTUP_MPC_XY_VEL_P_ACC="${STARTUP_MPC_XY_VEL_P_ACC:-5.0}" \
STARTUP_MPC_XY_VEL_D_ACC="${STARTUP_MPC_XY_VEL_D_ACC:-0.6}" \
STARTUP_COM_RC_IN_MODE="${STARTUP_COM_RC_IN_MODE:-1}" \
  bash "${PROJECT_DIR}/tools/apply_startup_xy_vel_gains.sh" &

exec bash "${PROJECT_DIR}/tools/run_landing_zxy_with_board_world.sh"
