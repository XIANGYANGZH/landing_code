#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/noetic/setup.bash

echo "[PX4 tune] Applying offboard-sim failsafe profile"
rosrun mavros mavparam set COM_RC_IN_MODE 4
rosrun mavros mavparam set COM_RCL_EXCEPT 4
rosrun mavros mavparam set COM_DLL_EXCEPT 4
rosrun mavros mavparam set COM_OF_LOSS_T 10.0
rosrun mavros mavparam set COM_OBL_RC_ACT 5

echo "[PX4 tune] Applying hover-stability profile"
rosrun mavros mavparam set MPC_XY_P 1.20
rosrun mavros mavparam set MPC_XY_VEL_P_ACC 5.00
rosrun mavros mavparam set MPC_XY_VEL_I_ACC 0.35
rosrun mavros mavparam set MPC_XY_VEL_D_ACC 0.60
rosrun mavros mavparam set MPC_ACC_HOR 4.00
rosrun mavros mavparam set MPC_JERK_MAX 10.00

echo "[PX4 tune] Done. Reboot PX4 SITL if you want these persisted in the next run."
