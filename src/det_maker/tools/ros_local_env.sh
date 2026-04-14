#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOCAL_SIM_DIR="${PROJECT_DIR}/sim_bundle"
LOCAL_PX4_BUILD="${LOCAL_SIM_DIR}/px4_sitl"
LOCAL_GAZEBO_MODELS="${LOCAL_SIM_DIR}/models"

PX4_DIR="${PX4_DIR:-/home/zxy/my_project/PX4-Autopilot}"
PX4_BUILD_DIR="${PX4_BUILD_DIR:-${PX4_DIR}/build/px4_sitl_default}"
PX4_GAZEBO_MODELS="${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
PX4_GAZEBO_BUILD="${PX4_BUILD_DIR}/build_gazebo-classic"

if [[ -d "${LOCAL_PX4_BUILD}" ]]; then
    PX4_GAZEBO_BUILD="${LOCAL_PX4_BUILD}/build_gazebo-classic"
fi

if [[ -d "${LOCAL_GAZEBO_MODELS}" ]]; then
    PX4_GAZEBO_MODELS="${LOCAL_GAZEBO_MODELS}"
fi

export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
export ROS_HOSTNAME="${ROS_HOSTNAME:-127.0.0.1}"
export ROS_IP="${ROS_IP:-127.0.0.1}"

export GAZEBO_MODEL_PATH="${PROJECT_DIR}/gazebo:${PX4_GAZEBO_MODELS}${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"
export GAZEBO_PLUGIN_PATH="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:/opt/ros/noetic/lib:${PX4_GAZEBO_BUILD}${GAZEBO_PLUGIN_PATH:+:${GAZEBO_PLUGIN_PATH}}"
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins:/opt/ros/noetic/lib:${PX4_GAZEBO_BUILD}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export GAZEBO_MODEL_DATABASE_URI="${GAZEBO_MODEL_DATABASE_URI:-}"
