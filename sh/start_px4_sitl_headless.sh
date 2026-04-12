#!/bin/bash
set -euo pipefail

PX4_DIR="${PX4_DIR:-/home/zxy/my_project/PX4-Autopilot-1.16}"
MODEL="${PX4_MODEL:-iris}"
WORLD="${PX4_WORLD:-none}"

export HEADLESS=1
export PX4_NO_FOLLOW_MODE=1

"$PX4_DIR/Tools/simulation/gazebo-classic/sitl_run.sh" \
  "$PX4_DIR/build/px4_sitl_default/bin/px4" \
  none \
  "$MODEL" \
  "$WORLD" \
  "$PX4_DIR" \
  "$PX4_DIR/build/px4_sitl_default"
