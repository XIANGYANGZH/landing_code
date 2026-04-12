#!/bin/bash
set -euo pipefail

PX4_DIR="${PX4_DIR:-/home/zxy/my_project/PX4-Autopilot-1.16}"

cd "$PX4_DIR"
CCACHE_DISABLE=1 make -j1 px4_sitl gazebo-classic
