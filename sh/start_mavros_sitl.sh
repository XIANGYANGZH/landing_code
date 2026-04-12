#!/bin/bash
set -euo pipefail

source /opt/ros/noetic/setup.bash

FCU_URL="${FCU_URL:-udp://:14540@127.0.0.1:14580}"

roslaunch mavros px4.launch fcu_url:="$FCU_URL"
