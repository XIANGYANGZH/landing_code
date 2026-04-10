#!/bin/bash
source ../devel/setup.sh
{
# 启动mavros
gnome-terminal -t "mavros" -x bash -c "roslaunch mavros px4.launch;exec bash"
sleep 3s
# mid360
gnome-terminal -t "livox_ros_driver2" -x bash -c "roslaunch livox_ros_driver2 msg_MID360.launch;exec bash"
sleep 3s
# fast_lio
gnome-terminal -t "fast_lio" -x bash -c "roslaunch fast_lio mapping_mid360.launch;exec bash"
sleep 3s
# vision pose
gnome-terminal -t "vision_to_mavros" -x bash -c "roslaunch vision_to_mavros mid360_tf_to_mavros.launch  ;exec bash"
sleep 3s
}&

