#!/bin/bash
pkill -9 -f gzserver
pkill -9 -f gzclient
sleep 1
source /opt/ros/humble/setup.bash
source ~/abu_robocon_ws/install/setup.bash
ros2 launch abu_arena_sim arena.launch.py
