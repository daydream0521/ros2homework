#!/usr/bin/env bash
cd "$(dirname "$0")/.." || exit
env=(bash scripts/ros-env)
"${env[@]}" ros2 topic list
"${env[@]}" ros2 topic info /cmd_vel --verbose
timeout 10 "${env[@]}" ros2 topic echo /scan --once --field header
timeout 10 "${env[@]}" ros2 topic echo /odom --once --field header
timeout 10 "${env[@]}" ros2 topic echo /camera/image_raw --once --field header
timeout 8 "${env[@]}" ros2 run tf2_ros tf2_echo map base_scan
