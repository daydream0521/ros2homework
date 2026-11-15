#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
out=evidence/full
helper="$HOME/ros2_ws/experiment2_results/scripts/desktop_exec.py"
export ROS_DOMAIN_ID=120
start() {
  local person=$1 log=$2
  tmux new-session -d -s full_guard "ROS_DOMAIN_ID=$ROS_DOMAIN_ID QT_QPA_PLATFORM=xcb GAZEBO_MODEL_DATABASE_URI= python3 '$helper' bash scripts/ros-env ros2 launch hospital_bringup full_system.launch.py gui:=false rviz:=false person:=$person vision_config:=$PWD/$out/traffic-4hz.yaml > $log 2>&1"
  for _ in $(seq 1 50); do
    if grep -q 'lifecycle_manager_navigation.*Managed nodes are active' "$log"; then
      sleep 3
      return
    fi
    sleep 1
  done
  return 1
}
stop() {
  tmux send-keys -t full_guard C-c
  until ! tmux has-session -t full_guard 2>/dev/null; do sleep 1; done
}
start false "$out/stop-system.log"
bash scripts/ros-env python3 scripts/check_full.py nurse_station --single \
  --deploy-person src/hospital_bringup/worlds/person.sdf --deploy-distance 1.72 --release-person \
  --output "$out/final-capture" --record runtime/traffic-final-stop.avi > "$out/stop-task.log" 2>&1 || true
stop
export ROS_DOMAIN_ID=121
start true "$out/vision-system.log"
bash scripts/ros-env python3 scripts/check_full.py observe --observe-seconds 16 \
  --output "$out/vision-capture" > "$out/t2.log" 2>&1 || true
stop
