#!/usr/bin/env bash
# Acceptance continuation. Run inside the test VM using its authenticated X11 desktop.
set -eu
cd "$(dirname "$0")/.."
helper="$HOME/ros2_ws/experiment2_results/scripts/desktop_exec.py"
out=evidence/full
while tmux has-session -t full_suite 2>/dev/null; do sleep 2; done
tmux send-keys -t full_run C-c
while tmux has-session -t full_run 2>/dev/null; do sleep 1; done
bash scripts/ros-env colcon build --base-paths src --symlink-install > "$out/final-build.log" 2>&1
stop() {
  tmux send-keys -t full_recheck C-c
  until ! tmux has-session -t full_recheck 2>/dev/null; do sleep 1; done
}
ready() {
  for _ in $(seq 1 50); do
    if grep -q 'lifecycle_manager_navigation.*Managed nodes are active' "$1"; then
      sleep 4
      return
    fi
    sleep 1
  done
  return 1
}
export ROS_DOMAIN_ID=114
tmux new-session -d -s full_recheck "ROS_DOMAIN_ID=114 QT_QPA_PLATFORM=xcb GAZEBO_MODEL_DATABASE_URI= python3 '$helper' bash scripts/ros-env ros2 launch hospital_bringup full_system.launch.py gui:=false rviz:=false person:=false > $out/restart.log 2>&1"
ready "$out/restart.log"
bash scripts/ros-env python3 scripts/check_full.py nurse_station --single   --deploy-person src/hospital_bringup/worlds/person.sdf --release-person   --output "$out/screenshots" --record runtime/traffic-final.avi > "$out/restart-task.log" 2>&1
bash scripts/ros-env python3 scripts/check_full.py ward_b --single --cancel   --output "$out/screenshots" > "$out/cancel.log" 2>&1
stop

sed -E 's/    ward_b: .*/    ward_b: [100.0, 100.0, 0.0]/'   src/hospital_mission/config/locations.yaml > "$out/unreachable.yaml"
export ROS_DOMAIN_ID=115
tmux new-session -d -s full_recheck "ROS_DOMAIN_ID=115 QT_QPA_PLATFORM=xcb GAZEBO_MODEL_DATABASE_URI= python3 '$helper' bash scripts/ros-env ros2 launch hospital_bringup full_system.launch.py gui:=false rviz:=false person:=false mission_config:=$PWD/$out/unreachable.yaml > $out/failure-system.log 2>&1"
ready "$out/failure-system.log"
bash scripts/ros-env python3 scripts/check_full.py "deliver ward_b"   --output "$out/screenshots" > "$out/t7.log" 2>&1
stop

export ROS_DOMAIN_ID=116
tmux new-session -d -s full_recheck "ROS_DOMAIN_ID=116 QT_QPA_PLATFORM=xcb GAZEBO_MODEL_DATABASE_URI= python3 '$helper' bash scripts/ros-env ros2 launch hospital_bringup navigation.launch.py gui:=false rviz:=false > $out/m1-system.log 2>&1"
ready "$out/m1-system.log"
bash scripts/ros-env python3 scripts/check_full.py nurse_station --single   --output "$out/screenshots" > "$out/t1.log" 2>&1
stop
