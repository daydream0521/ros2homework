#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
out=$(realpath -m "$1")
mode=$2
shift 2
mkdir -p "$out"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-117}"
export GAZEBO_MODEL_DATABASE_URI=
gui=${V2_GUI:-false}
rviz=${V2_RVIZ:-false}
desktop="$HOME/ros2_ws/experiment2_results/scripts/desktop_exec.py"
if [[ -f "$desktop" ]]; then
  export QT_QPA_PLATFORM=xcb
  render=(python3 "$desktop")
else
  render=()
fi
session="hospital-v2-$ROS_DOMAIN_ID"
if tmux has-session -t "=$session" 2>/dev/null; then
  echo "Experiment session $session already exists" >&2
  exit 1
fi
stop() {
  for name in "$session-observe" "$session"; do
    tmux send-keys -t "$name":0.0 C-c 2>/dev/null || true
  done
  for _ in $(seq 1 12); do
    if ! tmux has-session -t "=$session" 2>/dev/null; then
      return
    fi
    sleep 1
  done
}
trap stop EXIT
launch_args=(gui:="$gui" rviz:="$rviz")
if [[ -n "${V3_CAMERA_WIDTH:-}" ]]; then launch_args+=(camera_width:="$V3_CAMERA_WIDTH"); fi
dds=()
for key in RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI \
  AMENT_PREFIX_PATH LD_LIBRARY_PATH ROS_LOG_DIR TMPDIR HOSPITAL_TF2_LIB PREDICTIVE_YIELD; do
  if [[ -v "$key" ]]; then
    dds+=(-e "$key=${!key}")
  fi
done
if [[ "$mode" == v3 ]]; then
  entry=hospital_v3.launch.py
  over=()
  if [[ -v V3_DOOR ]]; then
    over+=(door:="$V3_DOOR")
  fi
  if [[ -v V3_DOOR_MODE ]]; then
    over+=(door_mode:="$V3_DOOR_MODE")
  fi
  if [[ -v V3_PEDESTRIAN_CONFIG ]]; then
    over+=(pedestrian_config:="$V3_PEDESTRIAN_CONFIG")
  fi
  launch_args+=(pedestrian:="${V2_PEDESTRIAN:-false}" console:="${V3_CONSOLE:-false}"
                route_selection:="${V3_ROUTES:-true}" traffic_memory:="${V3_MEMORY:-true}"
                anomaly_capture:="$out/anomaly-images" "${over[@]}")
elif [[ "$mode" == original ]]; then
  entry=full_system.launch.py
  launch_args+=(person:=false)
else
  entry=dynamic_hospital.launch.py
  launch_args+=(mode:="$mode" pedestrian:="${V2_PEDESTRIAN:-true}" detour:="${V2_DETOUR:-true}")
  if [[ -v V2_MISSION_CONFIG ]]; then
    launch_args+=(mission_config:="$V2_MISSION_CONFIG")
  fi
  if [[ -v V2_PEDESTRIAN_CONFIG ]]; then
    launch_args+=(pedestrian_config:="$V2_PEDESTRIAN_CONFIG")
  fi
fi
ros_launch=(ros2)
if [[ -n "${V2_MISSION_PREFIX:-}" ]]; then
  ros_launch=(bash -c 'export AMENT_PREFIX_PATH="$1:$AMENT_PREFIX_PATH"; shift; exec ros2 "$@"' _ "$V2_MISSION_PREFIX")
fi
printf -v launch '%q ' "${render[@]}" bash scripts/ros-env "${ros_launch[@]}" launch hospital_bringup "$entry" "${launch_args[@]}"
tmux new-session -d "${dds[@]}" -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" -e "QT_QPA_PLATFORM=xcb" -e GAZEBO_MODEL_DATABASE_URI= -s "$session" "$launch > $(printf '%q' "$out/system.log") 2>&1"
for _ in $(seq 1 60); do
  if grep -q 'lifecycle_manager_navigation.*Managed nodes are active' "$out/system.log" &&
     grep -q 'Loaded .*CPU' "$out/system.log"; then
    break
  fi
  if ! tmux has-session -t "=$session" 2>/dev/null; then
    tail -40 "$out/system.log"
    exit 1
  fi
  sleep 1
done
grep -q 'lifecycle_manager_navigation.*Managed nodes are active' "$out/system.log"
grep -q 'Loaded .*CPU' "$out/system.log"
observe_args=()
if [[ "${HOSPITAL_METRICS_ONLY:-false}" == true ]]; then observe_args+=(--metrics-only); fi
printf -v observe '%q ' bash scripts/ros-env python3 -u scripts/observe_v2.py "$out" "${observe_args[@]}"
tmux new-session -d "${dds[@]}" -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID" -s "$session-observe" "$observe > $(printf '%q' "$out/observer.log") 2>&1"
sleep 4
trial_args=()
if [[ "$mode" == v3 || "$mode" == v2 ]]; then trial_args+=(--wait-for-traffic); fi
bash scripts/ros-env python3 -u scripts/run_v2_trial.py "${trial_args[@]}" "$@" > "$out/trial.log" 2>&1
if [[ "$mode" == v3 ]]; then sleep 6; else sleep 2; fi
