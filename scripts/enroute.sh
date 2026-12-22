#!/usr/bin/env bash
# One independent Gazebo trial. Use a private config via the existing overlay hook.
set -eu
cd "$(dirname "$0")/.."
mode=${1:?A/B/C/D}
condition=${2:?clear/held/east}
dest=${3:-evidence/enroute-run/$condition-$mode}
mkdir -p "$(dirname "$dest")"
mkdir "$dest"
export V2_MISSION_PREFIX=$(mktemp -d)
trap 'rm -rf "$V2_MISSION_PREFIX"' EXIT
cp -rL install/hospital_mission/{lib,share} "$V2_MISSION_PREFIX/"
config="$V2_MISSION_PREFIX/share/hospital_mission/config/locations_v3.yaml"
sed -i 's/ward_a, ward_b, nurse_station/ward_a, hall_east, supply_area/' "$config"
echo "    recheck_policy: '$mode'" >> "$config"
extra=()
stage=2/3
if [[ $condition == clear ]]; then extra+=(--release-on-bypass); fi
if [[ ${VIEW_SCENE:-} ]]; then
  export V3_PEDESTRIAN_CONFIG="$(realpath "$dest")/pedestrian.yaml"
  sed -i 's/ward_a, hall_east, supply_area/hall_east, supply_area/' "$config"
  stage=1/2
  if [[ $VIEW_SCENE == C ]]; then
    block='-2.35, -1.10, -2.35, -0.50'
    exit_xy='-1.05, -0.65'
  else
    # Approach along the corridor to avoid the ward doorway in the camera sector.
    sed -i 's/    main_west:.*/    main_west: [-1.85, 0.15, 0.0]/' "$config"
    block='-0.87, 0.35, -1.25, 0.18'
    exit_xy='-2.50, -0.95'
  fi
  sed -e "s/    blocking:.*/    blocking: [$block]/" \
      -e "s/    crossing:.*/    crossing: [-2.35, 1.10, $exit_xy]/" \
      src/hospital_bringup/config/pedestrian_v3.yaml > "$V3_PEDESTRIAN_CONFIG"
  if [[ $condition == east ]]; then extra+=(--release-at-east); fi
fi
cp "$config" "$dest/mission.yaml"
export HOSPITAL_METRICS_ONLY=true V2_PEDESTRIAN=true V3_DOOR=false
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-178}
bash scripts/v2_trial.sh "$dest" v3 patrol --scenario blocking \
  --scenario-when-active "patrol stage=$stage area=hall_east" --await-recheck --timeout 540 "${extra[@]}"
