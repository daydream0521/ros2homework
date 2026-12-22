#!/usr/bin/env bash
# One independent Gazebo trial. Use a private config via the existing overlay hook.
set -eu
cd "$(dirname "$0")/.."
mode=${1:?A/B/C}
condition=${2:?clear/held}
dest=${3:-evidence/enroute-run/$condition-$mode}
mkdir -p "$(dirname "$dest")"
mkdir "$dest"
export V2_MISSION_PREFIX=$(mktemp -d)
trap 'rm -rf "$V2_MISSION_PREFIX"' EXIT
cp -rL install/hospital_mission/{lib,share} "$V2_MISSION_PREFIX/"
config="$V2_MISSION_PREFIX/share/hospital_mission/config/locations_v3.yaml"
sed -i 's/ward_a, ward_b, nurse_station/ward_a, hall_east, supply_area/' "$config"
echo "    recheck_policy: '$mode'" >> "$config"
cp "$config" "$dest/mission.yaml"
extra=()
if [[ $condition == clear ]]; then extra+=(--release-on-bypass); fi
export HOSPITAL_METRICS_ONLY=true V2_PEDESTRIAN=true V3_DOOR=false
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-178}
bash scripts/v2_trial.sh "$dest" v3 patrol --scenario blocking \
  --scenario-when-active 'patrol stage=2/3 area=hall_east' --await-recheck --timeout 540 "${extra[@]}"
