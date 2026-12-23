#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
scene=${1:?approach/away/crossing}
mode=${2:?P0/P1}
dest=${3:-evidence/predictive_yield/$scene-$mode}
case $mode in
  P0) export PREDICTIVE_YIELD=false ;;
  P1) export PREDICTIVE_YIELD=true ;;
  *) exit 2 ;;
esac
key=head_on
cross='-2.35, 1.10, -2.60, 1.05'
head='-0.90, -0.35, -2.60, -0.28'
extra=()
case $scene in
  approach) speed=0.42; extra+=(--release-after-stop) ;;
  away) speed=0.50; head='-2.05, -0.30, 1.55, -1.00' ;;
  crossing) speed=0.17; key=crossing; cross='-2.10, 1.05, -2.10, -1.10' ;;
  *) exit 2 ;;
esac
mkdir -p "$(dirname "$dest")"
mkdir "$dest"
V2_MISSION_PREFIX=$(mktemp -d)
export V2_MISSION_PREFIX
trap 'rm -rf "$V2_MISSION_PREFIX"' EXIT
cp -rL install/hospital_mission/{lib,share} "$V2_MISSION_PREFIX/"
config="$V2_MISSION_PREFIX/share/hospital_mission/config/locations_v3.yaml"
echo "    recheck_policy: 'D'" >> "$config"
cp "$config" "$dest/mission.yaml"
export V3_PEDESTRIAN_CONFIG="$(realpath "$dest")/pedestrian.yaml"
sed -e "s/    speed:.*/    speed: $speed/" -e 's/start_delay:.*/start_delay: 0.0/' \
    -e "s/    head_on:.*/    head_on: [$head]/" -e "s/    crossing:.*/    crossing: [$cross]/" \
    src/hospital_bringup/config/pedestrian_v3.yaml > "$V3_PEDESTRIAN_CONFIG"
export HOSPITAL_METRICS_ONLY=true V2_PEDESTRIAN=true V3_DOOR=false
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-140}
env | grep -E '^(PREDICTIVE_YIELD|V3_DOOR|V2_PEDESTRIAN|ROS_DOMAIN_ID|HOSPITAL_METRICS_ONLY)=' > "$dest/yield.env"
bash scripts/v2_trial.sh "$dest" v3 hall_east --single --scenario "$key" \
  --trigger-x -4.30 --timeout 260 "${extra[@]}"
