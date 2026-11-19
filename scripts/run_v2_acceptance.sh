#!/usr/bin/env bash
# Repeat the comparison and scheduler failure/cancellation cases on clean simulations.
set -eu
cd "$(dirname "$0")/.."
out=$(realpath -m "${1:-/tmp/hospital-v2-acceptance}")
mkdir -p "$out"
domain=${ROS_DOMAIN_ID:-128}
run() {
  local name=$1
  shift
  ROS_DOMAIN_ID=$domain bash scripts/v2_trial.sh "$out/$name" "$@" > "$out/$name.runner.log" 2>&1 || true
  domain=$((domain + 1))
}

run crossing-v2 v2 ward_b --single --scenario crossing --trigger-x -3.65 --timeout 215
run crossing-baseline baseline ward_b --single --scenario crossing --trigger-x -3.65 --timeout 215
run blocking-baseline baseline ward_b --single --scenario blocking --timeout 190
V2_DETOUR=false run blocking-no-detour v2 ward_b --single --scenario blocking --timeout 125
sed 's/supply_area: \[-3.6, 2.45, 1.57\]/supply_area: [99.0, 99.0, 0.0]/' src/hospital_mission/config/locations_dynamic.yaml > "$out/unreachable-supply.yaml"
V2_PEDESTRIAN=false V2_MISSION_CONFIG="$out/unreachable-supply.yaml" run urgent-failure v2 patrol --urgent ward_a --timeout 425
V2_PEDESTRIAN=false run urgent-cancel v2 patrol --urgent ward_a --cancel-urgent --timeout 180

V2_PEDESTRIAN_CONFIG="$PWD/src/hospital_bringup/config/pedestrian_delivery.yaml"   run integrated v2 patrol --urgent ward_b --confirm --scenario crossing --trigger-x -2.85   --scenario-when-active 'urgent ward_b stage=2/3 area=ward_b' --timeout 520

run original-regression original nurse_station --single --timeout 120
V2_DETOUR=false run yield v2 ward_b --single --scenario blocking --release-after-stop --timeout 230
