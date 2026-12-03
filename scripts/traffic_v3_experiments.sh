#!/usr/bin/env bash
# Real navigation trials on the same V3 world and physical pedestrian configuration.
set -eu
cd "$(dirname "$0")/.."
out="$(realpath -m "$1")"
mkdir -p "$out"
repetitions="${2:-3}"
start_case="${3:-1}"
case_number=0
domain="${ROS_DOMAIN_ID:-160}"
v2_prefix=${V2_MISSION_PREFIX:?set V2_MISSION_PREFIX to the built 91dff9b hospital_mission prefix}
export HOSPITAL_METRICS_ONLY=true
for ((run=1; run<=repetitions; run++)); do
  for condition in persistent cleared; do
    extra=()
    if [[ "$condition" == cleared ]]; then extra+=(--release-after-leg 1); fi
    for variant in memory routes v2; do
      case_number=$((case_number+1))
      if ((case_number < start_case)); then
        domain=$((domain+1))
        continue
      fi
      memory=false
      baseline=
      if [[ "$variant" == v2 ]]; then baseline="$v2_prefix"; fi
      if [[ "$variant" == memory ]]; then memory=true; fi
      dest="$out/$condition-$variant-$run"
      ROS_DOMAIN_ID=$domain V2_PEDESTRIAN=true V2_MISSION_PREFIX=$baseline V3_MEMORY=$memory V3_DOOR=false \
        bash scripts/v2_trial.sh "$dest" v3 hall_east --single --scenario blocking \
          --next-target hall_west --next-target hall_east --timeout 720 "${extra[@]}" \
          > "$dest.runner.log" 2>&1 || true
      domain=$((domain+1))
    done
  done
done
