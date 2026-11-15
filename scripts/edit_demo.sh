#!/usr/bin/env bash
# Edit real ROS camera recordings with their observed terminal results.
set -euo pipefail
cd "$(dirname "$0")/.."
clips=runtime/demo
mkdir -p "$clips" evidence/full/screenshots
ffmpeg=${FFMPEG:-ffmpeg}
if [[ -d runtime/video/imageio_ffmpeg/binaries && -z "${FFMPEG:-}" ]]; then
  ffmpeg=(runtime/video/imageio_ffmpeg/binaries/ffmpeg-linux-*)
  ffmpeg=${ffmpeg[0]}
fi
out=evidence/full
traffic=runtime/traffic-final.avi
traffic_log="$out/restart-task.log"
grep -q 'TRAFFIC_SEQUENCE.*HOLD' "$traffic_log"
grep -q 'RESULT SUCCEEDED' "$traffic_log"
grep -q 'RESULT SUCCEEDED' "$out/t3.log"
grep -q 'RESULT SUCCEEDED' "$out/t4.log"
clip() {
  local index=$1 input=$2 seek=$3 duration=$4
  shift 4
  "$ffmpeg" -y -hide_banner -loglevel error "$@" "$seek" -i "$input" -t "$duration" \
    -vf "scale=640:548" \
    -threads 2 -c:v libx264 -preset fast -crf 22 -pix_fmt yuv420p "$clips/$index.mp4"
}
clip 01 "$traffic" 0 15 -ss
clip 02 "$traffic" -5 5 -sseof
clip 03 runtime/delivery.avi 1 6 -ss
clip 04 runtime/delivery.avi -8 8 -sseof
clip 05 runtime/patrol.avi 1 6 -ss
clip 06 runtime/patrol.avi -8 8 -sseof
for i in 01 02 03 04 05 06; do printf "file '%s.mp4'\n" "$i"; done > "$clips/list.txt"
"$ffmpeg" -y -hide_banner -loglevel error -f concat -safe 0 -i "$clips/list.txt" -c copy "$out/hospital-full-demo.mp4"
for pair in '01:4:traffic-hold' '02:3:resumed-arrival' '03:3:delivery-active' '04:6:delivery-return' '05:3:patrol-active' '06:6:patrol-return'; do
  IFS=: read -r index offset name <<< "$pair"
  "$ffmpeg" -y -hide_banner -loglevel error -ss "$offset" -i "$clips/$index.mp4" \
    -frames:v 1 "$out/screenshots/$name.png"
done
