#!/usr/bin/env bash
set -e
# Run in the Ubuntu desktop session after opening Gazebo, RViz and the status terminal.
# Select the X11 desktop that contains the simulation windows.
: "${DISPLAY:?Run this script in the Ubuntu graphical desktop session}"
exec ffmpeg -n -f x11grab -framerate 15 -i "$DISPLAY" -t 55 \
  -c:v libx264 -preset ultrafast -pix_fmt yuv420p "${1:-hospital-m1-demo.mp4}"
