#!/usr/bin/env bash
# usage: 3c_capture_custom.sh <deg>   -> window = current pose +- <deg> (and the path to the nearest zero)
source "$(dirname "$0")/env.sh"
DEG="${1:-20}"
if ! [[ "$DEG" =~ ^[0-9]+([.][0-9]+)?$ ]] || (( $(echo "$DEG > 180" | bc -l 2>/dev/null || echo 0) )); then
  echo "Please enter a number between 1 and 180 (you typed: $DEG)"; exit 1
fi
echo "Window: current pose +- $DEG deg (plus the path to each joint's nearest zero), speed 5 deg/s"
ros2 run ferro_driver ferro_session capture --toward-zero --deg "$DEG" 2>&1 | tee "$LOGS/3c_capture_custom.log"
echo
echo "NEXT: double-click 0_stop_all, then 4_session, then 5_check. The new window is active only after 4_session."
