#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
echo "READ-ONLY VIEW - drives stay DISABLED. Close this window to stop." | tee "$LOGS/2_view.log"
ros2 launch ferro_bringup real.launch.py monitor:=true jog:=false offsets_file:=$SRC/joint_offsets.yaml 2>&1 | tee -a "$LOGS/2_view.log"
