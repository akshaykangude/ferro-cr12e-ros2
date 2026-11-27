#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
{ echo "=== $(date +%T)  RMW=$RMW_IMPLEMENTATION"
  echo "--- nodes:"; timeout 10 ros2 node list 2>&1 | head -30
  echo "--- drive_states:"; timeout 10 ros2 topic echo --once /ferro_driver/drive_states 2>&1 | grep -vE "counts|statusword|mode:|error_code|torque|current|voltage|temperature|command|following|channel|node_id|target_reached|enabled|online|sec:|nanosec|frame_id|stamp|header|velocity|error_text|^---" 
} 2>&1 | tee "$LOGS/7_status.log"
