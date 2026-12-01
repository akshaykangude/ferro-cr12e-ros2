#!/usr/bin/env bash
# Read-only snapshot of the running session: joint angles, drive states, monitor screenshot.
source "$(dirname "$0")/env.sh"
O="$LOGS/18_snapshot.log"
{ echo "=== $(date +%T)"
  echo "--- /ferro/state (positions in rad, tcp in m)"
  timeout 10 ros2 topic echo --once /ferro/state 2>&1 | grep -E "mode|ready|moving|message|position|^- |x:|y:|z:|w:" | head -40
  echo "--- drive states"
  timeout 10 ros2 topic echo --once /ferro_driver/drive_states 2>&1 | grep -E "armed|calibrated|loop_hz|message|joint:|state:|error_text|^  position:|position_counts|online" | head -60
} 2>&1 | tee "$O"
FERRO_MONITOR_SCREENSHOT="$LOGS/18_monitor.png" FERRO_MONITOR_AFTER=5 QT_QPA_PLATFORM=offscreen \
  timeout 40 ros2 run ferro_monitor ferro_monitor --ros-args -r __node:=ferro_monitor_snapshot >/dev/null 2>&1
echo "screenshot: $LOGS/18_monitor.png" | tee -a "$O"
