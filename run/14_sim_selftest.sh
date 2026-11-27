#!/usr/bin/env bash
# Automatic test of the jog box in SIMULATION: starts mock (no RViz), jogs J3/J5, sends joint arrays, checks.
source "$(dirname "$0")/env.sh"
L="$LOGS/14_sim_selftest.log"
echo "=== selftest $(date)" | tee "$L"
ros2 launch ferro_bringup mock.launch.py rviz:=false jog:=false monitor:=false > "$LOGS/14_sim_launch.log" 2>&1 &
LP=$!
sleep 12
python3 "$(dirname "$0")/selftest_jog.py" 2>&1 | tee -a "$L"
FERRO_MONITOR_SCREENSHOT="$LOGS/monitor_jog.png" FERRO_MONITOR_AFTER=4 QT_QPA_PLATFORM=offscreen \
  timeout 60 ros2 run ferro_monitor ferro_monitor 2>&1 | tail -3 | tee -a "$L"
kill -INT $LP; sleep 4; pkill -9 -f "mock.launch|ros2_control_node|move_group|robot_state_publisher|ferro_api|ferro_plan_watch" 2>/dev/null
echo "=== done" | tee -a "$L"
