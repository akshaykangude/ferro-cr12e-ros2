#!/usr/bin/env bash
# SIMULATION test of the goal gate + workspace dome on an isolated ROS domain (does not touch the real session).
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=77
L="$LOGS/20_test_gate.log"
echo "=== gate test $(date)  domain $ROS_DOMAIN_ID" | tee "$L"
setsid ros2 launch ferro_bringup mock.launch.py rviz:=false jog:=false monitor:=false > "$LOGS/20_test_launch.log" 2>&1 &
LP=$!
sleep 25
timeout 150 python3 "$(dirname "$0")/gate_test.py" 2>&1 | grep -v "^\[INFO\]" | tee -a "$L"
kill -INT -- -$LP 2>/dev/null; sleep 5; kill -9 -- -$LP 2>/dev/null
grep -a "GOAL CHECK\|workspace published\|goal gate ready" "$LOGS/20_test_launch.log" | cut -c1-260 | tee -a "$L"
echo "=== done" | tee -a "$L"
