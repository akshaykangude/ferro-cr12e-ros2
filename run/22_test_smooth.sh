#!/usr/bin/env bash
# SIMULATED drives (driver transport:=sim, isolated ROS domain 78): smooth-motion test. Nothing real moves.
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=78
L="$LOGS/22_test_smooth.log"
echo "=== smooth test $(date)" | tee "$L"
setsid ros2 launch ferro_bringup real.launch.py transport:=sim rviz:=false jog:=false monitor:=false \
   limits_file:=$SRC/full_range_limits.yaml offsets_file:=$SRC/joint_offsets.yaml > "$LOGS/22_test_launch.log" 2>&1 &
LP=$!
sleep 28
timeout 200 python3 "$(dirname "$0")/smooth_test.py" 2>&1 | grep -v "^\[INFO\]" | tee -a "$L"
kill -INT -- -$LP 2>/dev/null; sleep 5; kill -9 -- -$LP 2>/dev/null
grep -a -i "ruckig\|error\]" "$LOGS/22_test_launch.log" | grep -v -i "octomap\|recognize" | cut -c1-220 | head -10 | tee -a "$L"
echo "=== done" | tee -a "$L"
