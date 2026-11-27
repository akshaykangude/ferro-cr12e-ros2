#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
ros2 run ferro_compliance ferro_limits --limits-file ~/.ros/ferro_session_limits.yaml 2>&1 | tee "$LOGS/5_check.log"
