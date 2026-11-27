#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
ros2 run ferro_driver ferro_session capture --toward-zero 2>&1 | tee "$LOGS/3b_capture_to_zero.log"
