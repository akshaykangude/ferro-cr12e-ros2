#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
ros2 run ferro_driver ferro_session capture 2>&1 | tee "$LOGS/3_capture.log"
