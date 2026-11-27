#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
ros2 run ferro_driver ferro_session step 2>&1 | tee "$LOGS/6_step.log"
