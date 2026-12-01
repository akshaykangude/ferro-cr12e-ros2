#!/usr/bin/env bash
# READ-ONLY CAN check of all six drives (never enables or moves anything).
source "$(dirname "$0")/env.sh"
cd "$LOGS" && ros2 run ferro_driver can_doctor --expect "1:1,2,3;2:4,5,6" 2>&1 | tee "$LOGS/16_can_doctor.log"
