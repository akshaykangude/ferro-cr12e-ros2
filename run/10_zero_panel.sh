#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
ros2 run ferro_driver ferro_zero_panel 2>&1 | tee "$LOGS/10_zero_panel.log"
