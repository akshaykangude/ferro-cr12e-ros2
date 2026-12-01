#!/usr/bin/env bash
# PLAN ONLY test (nothing moves): start/goal collision check + MoveIt plans to a few targets.
source "$(dirname "$0")/env.sh"
python3 "$(dirname "$0")/plan_test.py" 2>&1 | grep -v "^\[INFO\]" | tee "$LOGS/19_plan_test.log"
