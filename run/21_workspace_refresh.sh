#!/usr/bin/env bash
# Re-publish the workspace boundaries into the RUNNING session (no restart needed). Nothing moves.
source "$(dirname "$0")/env.sh"
timeout 25 ros2 run ferro_sdk ferro_workspace --ros-args -r __node:=ferro_workspace_refresh 2>&1 | tee "$LOGS/21_workspace_refresh.log"
