#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
echo "SESSION - full joint range (full_range_limits.yaml), angle offsets (joint_offsets.yaml), self-collision ON,
plan guard ON (range + singularity). Close this window to stop." | tee "$LOGS/4_session.log"
ros2 launch ferro_bringup real.launch.py monitor:=true jog:=false limits_file:=$SRC/full_range_limits.yaml offsets_file:=$SRC/joint_offsets.yaml 2>&1 | tee -a "$LOGS/4_session.log"
