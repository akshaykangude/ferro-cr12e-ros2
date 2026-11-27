#!/usr/bin/env bash
# SIMULATION (no real arm): mock hardware + MoveIt + RViz + FERRO monitor with the jog box.
# Starts in the zero pose (all joints 0 = arm straight up). Close this window to stop.
source "$(dirname "$0")/env.sh"
ros2 launch ferro_bringup mock.launch.py monitor:=true jog:=false 2>&1 | tee "$LOGS/13_sim_monitor.log"
