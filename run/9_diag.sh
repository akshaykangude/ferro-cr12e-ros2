#!/usr/bin/env bash
{
echo "=== $(date +%T) processes"; ps -eo pid,etime,cmd | grep -E "ros2 launch|can_bridge|ros2_control_node|move_group|ferro_api|ferro_monitor|zero_panel" | grep -v grep | cut -c1-160
echo "=== usb"; lsusb | grep 04d8 || echo "CANalyst-II NOT attached to WSL"
} 2>&1 | tee "/mnt/c/Users/AKSHAY/Documents/project/ferro_jazzy_ws/run/logs/9_diag.log"
