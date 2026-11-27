#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
echo "disabling drives first ..."
timeout 8 ros2 service call /ferro_driver/disable std_srvs/srv/Trigger 2>/dev/null | grep -E "success|message" || echo "(driver not running)"
sleep 1
pkill -INT -f "ros2 launch"; sleep 4
pkill -9 -f "can_bridge|ferro_api|ferro_monitor|ferro_jog|ferro_zero_panel|rviz2|move_group|ros2_control_node|robot_state_publisher|joint_axes"
echo "all FERRO processes stopped"
