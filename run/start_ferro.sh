#!/usr/bin/env bash
# FERRO one-command start: robot + MoveIt planner + RViz (back end) and the web page (front end).
#   bash ~/ferro_humble_ws/run/start_ferro.sh            # REAL arm (CANalyst-II)
#   bash ~/ferro_humble_ws/run/start_ferro.sh mock       # simulated arm
#   bash ~/ferro_humble_ws/run/start_ferro.sh gz         # Gazebo Fortress
# RViz opens with the MoveIt MotionPlanning panel; the browser opens http://localhost:8090 after 20 s.
# Ctrl+C stops everything.
MODE="${1:-real}"
WS="${FERRO_WS:-$HOME/ferro_humble_ws}"
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
EXTRA=()
[ "$MODE" = real ] && EXTRA+=("offsets_file:=$WS/joint_offsets.yaml")
echo "== FERRO $MODE  |  ROS_DOMAIN_ID=$ROS_DOMAIN_ID  |  web page http://localhost:8090  |  Ctrl+C = stop"
( sleep 20; xdg-open http://localhost:8090 >/dev/null 2>&1 || true ) &
exec ros2 launch ferro_web web_robot.launch.py robot:="$MODE" "${EXTRA[@]}"
