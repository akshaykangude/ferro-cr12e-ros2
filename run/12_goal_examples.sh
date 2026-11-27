#!/usr/bin/env bash
# Examples of feeding goals from a terminal / your own node (FERRO 4_session must be running).
source "$(dirname "$0")/env.sh"
cat <<'TXT'
--- joint angles in DEGREES (j1..j6):
ros2 topic pub --once /ferro/goal/joints_deg std_msgs/msg/Float64MultiArray "{data: [0, -20, 60, 0, 60, 0]}"
--- TCP pose: x y z [m], roll pitch yaw [deg] (, linear 0/1, speed 0..1):
ros2 topic pub --once /ferro/goal/pose_xyzrpy std_msgs/msg/Float64MultiArray "{data: [0.5, 0.13, 0.6, 0, 90, 0, 0]}"
--- result + warnings:
ros2 topic echo /ferro/goal/result      |   ros2 topic echo /ferro/warnings
--- CLI:
ros2 run ferro_sdk ferro_cli joints 0 -20 60 0 60 0 --deg
ros2 run ferro_sdk ferro_cli pose 0.5 0.13 0.6 0 90 0 --deg [--linear]
ros2 run ferro_sdk ferro_cli state
--- services:  /ferro/move_joints (rad)   /ferro/move_pose (PoseStamped)
--- REST:  POST http://127.0.0.1:8080/api/move/joints {"positions":[0,-20,60,0,60,0],"deg":true}
           POST http://127.0.0.1:8080/api/move/pose   {"x":0.5,"y":0.13,"z":0.6,"roll":0,"pitch":90,"yaw":0,"deg":true}
           POST http://127.0.0.1:8080/api/check       {"positions":[...],"deg":true}   (nothing moves)
TXT
exec bash
