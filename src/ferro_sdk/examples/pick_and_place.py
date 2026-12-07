#!/usr/bin/env python3
"""Pick the red cube from the side table and place it 15 cm further - Gazebo cell demo.
   ros2 launch ferro_gazebo sim.launch.py ee:=gripper_2f
   python3 pick_and_place.py
The same sequence works on the real arm once a gripper driver exists; change the part pose."""
import math
import sys

from ferro_sdk import Ferro, Pose, quat_from_rpy
from ferro_sdk.robot import quat_mul, quat_rotate

PART = (0.20, 0.70, 0.43)          # red cube centre in ferro_cell.sdf (6 cm, yaw 0.3 rad)
PART_YAW = 0.3
PLACE = (0.05, 0.62, 0.43)
APPROACH = 0.15                    # m above the grasp
GRIP = 0.66                        # gripper opening fraction that squeezes a 6 cm cube


def down_orientation(robot, part_yaw):
    """TCP pointing straight down (orientation at 'ready'), turned about world z so the finger
    axis (tcp y) is square to the part faces (part_yaw + k*90 deg, smallest turn)."""
    robot.move_named("ready", speed=0.4)
    p = robot.tcp_pose()
    q0 = (p.qx, p.qy, p.qz, p.qw)
    fy = quat_rotate(q0, (0.0, 1.0, 0.0))                  # finger axis in world at yaw 0
    turn = part_yaw - math.atan2(fy[1], fy[0])
    turn = (turn + math.pi / 4) % (math.pi / 2) - math.pi / 4
    return quat_mul(quat_from_rpy(0, 0, turn), q0)


def at(xyz, q, dz=0.0):
    return Pose(xyz[0], xyz[1], xyz[2] + dz, *q)


def step(name, result):
    print("%-22s %s" % (name, "OK" if result else "FAILED: " + result.message))
    if not result:
        sys.exit(1)


with Ferro() as robot:
    if not robot.has_gripper:
        sys.exit("launch with ee:=gripper_2f (or 3f/4f)")
    step("enable", robot.enable())
    step("open gripper", robot.gripper("open"))
    q = down_orientation(robot, PART_YAW)
    robot.add_box("red_cube", (0.06, 0.06, 0.06), Pose.from_rpy(*PART, 0, 0, PART_YAW))

    step("approach", robot.move_pose(at(PART, q, APPROACH), speed=0.4))
    robot.remove_object("red_cube")                       # let the fingers reach it
    step("descend (linear)", robot.move_pose(at(PART, q, 0.01), linear=True, speed=0.1))
    step("grip (60 mm)", robot.gripper(GRIP))                # 2f: 0 = closed, 1 = 85 mm open
    # re-add the cube a few mm above the table (it is lifted next) and attach it to the TCP
    robot.add_box("red_cube", (0.06, 0.06, 0.06), Pose.from_rpy(PART[0], PART[1], PART[2] + 0.004, 0, 0, PART_YAW))
    robot.attach_object("red_cube")                       # MoveIt now carries the cube
    step("lift (linear)", robot.move_pose(at(PART, q, APPROACH), linear=True, speed=0.1))

    step("move over place", robot.move_pose(at(PLACE, q, APPROACH), speed=0.3))
    step("lower (linear)", robot.move_pose(at(PLACE, q, 0.012), linear=True, speed=0.1))
    step("open gripper", robot.gripper("open"))
    robot.detach_object("red_cube")
    robot.remove_object("red_cube")
    step("retreat (linear)", robot.move_pose(at(PLACE, q, APPROACH), linear=True, speed=0.2))
    step("home", robot.move_named("ready", speed=0.4))
