#!/usr/bin/env python3
"""FERRO SDK basics - works the same on mock, Gazebo, real arm and Isaac Sim.
   python3 hello_ferro.py          (with any ferro bringup running)"""
import math

from ferro_sdk import Ferro, Pose

with Ferro() as robot:                                  # connects to the running robot
    print("real arm" if robot.is_real else "simulation", "| joints:", robot.group_joints())
    print("named poses:", list(robot.named_poses()))

    print(robot.enable())                               # real arm: arm the driver (no-op in simulation)
    print(robot.move_named("ready", speed=0.3))         # joint move to an SRDF pose

    p = robot.tcp_pose()                                # TCP pose in "world" from TF
    print("TCP:", p)

    # straight line 10 cm down, then back up in the TOOL frame (z = approach direction)
    print(robot.move_relative(dz=-0.10, linear=True, speed=0.2))
    print(robot.move_relative(dz=-0.10, frame="tool", linear=True, speed=0.2))

    # absolute pose: keep the current orientation, shift 15 cm sideways (free, collision-free path)
    print(robot.move_pose(Pose(p.x, p.y + 0.15, p.z, p.qx, p.qy, p.qz, p.qw)))

    # a square in one straight-line Cartesian path
    c = robot.tcp_pose()
    sq = [(c.x + dx, c.y + dy, c.z, c.qx, c.qy, c.qz, c.qw) for dx, dy in
          [(0.1, 0), (0.1, 0.1), (0, 0.1), (0, 0)]]
    print("square:", robot.move_path(sq, speed=0.2))

    # inverse / forward kinematics
    q = robot.ik(c)
    print("IK:", None if q is None else [round(math.degrees(v), 2) for v in q])

    # non-blocking motion + stop
    m = robot.move_named("zero", speed=0.2, wait=False)
    print("moving...", robot.moving)
    print(m.result(timeout=30))
