#!/usr/bin/env python3
"""
ferro_cli - drive the arm from the terminal (uses the SDK).

  ros2 run ferro_sdk ferro_cli state
  ros2 run ferro_sdk ferro_cli named ready [--speed 0.3]
  ros2 run ferro_sdk ferro_cli joints 0 -0.3 1.2 0 -1.57 0 [--deg] [--planner ptp] [--relative]
  ros2 run ferro_sdk ferro_cli pose 0.55 0 0.35 180 0 0 [--deg] [--linear]
  ros2 run ferro_sdk ferro_cli rel --dz -0.05 [--frame tool] [--free]
  ros2 run ferro_sdk ferro_cli gripper open|close|0.5
  ros2 run ferro_sdk ferro_cli ik 0.55 0 0.35 180 0 0 --deg
  ros2 run ferro_sdk ferro_cli enable|disable|stop|estop|fault_reset
"""
import argparse
import json
import math
import sys

import rclpy

from ferro_sdk import Ferro


def main():
    ap = argparse.ArgumentParser(prog="ferro_cli", description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("cmd")
    ap.add_argument("values", nargs="*")
    ap.add_argument("--speed", type=float, default=None)
    ap.add_argument("--deg", action="store_true", help="angles in degrees")
    ap.add_argument("--planner", default=None, help="ompl | ptp | lin")
    ap.add_argument("--linear", action="store_true")
    ap.add_argument("--free", action="store_true", help="rel: free path instead of straight line")
    ap.add_argument("--relative", action="store_true")
    ap.add_argument("--frame", default="world")
    ap.add_argument("--group", default=None)
    for k in ("dx", "dy", "dz", "droll", "dpitch", "dyaw"):
        ap.add_argument("--" + k, type=float, default=0.0)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    ang = math.radians if a.deg else float

    robot = Ferro(connect_timeout=8.0)
    if not robot.named_poses() or not robot.wait_for_state(2.0):
        print("No FERRO robot is running (no MoveIt / joint states found).\n"
              "Start one in another terminal first, e.g.:\n"
              "  ros2 launch ferro_bringup mock.launch.py ee:=gripper_2f      (MoveIt, no physics)\n"
              "  ros2 launch ferro_gazebo sim.launch.py ee:=gripper_2f        (Gazebo)\n"
              "  ros2 launch ferro_bringup real.launch.py monitor:=true       (real arm)")
        robot.shutdown()
        return 3
    try:
        c = a.cmd
        if c == "state":
            p = robot.tcp_pose()
            out = {"mode": "real" if robot.is_real else "simulation", "ready": robot.ready,
                   "joints_deg": [round(math.degrees(v), 3) for v in robot.joints()],
                   "tcp": p.as_dict() if p else None, "gripper": robot.gripper_opening()}
            print(json.dumps(out, indent=2, default=str))
            return 0
        if c == "named":
            r = robot.move_named(a.values[0], speed=a.speed, group=a.group)
        elif c == "joints":
            r = robot.move_joints([ang(float(v)) for v in a.values], speed=a.speed, planner=a.planner or "ompl",
                                  relative=a.relative)
        elif c == "pose":
            v = [float(x) for x in a.values]
            if len(v) == 6:
                v = v[:3] + [ang(x) for x in v[3:]]
            r = robot.move_pose(*v, speed=a.speed, linear=a.linear, planner=a.planner, frame=a.frame)
        elif c == "rel":
            r = robot.move_relative(a.dx, a.dy, a.dz, ang(a.droll), ang(a.dpitch), ang(a.dyaw), frame=a.frame,
                                    linear=not a.free, speed=a.speed)
        elif c == "gripper":
            v = a.values[0] if a.values else "open"
            r = robot.gripper(v if v in ("open", "close") else float(v))
        elif c == "ik":
            v = [float(x) for x in a.values]
            v = v[:3] + [ang(x) for x in v[3:]]
            q = robot.ik(*v)
            print("no solution" if q is None else " ".join("%.4f" % x for x in q) +
                  "   (deg: %s)" % " ".join("%.2f" % math.degrees(x) for x in q))
            return 0 if q else 2
        elif c in ("enable", "disable", "stop", "estop", "fault_reset", "calibrate_zero"):
            r = getattr(robot, c)()
        else:
            ap.error("unknown command %s" % c)
        print(("OK   " if r else "FAIL ") + r.message + ("  (%.2f s)" % r.duration if r.duration else ""))
        return 0 if r else 2
    except (ValueError, TypeError) as e:
        print("FAIL " + str(e))
        return 2
    finally:
        robot.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
