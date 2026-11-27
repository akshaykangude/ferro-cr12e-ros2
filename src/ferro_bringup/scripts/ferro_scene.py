#!/usr/bin/env python3
"""
ferro_scene.py - put collision objects into the MoveIt planning scene (example for your own nodes).

  ros2 run ferro_bringup ferro_scene.py                  # default cell: floor + side table (= ferro_cell.sdf)
  ros2 run ferro_bringup ferro_scene.py --no-table
  ros2 run ferro_bringup ferro_scene.py --box name x y z sx sy sz      (repeatable, metres, frame = world)
"""
import argparse
import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive


def box(name, x, y, z, sx, sy, sz, frame="world"):
    o = CollisionObject()
    o.id, o.header.frame_id, o.operation = name, frame, CollisionObject.ADD
    p = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(sx), float(sy), float(sz)])
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)   # apt rclpy asserts float
    pose.orientation.w = 1.0
    o.primitives.append(p)
    o.primitive_poses.append(pose)
    return o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-table", action="store_true")
    ap.add_argument("--no-floor", action="store_true")
    ap.add_argument("--box", nargs=7, action="append", metavar=("NAME", "X", "Y", "Z", "SX", "SY", "SZ"))
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    objs = []
    if not a.no_floor:
        objs.append(box("floor", 0, 0, -0.026, 4, 4, 0.05))          # top 1 mm below the base
    if not a.no_table:
        objs.append(box("table", 0.25, 0.75, 0.2, 0.6, 0.5, 0.4))    # same as ferro_cell.sdf
    for b in a.box or []:
        objs.append(box(b[0], *map(float, b[1:])))
    rclpy.init()
    node = rclpy.create_node("ferro_scene")
    cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not cli.wait_for_service(timeout_sec=30.0):
        node.get_logger().error("/apply_planning_scene not available (move_group running?)")
        return 1
    sc = PlanningScene(is_diff=True)
    sc.world.collision_objects = objs
    fut = cli.call_async(ApplyPlanningScene.Request(scene=sc))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    ok = fut.result() is not None and fut.result().success
    node.get_logger().info("planning scene: %s %s" % (", ".join(o.id for o in objs), "OK" if ok else "FAILED"))
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
