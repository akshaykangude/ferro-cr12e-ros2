#!/usr/bin/env python3
"""
ferro_collision_off.py - TEMPORARILY switch off MoveIt collision checking in the RUNNING session
(self-collision + floor/table objects), e.g. before zero calibration when the RViz model does not
match the real arm and MoveIt refuses every plan.

  ros2 run ferro_bringup ferro_collision_off.py          # off
  -> to switch collision checking back ON, restart the launch (nothing is written to any file)

Joint window, speed limits, driver trips and E-STOP are NOT affected.
"""
import sys

import rclpy
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene


def call(node, cli, req, what):
    if not cli.wait_for_service(timeout_sec=20.0):
        node.get_logger().error("%s not available (is the FERRO launch with MoveIt running?)" % cli.srv_name)
        return None
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
    if fut.result() is None:
        node.get_logger().error("%s: no reply" % what)
    return fut.result()


def main():
    rclpy.init()
    node = rclpy.create_node("ferro_collision_off")
    get = node.create_client(GetPlanningScene, "/get_planning_scene")
    app = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    req = GetPlanningScene.Request()
    req.components.components = (PlanningSceneComponents.ALLOWED_COLLISION_MATRIX |
                                 PlanningSceneComponents.WORLD_OBJECT_NAMES)
    res = call(node, get, req, "get_planning_scene")
    if res is None:
        return 1
    acm = res.scene.allowed_collision_matrix
    names = list(acm.entry_names)
    acm.entry_values = [AllowedCollisionEntry(enabled=[True] * len(names)) for _ in names]
    acm.default_entry_names = list(names)
    acm.default_entry_values = [True] * len(names)
    sc = PlanningScene(is_diff=True)
    sc.allowed_collision_matrix = acm
    removed = []
    for o in res.scene.world.collision_objects:
        co = CollisionObject(id=o.id, operation=CollisionObject.REMOVE)
        co.header.frame_id = o.header.frame_id or "world"
        sc.world.collision_objects.append(co)
        removed.append(o.id)
    r = call(node, app, ApplyPlanningScene.Request(scene=sc), "apply_planning_scene")
    ok = r is not None and r.success
    msg = ("COLLISION CHECKING OFF for %d links%s - plan and execute in RViz now. "
           "Restart the launch to switch it back ON." % (len(names), (", removed: " + ", ".join(removed)) if removed else ""))
    node.get_logger().info(msg if ok else "FAILED to change the planning scene")
    print(msg if ok else "FAILED", flush=True)
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
