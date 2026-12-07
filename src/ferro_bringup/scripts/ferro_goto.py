#!/usr/bin/env python3
"""
ferro_goto.py - plan + execute with MoveIt to a named SRDF pose or joint values (example client for your nodes).

  ros2 run ferro_bringup ferro_goto.py ready
  ros2 run ferro_bringup ferro_goto.py pick_low --speed 0.2
  ros2 run ferro_bringup ferro_goto.py --joints 0 -0.5 1.2 0 1.57 0          (rad)
  ros2 run ferro_bringup ferro_goto.py open --group gripper
"""
import argparse
import sys
import xml.etree.ElementTree as ET

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pose", nargs="?", default=None)
    ap.add_argument("--joints", nargs="+", type=float)
    ap.add_argument("--group", default="arm")
    ap.add_argument("--speed", type=float, default=0.3, help="velocity + acceleration scaling 0..1")
    ap.add_argument("--planner", default="", help="e.g. PTP / LIN with --pipeline pilz_industrial_motion_planner")
    ap.add_argument("--pipeline", default="")
    ap.add_argument("--plan-only", action="store_true")
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Node("ferro_goto")
    srdf = {}

    def on_srdf(m):
        srdf["xml"] = m.data
    node.create_subscription(String, "/robot_description_semantic", on_srdf,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = node.get_clock().now().nanoseconds + 5e9
    while "xml" not in srdf and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if "xml" not in srdf:
        node.get_logger().error("no robot running (no /robot_description_semantic). Start one first, e.g. "
                                "'ros2 launch ferro_bringup mock.launch.py ee:=gripper_2f' in another terminal")
        return 1
    root = ET.fromstring(srdf["xml"])
    grp = root.find("./group[@name='%s']" % a.group)
    if a.joints:
        jn = [j.get("name") for j in root.iter("joint")] if grp is None else None
        names = ["joint_%d" % i for i in range(1, len(a.joints) + 1)] if a.group == "arm" else jn
        target = dict(zip(names, a.joints))
    else:
        gs = root.find("./group_state[@name='%s'][@group='%s']" % (a.pose, a.group))
        if gs is None:
            names = sorted({g.get("name") for g in root.iter("group_state") if g.get("group") == a.group})
            node.get_logger().error("pose '%s' not in group '%s'. Known: %s" % (a.pose, a.group, ", ".join(names)))
            return 1
        target = {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}

    goal = MoveGroup.Goal()
    r = goal.request
    r.group_name = a.group
    r.num_planning_attempts = 5
    r.allowed_planning_time = 5.0
    r.max_velocity_scaling_factor = a.speed
    r.max_acceleration_scaling_factor = a.speed
    r.pipeline_id, r.planner_id = a.pipeline, a.planner
    c = Constraints()
    for n, v in target.items():
        c.joint_constraints.append(JointConstraint(joint_name=n, position=v, tolerance_above=1e-3,
                                                   tolerance_below=1e-3, weight=1.0))
    r.goal_constraints.append(c)
    goal.planning_options.plan_only = a.plan_only
    cli = ActionClient(node, MoveGroup, "/move_action")
    if not cli.wait_for_server(timeout_sec=10.0):
        node.get_logger().error("/move_action not available")
        return 1
    fut = cli.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut)
    gh = fut.result()
    if not gh.accepted:
        node.get_logger().error("goal rejected")
        return 1
    rf = gh.get_result_async()
    rclpy.spin_until_future_complete(node, rf)
    res = rf.result().result
    ok = res.error_code.val == MoveItErrorCodes.SUCCESS
    pts = len(res.planned_trajectory.joint_trajectory.points)
    dur = res.planned_trajectory.joint_trajectory.points[-1].time_from_start if pts else None
    node.get_logger().info("%s -> %s (error %d, %d points, %.2f s)" % (
        a.pose or "joints", "SUCCESS" if ok else "FAILED", res.error_code.val, pts,
        dur.sec + dur.nanosec * 1e-9 if dur else 0))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
