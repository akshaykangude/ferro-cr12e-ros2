#!/usr/bin/env python3
"""PLAN ONLY (nothing moves): check start/goal validity and ask MoveIt for a plan to a few joint targets."""
import math, sys, time
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState

rclpy.init()
n = rclpy.create_node("ferro_plan_test")
js = {}
n.create_subscription(JointState, "/joint_states", lambda m: js.update(dict(zip(m.name, m.position))), 10)
end = time.time() + 10
while time.time() < end and len(js) < 6:
    rclpy.spin_once(n, timeout_sec=0.2)
names = ["joint_%d" % i for i in range(1, 7)]
cur = [js.get(k, float("nan")) for k in names]
print("current [deg]:", [round(math.degrees(x), 2) for x in cur], flush=True)
val = n.create_client(GetStateValidity, "/check_state_validity")
val.wait_for_service(timeout_sec=10)
act = ActionClient(n, MoveGroup, "/move_action")
act.wait_for_server(timeout_sec=10)

def valid(q, label):
    r = GetStateValidity.Request()
    r.group_name = "arm"
    r.robot_state = RobotState()
    r.robot_state.joint_state.name = names
    r.robot_state.joint_state.position = [float(x) for x in q]
    f = val.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    res = f.result()
    c = ["%s<->%s" % (x.contact_body_1, x.contact_body_2) for x in res.contacts] if res else []
    print("  %-28s valid=%s %s" % (label, res.valid if res else "?", ("contacts: " + ", ".join(sorted(set(c)))) if c else ""), flush=True)

def plan(q_deg, label):
    q = [math.radians(x) for x in q_deg]
    valid(q, "goal " + label)
    g = MoveGroup.Goal()
    g.request.group_name = "arm"
    g.request.num_planning_attempts = 3
    g.request.allowed_planning_time = 5.0
    g.request.max_velocity_scaling_factor = 0.2
    g.request.max_acceleration_scaling_factor = 0.2
    c = Constraints()
    for k, v in zip(names, q):
        c.joint_constraints.append(JointConstraint(joint_name=k, position=v, tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
    g.request.goal_constraints = [c]
    g.planning_options.plan_only = True
    f = act.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    gh = f.result()
    r = gh.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20)
    res = r.result().result
    pts = len(res.planned_trajectory.joint_trajectory.points)
    print("  plan %-24s error_code=%d  points=%d  time=%.2fs" % (label, res.error_code.val, pts, res.planning_time), flush=True)

valid(cur, "current (start)")
for q, l in (([0, 0, 0, 0, 0, 0], "zero"), ([0, 0, 10, 0, 0, 0], "J3 +10"), ([0, -10, 0, 0, 0, 0], "J2 -10"),
             ([0, -20, 60, 0, 60, 0], "[0,-20,60,0,60,0]"), ([0, 0, -90, 0, 90, 0], "now preset")):
    plan(q, l)
rclpy.shutdown()
