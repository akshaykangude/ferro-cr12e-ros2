#!/usr/bin/env python3
"""SIMULATED drives test (isolated ROS domain): plan + execute with MoveIt (Ruckig smoothing) through the real
driver code (transport:=sim) and measure smoothness. Nothing real moves."""
import math, threading, time
import numpy as np
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

rclpy.init()
n = rclpy.create_node("smooth_test")
log = []
n.create_subscription(JointState, "/joint_states", lambda m: log.append((time.monotonic(), dict(zip(m.name, m.position)))), 50)
ex = rclpy.executors.MultiThreadedExecutor(); ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
en = n.create_client(Trigger, "/ferro_driver/enable")
print("enable service:", en.wait_for_service(timeout_sec=30), flush=True)
f = en.call_async(Trigger.Request())
while not f.done(): time.sleep(0.05)
print("enable:", f.result().success, f.result().message, flush=True)
time.sleep(2)
ac = ActionClient(n, MoveGroup, "/move_action"); print("move_action:", ac.wait_for_server(timeout_sec=30), flush=True)
names = ["joint_%d" % i for i in range(1, 7)]

def move(q_deg, label, vs=0.5, acs=0.5):
    g = MoveGroup.Goal(); r = g.request
    r.group_name = "arm"; r.allowed_planning_time = 5.0; r.num_planning_attempts = 2
    r.max_velocity_scaling_factor = vs; r.max_acceleration_scaling_factor = acs
    c = Constraints()
    for k, v in zip(names, q_deg):
        c.joint_constraints.append(JointConstraint(joint_name=k, position=math.radians(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
    r.goal_constraints = [c]; g.planning_options.plan_only = False
    t0 = time.monotonic(); i0 = len(log)
    gh = ac.send_goal_async(g)
    while not gh.done(): time.sleep(0.05)
    rf = gh.result().get_result_async()
    while not rf.done(): time.sleep(0.05)
    res = rf.result().result
    time.sleep(1.0)
    seg = log[i0:]
    t = np.array([s[0] for s in seg]); p = np.array([[s[1].get(k, 0) for k in names] for s in seg])
    # resample at 50 Hz
    tt = np.arange(t[0], t[-1], 0.02); P = np.array([np.interp(tt, t, p[:, i]) for i in range(6)]).T
    v = np.gradient(P, 0.02, axis=0); a = np.gradient(v, 0.02, axis=0)
    k = int(np.argmax(np.abs(P[-1] - P[0])))
    vk = v[:, k]; moving = np.abs(vk) > 0.2 * np.abs(vk).max()
    ripple = np.std(np.diff(vk[moving])) / (np.abs(vk).max() + 1e-9) if moving.sum() > 3 else 0
    reversals = int(np.sum(np.diff(np.sign(vk[moving])) != 0)) if moving.sum() > 3 else 0
    pts = res.planned_trajectory.joint_trajectory.points
    print("== %s  code=%d  points=%d  dur=%.1fs  peak v=%.1f deg/s  peak acc=%.1f deg/s2  speed ripple=%.3f  v-sign flips while moving=%d  final err=%.3f deg"
          % (label, res.error_code.val, len(pts), time.monotonic() - t0, math.degrees(np.abs(vk).max()), math.degrees(np.abs(a[:, k]).max()),
             ripple, reversals, math.degrees(abs(P[-1, k] - math.radians(q_deg[k])))), flush=True)

move([20, 0, 0, 0, 0, 0], "J1 0->20 deg")
move([20, -15, 30, 0, 20, 0], "multi-joint")
move([0, 0, 0, 0, 0, 0], "back to zero")
rclpy.shutdown()
