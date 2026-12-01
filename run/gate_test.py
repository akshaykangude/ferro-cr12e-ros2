#!/usr/bin/env python3
"""Simulation test of the goal gate + workspace (run with an isolated ROS_DOMAIN_ID). Nothing real moves."""
import math, time, threading
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, PositionConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray, Marker

rclpy.init()
n = rclpy.create_node("gate_test")
warns, ws, mk = [], {}, {}
n.create_subscription(String, "/ferro/warnings", lambda m: warns.append(m.data), 50)
lat = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(MarkerArray, "/ferro/workspace", lambda m: ws.update(n=len(m.markers[0].points), t=m.markers[-1].text), lat)
n.create_subscription(Marker, "/ferro/guard_marker", lambda m: mk.update({m.ns: m.text}), lat)
ac = ActionClient(n, MoveGroup, "/move_action")
ex = rclpy.executors.MultiThreadedExecutor(); ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
print("action server:", ac.wait_for_server(timeout_sec=30), flush=True)
names = ["joint_%d" % i for i in range(1, 7)]

def send(label, q_deg=None, pos=None):
    g = MoveGroup.Goal()
    g.request.group_name = "arm"; g.request.allowed_planning_time = 5.0; g.request.num_planning_attempts = 2
    g.request.max_velocity_scaling_factor = 0.3; g.request.max_acceleration_scaling_factor = 0.3
    c = Constraints()
    if q_deg is not None:
        for k, v in zip(names, q_deg):
            c.joint_constraints.append(JointConstraint(joint_name=k, position=math.radians(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
    if pos is not None:
        pc = PositionConstraint(); pc.header.frame_id = "world"; pc.link_name = "tcp"; pc.weight = 1.0
        bv = BoundingVolume(); bv.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.01]))
        p = Pose(); p.position.x, p.position.y, p.position.z = pos; p.orientation.w = 1.0
        bv.primitive_poses.append(p); pc.constraint_region = bv; c.position_constraints.append(pc)
    g.request.goal_constraints = [c]
    g.planning_options.plan_only = True
    nw = len(warns)
    gh = ac.send_goal_async(g)
    while not gh.done(): time.sleep(0.05)
    r = gh.result().get_result_async()
    while not r.done(): time.sleep(0.05)
    res = r.result().result
    time.sleep(0.3)
    msg = getattr(res.error_code, "message", "")
    pts = res.planned_trajectory.joint_trajectory.points
    end = [round(math.degrees(x), 1) for x in pts[-1].positions] if pts else []
    print("\n== %s\n   code=%d  message=%s\n   plan end=%s\n   warnings=%s" % (label, res.error_code.val, msg, end, warns[nw:]), flush=True)

send("normal goal [0,-20,60,0,60,0]", [0, -20, 60, 0, 60, 0])
send("RViz-marker style goal J1=-173 J2=-346 J3=-87 J6=360", [-173, -346, -87, 0, 0, 360])
send("J3 = 170 (outside +-160)", [0, 0, 170, 0, 0, 0])
send("self-collision goal J2=0 J3=155", [0, 0, 155, 0, 0, 0])
send("floor collision J2=100", [0, 100, 0, 0, 0, 0])
send("pose out of reach (2.0, 0, 0.5)", pos=(2.0, 0.0, 0.5))
time.sleep(2)
print("\nworkspace:", ws, flush=True)
print("rviz text:", mk, flush=True)
rclpy.shutdown()
