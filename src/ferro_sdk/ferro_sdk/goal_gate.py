"""
ferro_goal_gate - checks EVERY MoveIt goal before planning (RViz "Plan" / "Plan & Execute", SDK, API, jog box)
and says in plain words why a goal is not feasible.

It sits in front of move_group: move_group's action is remapped to /move_action_inner and this node serves
/move_action (moveit.launch.py goal_gate:=true, the default). For every joint goal:

  1. joint range   - a target at / beyond a limit is moved to the SAME pose +-360 deg, choosing the turn
                     closest to the current joint angle (fixes RViz marker goals such as J6 = 360, J2 = -346);
                     if no equivalent lies inside the range: REFUSED "J3 170.0 deg is outside -160..160"
  2. collision     - /check_state_validity: REFUSED "goal collides: forearm_link <-> base_link"
  3. singularity   - warning only (joint moves through a singularity are harmless)
Pose goals: REFUSED when the point is farther from the shoulder than the arm can reach.
If MoveIt itself fails, the error code is translated into a sentence with a hint.

Messages go to: the RViz text above the robot (/ferro/guard_marker, red = refused, orange = corrected,
green = OK), /ferro/warnings (monitor status bar, browser page), the console, and the action result
(error_code.message).
"""
import copy
import math
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from ferro_sdk.guard import Guard

ARM = ["joint_%d" % i for i in range(1, 7)]
MARGIN = math.radians(0.5)
TEXT = {
    MoveItErrorCodes.PLANNING_FAILED: "no collision-free path found in the planning time - try a closer goal, "
                                      "more planning time (Planning tab) or remove scene objects in the way",
    MoveItErrorCodes.TIMED_OUT: "planning timed out - give more planning time or choose a closer goal",
    MoveItErrorCodes.INVALID_MOTION_PLAN: "the plan became invalid (scene or robot changed) - plan again",
    MoveItErrorCodes.START_STATE_IN_COLLISION: "the CURRENT pose is in collision in the model - check offsets / "
                                               "calibration, or move away with the jog box",
    MoveItErrorCodes.START_STATE_VIOLATES_PATH_CONSTRAINTS: "the current pose breaks the path constraints",
    MoveItErrorCodes.START_STATE_INVALID: "the CURRENT pose is outside the joint range in the model",
    MoveItErrorCodes.GOAL_IN_COLLISION: "the goal pose is in collision",
    MoveItErrorCodes.GOAL_VIOLATES_PATH_CONSTRAINTS: "the goal breaks the path constraints",
    MoveItErrorCodes.GOAL_CONSTRAINTS_VIOLATED: "the goal cannot be met",
    MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS: "the goal is invalid (outside the joint range?)",
    MoveItErrorCodes.NO_IK_SOLUTION: "no joint solution for this TCP pose - out of reach, outside the joint "
                                     "range or in collision",
    MoveItErrorCodes.CONTROL_FAILED: "the arm did not follow the trajectory (drives enabled? obstruction?)",
    MoveItErrorCodes.PREEMPTED: "stopped",
}


def code_name(v):
    for k in dir(MoveItErrorCodes):
        if k.isupper() and getattr(MoveItErrorCodes, k) == v:
            return k
    return str(v)


class GoalGate(Node):
    def __init__(self):
        super().__init__("ferro_goal_gate")
        self.declare_parameter("base_frame", "world")
        self.declare_parameter("arm_group", "arm")
        self.cg = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.urdf = self.srdf = None
        self.guard = None
        self.limits = {}
        self.js = {}
        self.create_subscription(String, "/robot_description", self._urdf, latched, callback_group=self.cg)
        self.create_subscription(String, "/robot_description_semantic", self._srdf, latched, callback_group=self.cg)
        self.create_subscription(JointState, "/joint_states", self._js, 20, callback_group=self.cg)
        self.warn_pub = self.create_publisher(String, "/ferro/warnings", 20)
        self.marker = self.create_publisher(Marker, "/ferro/guard_marker", latched)
        self.valid = self.create_client(GetStateValidity, "/check_state_validity", callback_group=self.cg)
        self.inner = ActionClient(self, MoveGroup, "/move_action_inner", callback_group=self.cg)
        self.server = ActionServer(self, MoveGroup, "/move_action", execute_callback=self._execute,
                                   goal_callback=lambda g: GoalResponse.ACCEPT,
                                   cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=self.cg)
        self.get_logger().info("goal gate ready: /move_action -> checks -> /move_action_inner")

    # ------------------------------------------------------------------ model
    def _urdf(self, m):
        try:
            self.urdf = ET.fromstring(m.data)
        except ET.ParseError:
            return
        self.limits = {}
        for j in self.urdf.findall("joint"):
            li = j.find("limit")
            if li is not None and j.get("name") in ARM:
                self.limits[j.get("name")] = {k: float(li.get(k, "nan")) for k in ("lower", "upper", "velocity")}
        self.guard = None

    def _srdf(self, m):
        try:
            self.srdf = ET.fromstring(m.data)
        except ET.ParseError:
            return
        self.guard = None

    def _js(self, m):
        self.js.update(zip(m.name, m.position))

    def get_guard(self):
        if self.guard is None and self.urdf is not None and len(self.limits) == 6:
            tip = "tcp"
            if self.srdf is not None:
                c = self.srdf.find("./group[@name='%s']/chain" % self.get_parameter("arm_group").value)
                tip = c.get("tip_link") if c is not None else tip
            for base in (self.get_parameter("base_frame").value, "base_link"):
                try:
                    self.guard = Guard(self.urdf, base, tip, ARM, self.limits)
                    break
                except Exception:  # noqa: BLE001
                    continue
        return self.guard

    # ------------------------------------------------------------------ output
    def say(self, level, text):
        """level: ok / warn / refused"""
        if level == "ok":                       # rclpy: one severity per call site
            self.get_logger().info("GOAL CHECK: " + text)
        else:
            self.get_logger().warning("GOAL CHECK: " + text)
        if level != "ok":
            self.warn_pub.publish(String(data=("NOT FEASIBLE: " if level == "refused" else "") + text))
        mk = Marker()
        mk.header.frame_id = self.get_parameter("base_frame").value
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type = "ferro_goal_gate", 1, Marker.TEXT_VIEW_FACING
        mk.pose.position.z = 1.95
        mk.pose.orientation.w = 1.0
        mk.scale.z = 0.055
        col = {"ok": (0.1, 0.65, 0.2), "warn": (0.95, 0.55, 0.05), "refused": (0.9, 0.1, 0.1)}[level]
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = (*col, 1.0)
        head = {"ok": "GOAL OK", "warn": "GOAL CORRECTED / WARNING", "refused": "GOAL NOT FEASIBLE"}[level]
        lines, line = [], ""
        for w in text.split(" "):
            if len(line) + len(w) > 70:
                lines.append(line)
                line = ""
            line += w + " "
        lines.append(line)
        mk.text = head + "\n" + "\n".join(lines[:6])
        self.marker.publish(mk)

    def _start(self, req):
        st = dict(self.js)
        rs = req.start_state
        if rs and rs.joint_state.name and not rs.is_diff:
            st.update(zip(rs.joint_state.name, rs.joint_state.position))
        elif rs and rs.joint_state.name:
            st.update(zip(rs.joint_state.name, rs.joint_state.position))
        return st

    # ------------------------------------------------------------------ checks
    def check(self, goal):
        """-> (goal, refused_text or '', [warnings]); may correct the joint targets in place."""
        req = goal.request
        g = self.get_guard()
        if g is None or req.group_name not in ("", self.get_parameter("arm_group").value):
            return goal, "", []
        start = self._start(req)
        warns = []
        for ci, c in enumerate(req.goal_constraints):
            jcs = [jc for jc in c.joint_constraints if jc.joint_name in ARM]
            if jcs:
                tgt = {n: start.get(n, 0.0) for n in ARM}
                for jc in jcs:
                    n = jc.joint_name
                    L = self.limits[n]
                    lo, hi = L["lower"] + MARGIN, L["upper"] - MARGIN
                    v = jc.position
                    cands = [v + k * 2 * math.pi for k in range(-3, 4) if lo <= v + k * 2 * math.pi <= hi]
                    if not cands:
                        return goal, ("J%s target %.1f deg is outside its range %.0f..%.0f deg (no equivalent "
                                      "angle inside) - choose an angle inside the range"
                                      % (n[-1], math.degrees(v), math.degrees(L["lower"]),
                                         math.degrees(L["upper"]))), warns
                    best = min(cands, key=lambda a: abs(a - start.get(n, 0.0)))
                    if abs(best - v) > 1e-6:
                        why = "at its limit" if not (lo <= v <= hi) else "a long way round"
                        warns.append("J%s %.1f deg is %s -> using the same pose at %.1f deg (shorter turn)"
                                     % (n[-1], math.degrees(v), why, math.degrees(best)))
                        jc.position = best
                    tgt[n] = jc.position
                q = [tgt[n] for n in ARM]
                hit = self.collision(q)
                if hit:
                    return goal, "goal pose collides: " + hit, warns
                s = g.sigma(q)
                if s < g.warn_sigma:
                    warns.append("goal is near a singularity (%s) - fine for this joint move, but straight-line "
                                 "moves from there will not work" % ", ".join(g.kind(q)))
                big = [n for n in ARM if abs(tgt[n] - start.get(n, 0.0)) > math.radians(200)]
                if big:
                    warns.append("large turn on %s (> 200 deg) - check this is what you want"
                                 % ", ".join("J" + n[-1] for n in big))
            for pc in c.position_constraints:
                if not pc.constraint_region.primitive_poses:
                    continue
                p = pc.constraint_region.primitive_poses[0].position
                T0, axes = g._frames([0.0] * 6)
                sh = axes[1][1]
                reach = math.dist(tuple(sh), tuple(T0[:3, 3]))
                d = math.dist((p.x, p.y, p.z), tuple(sh))
                if d > reach + 0.005:
                    return goal, ("TCP target (%.3f, %.3f, %.3f) m is %.0f mm from the shoulder - OUT OF REACH "
                                  "(max %.0f mm, see the green workspace dome)"
                                  % (p.x, p.y, p.z, 1000 * d, 1000 * reach)), warns
                if p.z < 0.0:
                    return goal, "TCP target is below the floor (z = %.3f m)" % p.z, warns
        return goal, "", warns

    def collision(self, q):
        if not self.valid.wait_for_service(timeout_sec=2.0):
            return ""
        r = GetStateValidity.Request()
        r.group_name = self.get_parameter("arm_group").value
        r.robot_state = RobotState()
        r.robot_state.joint_state.name = list(ARM)
        r.robot_state.joint_state.position = [float(x) for x in q]
        r.robot_state.is_diff = True
        ev = threading.Event()
        fut = self.valid.call_async(r)
        fut.add_done_callback(lambda _f: ev.set())
        if not ev.wait(5.0) or fut.result() is None:
            return ""
        res = fut.result()
        if res.valid:
            return ""
        pairs = sorted({"%s <-> %s" % tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in res.contacts})
        return ", ".join(pairs[:4]) or "in collision / constraint violated"

    # ------------------------------------------------------------------ action
    def _fail(self, gh, code, text):
        res = MoveGroup.Result()
        res.error_code.val = code
        if hasattr(res.error_code, "message"):
            res.error_code.message = text
        if hasattr(res.error_code, "source"):
            res.error_code.source = "ferro_goal_gate"
        gh.abort()
        return res

    def _execute(self, gh):
        goal = copy.deepcopy(gh.request)
        try:
            goal, refused, warns = self.check(goal)
        except Exception as e:  # noqa: BLE001 - never block planning because of the gate itself
            self.get_logger().error("goal check failed (%s) - passing the goal on unchecked" % e)
            refused, warns = "", []
        if refused:
            self.say("refused", refused)
            code = (MoveItErrorCodes.GOAL_IN_COLLISION if "collides" in refused else
                    MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS)
            return self._fail(gh, code, refused)
        if warns:
            self.say("warn", " | ".join(warns))
        if not self.inner.wait_for_server(timeout_sec=10.0):
            return self._fail(gh, MoveItErrorCodes.FAILURE, "move_group (/move_action_inner) not available")
        done = threading.Event()
        box = {}
        sent = self.inner.send_goal_async(goal, feedback_callback=lambda fb: gh.publish_feedback(fb.feedback))
        sent.add_done_callback(lambda f: (box.__setitem__("gh", f.result()), done.set()))
        done.wait(15.0)
        igh = box.get("gh")
        if igh is None or not igh.accepted:
            return self._fail(gh, MoveItErrorCodes.FAILURE, "move_group rejected the goal")
        done2 = threading.Event()
        rf = igh.get_result_async()
        rf.add_done_callback(lambda f: done2.set())
        while not done2.wait(0.05):
            if gh.is_cancel_requested:
                igh.cancel_goal_async()
                done2.wait(10.0)
                break
        r = rf.result()
        if r is None:
            return self._fail(gh, MoveItErrorCodes.FAILURE, "no result from move_group")
        res = r.result
        v = res.error_code.val
        if v == MoveItErrorCodes.SUCCESS:
            if not warns:
                self.say("ok", "planned%s" % (" and executed" if not goal.planning_options.plan_only else ""))
            gh.succeed()
        else:
            text = "%s: %s" % (code_name(v), TEXT.get(v, "see the move_group log"))
            self.say("refused", text)
            if hasattr(res.error_code, "message") and not res.error_code.message:
                res.error_code.message = text
            if gh.is_cancel_requested or v == MoveItErrorCodes.PREEMPTED:
                gh.canceled()
            else:
                gh.abort()
        return res


def main(args=None):
    rclpy.init(args=args)
    n = GoalGate()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, getattr(rclpy.executors, "ExternalShutdownException", KeyboardInterrupt)):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
