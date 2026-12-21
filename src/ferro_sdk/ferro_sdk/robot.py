"""
ferro_sdk.robot - one Python class to drive the FERRO arm (Ferro 14R-12P-CAN) through ROS 2 / MoveIt 2.

The same code runs in every mode (mock, Gazebo, real arm, Isaac Sim):

    from ferro_sdk import Ferro
    robot = Ferro()                                   # connects to the running bringup
    robot.enable()                                    # real arm: arms the driver; simulation: no-op
    robot.move_named("ready")
    robot.move_pose(0.55, 0.0, 0.35, 3.1416, 0, 0)    # x y z [m] roll pitch yaw [rad], frame "world"
    robot.move_relative(dz=-0.10, linear=True)        # straight down 10 cm
    robot.gripper("close")
    print(robot.joints(), robot.tcp_pose())
    robot.shutdown()

Every motion returns a Result (truthy on success) or, with wait=False, a Motion handle
(.done(), .result(timeout), .cancel()).

Threading: without a node argument the SDK creates its own node and spins it in a background
thread, so all calls can block safely from your main thread. If you pass your own node, spin it
in a MultiThreadedExecutor (or another thread) and do not call blocking SDK methods from inside a
callback of a single-threaded executor.
"""
import copy
import math
import threading
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose as PoseMsg, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, OrientationConstraint, PlanningScene, PositionConstraint,
                             RobotState as MoveItRobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionFK, GetPositionIK, GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ferro_sdk.guard import Guard
from ferro_sdk.path_tools import is_detour, mesh_for_scene, suggestion_poses, tcp_time_scale
from ferro_sdk.motion_profiles import ProfileLib, parse as parse_profile, retime

try:
    from ferro_msgs.msg import DriveStates
except ImportError:                                    # SDK still works without the driver messages
    DriveStates = None

try:
    import tf2_ros
except ImportError:
    tf2_ros = None

_ERR = {v: k for k, v in MoveItErrorCodes.__dict__.items() if k.isupper() and isinstance(v, int)}


# ============================================================================ small value types
def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def rpy_from_quat(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    s = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(s)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def quat_rotate(q, v):
    x, y, z, w = q
    p = quat_mul(quat_mul(q, (v[0], v[1], v[2], 0.0)), (-x, -y, -z, w))
    return p[0], p[1], p[2]


@dataclass
class Pose:
    """TCP / object pose. Position in metres, orientation as quaternion (x, y, z, w)."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0
    frame: str = "world"

    @classmethod
    def from_rpy(cls, x, y, z, roll=0.0, pitch=0.0, yaw=0.0, frame="world"):
        qx, qy, qz, qw = quat_from_rpy(roll, pitch, yaw)
        return cls(x, y, z, qx, qy, qz, qw, frame)

    @classmethod
    def from_msg(cls, m, frame="world"):
        if isinstance(m, PoseStamped):
            frame, m = m.header.frame_id or frame, m.pose
        return cls(m.position.x, m.position.y, m.position.z, m.orientation.x, m.orientation.y,
                   m.orientation.z, m.orientation.w, frame)

    @property
    def rpy(self):
        return rpy_from_quat(self.qx, self.qy, self.qz, self.qw)

    @property
    def xyz(self):
        return self.x, self.y, self.z

    def to_msg(self) -> PoseMsg:
        m = PoseMsg()
        m.position.x, m.position.y, m.position.z = float(self.x), float(self.y), float(self.z)
        n = math.sqrt(self.qx ** 2 + self.qy ** 2 + self.qz ** 2 + self.qw ** 2) or 1.0
        m.orientation.x, m.orientation.y = self.qx / n, self.qy / n
        m.orientation.z, m.orientation.w = self.qz / n, self.qw / n
        return m

    def to_stamped(self, stamp=None) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = self.frame
        if stamp is not None:
            ps.header.stamp = stamp
        ps.pose = self.to_msg()
        return ps

    def as_dict(self):
        r, p, y = self.rpy
        return {"frame": self.frame, "x": self.x, "y": self.y, "z": self.z, "qx": self.qx, "qy": self.qy,
                "qz": self.qz, "qw": self.qw, "roll": r, "pitch": p, "yaw": y}

    def __repr__(self):
        r, p, y = (math.degrees(a) for a in self.rpy)
        return "Pose(%s: x=%.4f y=%.4f z=%.4f | rpy=%.1f, %.1f, %.1f deg)" % (self.frame, self.x, self.y,
                                                                             self.z, r, p, y)


@dataclass
class Result:
    success: bool
    message: str = ""
    error_code: int = 0
    duration: float = 0.0              # planned trajectory duration [s]
    planning_time: float = 0.0
    trajectory: object = field(default=None, repr=False)

    def __bool__(self):
        return self.success


class FerroError(RuntimeError):
    pass


class Motion:
    """Handle of a motion started with wait=False."""

    def __init__(self, robot, runner):
        self._robot = robot
        self._done = threading.Event()
        self._result = None
        self._goal_handles = []

        def run():
            try:
                self._result = runner(self)
            except Exception as e:  # noqa: BLE001 - report every failure as a Result
                self._result = Result(False, "exception: %s" % e)
            finally:
                self._done.set()
                robot._motion_finished(self)
        threading.Thread(target=run, daemon=True).start()

    def done(self) -> bool:
        return self._done.is_set()

    def result(self, timeout: Optional[float] = None) -> Optional[Result]:
        self._done.wait(timeout)
        return self._result

    def cancel(self):
        self._cancelled = True
        for gh in list(self._goal_handles):
            try:
                gh.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass


# ============================================================================ the robot
class Ferro:
    """High-level client for the FERRO arm. See module docstring for an example."""

    PLANNERS = {
        "ompl": ("ompl", "RRTConnectkConfigDefault"),
        "ptp": ("pilz_industrial_motion_planner", "PTP"),
        "lin": ("pilz_industrial_motion_planner", "LIN"),
        "circ": ("pilz_industrial_motion_planner", "CIRC"),
    }

    def __init__(self, node: Optional[Node] = None, *, arm_group: str = "arm", gripper_group: str = "gripper",
                 base_frame: str = "world", tcp_frame: Optional[str] = None, driver: str = "/ferro_driver",
                 arm_controller: str = "arm_controller", gripper_controller: str = "gripper_controller",
                 default_speed: float = 0.2, planning_time: float = 5.0, connect_timeout: float = 20.0):
        self._own = node is None
        self._inited = False
        if self._own:
            if not rclpy.ok():
                rclpy.init()
                self._inited = True
            node = rclpy.create_node("ferro_sdk_%d" % (int(time.time() * 1000) % 100000))
            self._exec = SingleThreadedExecutor()
            self._exec.add_node(node)
            self._running = True
            self._spin = threading.Thread(target=self._spin_loop, daemon=True)
            self._spin.start()
        self.node = node
        self.log = node.get_logger()
        self.arm_group, self.gripper_group = arm_group, gripper_group
        self.base_frame = base_frame
        self.default_speed = default_speed
        self.seeded_ik = True            # move_pose: IK from current joints, then joint-space plan
        # motion guard: joint range + singularity check of every goal and planned trajectory (warn + correct)
        self.guard_enabled = True
        self.linear_fallback = True      # straight line impossible (singularity / range) -> collision-free joint move
        self.profiles = ProfileLib()     # named motion profiles (~/.ferro/motion_profiles.json, shared with ferro_web)
        self.default_profile = None      # None = MoveIt's own timing; a name / dict = re-time every move with it
        self.free_tcp_speed = 0.25       # m/s: a planned detour (OMPL went round something) never moves the TCP faster
        self.auto_replan = True          # scene object added / moved into a running path: stop, re-plan, continue
        self.replan_wait_s = 20.0        # no way round: keep trying this long (the object may be taken away)
        self._scene_ver = 0              # +1 on every planning-scene change made through this SDK
        self._guard = None
        self._guard_warns = None
        self.planning_time = planning_time
        self._driver = driver
        self._lock = threading.Lock()
        self._js: Dict[str, tuple] = {}
        self._created = time.time()
        self._js_stamp = 0.0
        self._js_callbacks = []
        self._drive = None
        self._srdf = None
        self._urdf = None
        self._motions = set()
        self._attached = set()
        self.last_message = ""

        node.create_subscription(JointState, "/joint_states", self._on_js, qos_profile_sensor_data)
        self._warn_pub = node.create_publisher(String, "/ferro/warnings", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "/robot_description_semantic", self._on_srdf, latched)
        node.create_subscription(String, "/robot_description", self._on_urdf, latched)
        if DriveStates is not None:
            node.create_subscription(DriveStates, driver + "/drive_states", self._on_drive, 10)
        if tf2_ros is not None:
            self._tf = tf2_ros.Buffer()
            self._tfl = tf2_ros.TransformListener(self._tf, node, spin_thread=False)
        else:
            self._tf = None

        self._move = ActionClient(node, MoveGroup, "/move_action")
        self._exe = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
        self._arm_jtc = ActionClient(node, FollowJointTrajectory, "/%s/follow_joint_trajectory" % arm_controller)
        self._grip_jtc = ActionClient(node, FollowJointTrajectory,
                                      "/%s/follow_joint_trajectory" % gripper_controller)
        self._ik = node.create_client(GetPositionIK, "/compute_ik")
        self._fk = node.create_client(GetPositionFK, "/compute_fk")
        self._cart = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self._scene = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self._valid = node.create_client(GetStateValidity, "/check_state_validity")
        self._drv = {n: node.create_client(Trigger, "%s/%s" % (driver, n))
                     for n in ("enable", "disable", "stop", "fault_reset", "calibrate_zero")}

        # wait for the robot description + joint states (MoveIt is waited for lazily)
        end = time.time() + connect_timeout
        while time.time() < end and (self._srdf is None or self._urdf is None or not self._js):
            time.sleep(0.05)
        if self._srdf is None:
            self.log.warn("no /robot_description_semantic yet (is move_group running?) - "
                          "named poses / groups unavailable until it appears")
        if not self._js:
            self.log.warn("no /joint_states yet")
        self.tcp_frame = tcp_frame or self._srdf_tip() or "tcp"
        t_end = time.time() + 2.0                             # discover the real-arm driver (if running)
        while time.time() < t_end and self._drive is None and not self._drv["enable"].service_is_ready():
            time.sleep(0.05)
        self.wait_for_state(min(3.0, max(0.0, end - time.time())))
        if self._tf is not None and self._js:                 # first TF of the TCP (max 3 s)
            self.tcp_pose(timeout=3.0)

    # ------------------------------------------------------------------ subscriptions
    def _on_js(self, m: JointState):
        now = time.time()
        with self._lock:
            for i, n in enumerate(m.name):
                self._js[n] = (m.position[i] if i < len(m.position) else float("nan"),
                               m.velocity[i] if i < len(m.velocity) else 0.0,
                               m.effort[i] if i < len(m.effort) else 0.0)
            self._js_stamp = now
        for cb in list(self._js_callbacks):
            try:
                cb(self)
            except Exception as e:  # noqa: BLE001
                self.log.error("state callback: %s" % e, throttle_duration_sec=2.0)

    def _on_srdf(self, m):
        try:
            self._srdf = ET.fromstring(m.data)
        except ET.ParseError:
            pass

    def _on_urdf(self, m):
        try:
            self._urdf = ET.fromstring(m.data)
        except ET.ParseError:
            pass

    def _on_drive(self, m):
        self._drive = m

    # ------------------------------------------------------------------ description info
    def _srdf_group(self, group):
        if self._srdf is None:
            return None
        return self._srdf.find("./group[@name='%s']" % group)

    def _srdf_tip(self):
        g = self._srdf_group(self.arm_group)
        if g is not None and g.find("chain") is not None:
            return g.find("chain").get("tip_link")
        return None

    def group_joints(self, group: Optional[str] = None) -> List[str]:
        """Active joint names of a planning group (arm by default)."""
        group = group or self.arm_group
        g = self._srdf_group(group)
        if g is None:
            return ["joint_%d" % i for i in range(1, 7)] if group == self.arm_group else []
        names = [j.get("name") for j in g.findall("joint")]
        ch = g.find("chain")
        if ch is not None:
            if self._urdf is None:
                return ["joint_%d" % i for i in range(1, 7)]
            names = self._chain_joints(ch.get("base_link"), ch.get("tip_link"))
        return names

    def _chain_joints(self, base, tip):
        parent_of = {}
        for j in self._urdf.findall("joint"):
            parent_of[j.find("child").get("link")] = (j.find("parent").get("link"), j.get("name"), j.get("type"))
        out, link = [], tip
        while link != base and link in parent_of:
            p, name, typ = parent_of[link]
            if typ not in ("fixed", "floating", "planar"):
                out.append(name)
            link = p
        return list(reversed(out))

    def named_poses(self, group: Optional[str] = None) -> Dict[str, Dict[str, float]]:
        """{name: {joint: value}} from the SRDF."""
        group = group or self.arm_group
        out = {}
        if self._srdf is not None:
            for gs in self._srdf.findall("group_state"):
                if gs.get("group") == group:
                    out[gs.get("name")] = {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
        return out

    def joint_limits(self) -> Dict[str, Dict[str, float]]:
        out = {}
        if self._urdf is not None:
            for j in self._urdf.findall("joint"):
                lim = j.find("limit")
                if lim is not None and j.get("type") != "fixed":
                    out[j.get("name")] = {k: float(lim.get(k, "nan")) for k in ("lower", "upper", "velocity", "effort")}
        return out

    @property
    def has_gripper(self) -> bool:
        return bool(self.named_poses(self.gripper_group))

    @property
    def is_real(self) -> bool:
        """True when the real-arm driver (ferro_driver) is running."""
        return self._drive is not None or self._drv["enable"].service_is_ready()

    # ------------------------------------------------------------------ state
    def wait_for_state(self, timeout=5.0) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            if all(n in self._js for n in self.group_joints()):
                return True
            time.sleep(0.02)
        return False

    def joints(self, group: Optional[str] = None) -> List[float]:
        """Current joint positions [rad] in group order."""
        with self._lock:
            return [self._js.get(n, (float("nan"),))[0] for n in self.group_joints(group)]

    def joint_state(self) -> Dict[str, Dict[str, float]]:
        with self._lock:
            return {n: {"position": v[0], "velocity": v[1], "effort": v[2]} for n, v in self._js.items()}

    def velocities(self) -> List[float]:
        with self._lock:
            return [self._js.get(n, (0, 0.0))[1] for n in self.group_joints()]

    def efforts(self) -> List[float]:
        with self._lock:
            return [self._js.get(n, (0, 0, 0.0))[2] for n in self.group_joints()]

    def tcp_pose(self, frame: Optional[str] = None, link: Optional[str] = None, timeout=1.0) -> Optional[Pose]:
        """TCP pose (or any link) in `frame` (default base frame) from TF."""
        frame, link = frame or self.base_frame, link or self.tcp_frame
        if self._tf is None:
            return self.fk(self.joints(), link=link, frame=frame)
        end = time.time() + timeout
        while True:
            try:
                t = self._tf.lookup_transform(frame, link, rclpy.time.Time())
                tr, q = t.transform.translation, t.transform.rotation
                return Pose(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w, frame)
            except Exception:  # noqa: BLE001 - TF not ready yet
                if time.time() > end:
                    return None
                time.sleep(0.02)

    def gripper_opening(self) -> float:
        """0 = closed ... 1 = open, NaN without gripper."""
        poses = self.named_poses(self.gripper_group)
        if "open" not in poses or "close" not in poses:
            return float("nan")
        o, c = poses["open"], poses["close"]
        fr = []
        with self._lock:
            for j in o:
                if j in self._js and abs(o[j] - c.get(j, 0.0)) > 1e-9:
                    fr.append((self._js[j][0] - c.get(j, 0.0)) / (o[j] - c.get(j, 0.0)))
        return max(0.0, min(1.0, sum(fr) / len(fr))) if fr else float("nan")

    def drive_states(self):
        """Latest ferro_msgs/DriveStates of the real arm (None in simulation)."""
        return self._drive

    @property
    def ready(self) -> bool:
        if self.is_real:
            end = time.time() + 2.0              # fresh process: first drive_states may still be in flight
            while self._drive is None and time.time() < end:
                time.sleep(0.02)
            return bool(self._drive and self._drive.armed)
        return True

    @property
    def moving(self) -> bool:
        return any(not m.done() for m in list(self._motions))

    def on_state(self, callback):
        """callback(robot) on every /joint_states message (runs in the SDK spin thread - keep it short)."""
        self._js_callbacks.append(callback)
        return callback

    # ------------------------------------------------------------------ driver (real arm)
    def _trigger(self, name, sim_ok_msg):
        c = self._drv[name]
        # give DDS discovery time before deciding "simulation" - only needed right after start-up
        wait = 2.0 if self._drive is None and time.time() - self._created < 10.0 else 0.2
        if not c.wait_for_service(timeout_sec=wait):
            return Result(True, sim_ok_msg)
        r = self._call(c, Trigger.Request(), timeout=30.0)
        if r is None:
            return Result(False, "%s: no reply" % name)
        return Result(r.success, r.message)

    def enable(self) -> Result:
        """Real arm: enable all drives (holds current pose). Simulation: nothing to do."""
        r = self._trigger("enable", "simulation: always enabled")
        if r and self.is_real:                                # wait until the driver reports "armed"
            end = time.time() + 2.0
            while time.time() < end and not (self._drive and self._drive.armed):
                time.sleep(0.02)
        return r

    def disable(self) -> Result:
        return self._trigger("disable", "simulation: nothing to disable")

    def fault_reset(self) -> Result:
        return self._trigger("fault_reset", "simulation: no faults")

    def calibrate_zero(self) -> Result:
        return self._trigger("calibrate_zero", "simulation: no calibration needed")

    def stop(self) -> Result:
        """Cancel every running motion; the controller holds the current position."""
        for m in list(self._motions):
            m.cancel()
        return Result(True, "motion cancelled")

    def estop(self) -> Result:
        """Cancel motions AND (real arm) quick-stop + disable all drives."""
        self.stop()
        return self._trigger("stop", "simulation: motions cancelled")

    # ------------------------------------------------------------------ motions
    def move_joints(self, positions: Sequence[float], speed: Optional[float] = None, planner: str = "ompl",
                    relative: bool = False, wait: bool = True, group: Optional[str] = None, _warns=None,
                    accel: Optional[float] = None, profile=None):
        """Joint-space move. positions [rad] in group order (or a {joint: value} dict).
        profile: motion profile name (library / scurve / trapezoid / quintic) or dict - MoveIt plans the path,
        the profile gives the timing (None = default_profile)."""
        names = self.group_joints(group)
        if isinstance(positions, dict):
            target = {k: float(v) for k, v in positions.items()}
        else:
            if len(positions) != len(names):
                raise ValueError("expected %d joint values for %s" % (len(names), names))
            target = dict(zip(names, map(float, positions)))
        if relative:
            cur = dict(zip(names, self.joints(group)))
            target = {k: cur[k] + v for k, v in target.items()}
        warns = list(_warns or [])
        g = self.guard() if (group or self.arm_group) == self.arm_group else None
        if g is not None:
            target, w = g.correct_range(target)
            warns += w
            warns += g.check_goal([target.get(n, 0.0) for n in g.names])[1]
            self._warn(warns)
        self._check_limits(target)
        c = Constraints()
        for n, v in target.items():
            c.joint_constraints.append(JointConstraint(joint_name=n, position=v, tolerance_above=1e-4,
                                                       tolerance_below=1e-4, weight=1.0))
        return self._plan_execute(c, speed, planner, group or self.arm_group, wait, warns=warns,
                                  joint_goal=[target[n] for n in self.group_joints(group)], accel=accel,
                                  profile=profile)

    def move_named(self, name: str, speed: Optional[float] = None, group: Optional[str] = None, accel: Optional[float] = None,
                   planner: str = "ompl", wait: bool = True, profile=None):
        group = group or self.arm_group
        poses = self.named_poses(group)
        if name not in poses:
            raise ValueError("unknown pose '%s' for group '%s' (known: %s)" % (name, group, ", ".join(poses)))
        return self.move_joints(poses[name], speed=speed, planner=planner, group=group, wait=wait, accel=accel,
                                profile=profile)

    def move_pose(self, *pose, speed: Optional[float] = None, linear: bool = False, frame: Optional[str] = None,
                  planner: Optional[str] = None, wait: bool = True, tolerance: float = 0.0005, profile=None):
        """Move the TCP to a pose. profile: see move_joints.

        move_pose(Pose(...)) | move_pose(PoseStamped) | move_pose(x, y, z) (keeps orientation)
        move_pose(x, y, z, roll, pitch, yaw) | move_pose(x, y, z, qx, qy, qz, qw)
        linear=True -> straight line (Pilz LIN); otherwise collision-free free path (OMPL)."""
        target = self._to_pose(pose, frame)
        planner = planner or ("lin" if linear else "ompl")
        if planner in ("ompl", "ptp") and self.seeded_ik:
            # industrial behaviour: IK seeded with the CURRENT joints -> nearest arm configuration
            # (no random elbow / wrist flips), then a joint-space plan to it
            try:
                q = self.ik(target, seed=self.joints())
            except FerroError:
                q = None
            warns = []
            if q is not None:
                q, warns = self._better_ik(target, q)
                return self.move_joints(q, speed=speed, planner=planner, wait=wait, _warns=warns, profile=profile)
            rw = self._reach_warning(target)
            try:                                  # nearest pose that works, as a hint
                sug = self.suggest_pose(target, limit=1, budget_s=1.5)
            except Exception:  # noqa: BLE001
                sug = []
            if sug:
                t_, p_, _q = sug[0]
                rw = rw + ["suggestion: %s -> pose (%.3f, %.3f, %.3f) rpy (%.1f, %.1f, %.1f) deg (robot.suggest_pose)"
                           % ((t_, p_.x, p_.y, p_.z) + tuple(math.degrees(a) for a in p_.rpy))]
            self._warn(rw)
        c = self._pose_constraints(target, tolerance)
        return self._plan_execute(c, speed, planner, self.arm_group, wait, warns=self._reach_warning(target),
                                  pose_goal=target, profile=profile)

    def move_relative(self, dx=0.0, dy=0.0, dz=0.0, droll=0.0, dpitch=0.0, dyaw=0.0, frame: str = "world",
                      linear: bool = True, speed: Optional[float] = None, wait: bool = True, profile=None):
        """Offset the TCP. frame="world" (base axes) or "tool" (TCP axes)."""
        cur = self.tcp_pose()
        if cur is None:
            raise FerroError("TCP pose unknown (no TF)")
        q = (cur.qx, cur.qy, cur.qz, cur.qw)
        dq = quat_from_rpy(droll, dpitch, dyaw)
        if frame in ("tool", "tcp", self.tcp_frame):
            d = quat_rotate(q, (dx, dy, dz))
            qn = quat_mul(q, dq)
        else:
            d = (dx, dy, dz)
            qn = quat_mul(dq, q)
        tgt = Pose(cur.x + d[0], cur.y + d[1], cur.z + d[2], *qn, frame=cur.frame)
        return self.move_pose(tgt, speed=speed, linear=linear, wait=wait, profile=profile)

    def move_path(self, waypoints: Sequence, speed: Optional[float] = None, step: float = 0.005,
                  avoid_collisions: bool = True, min_fraction: float = 0.99, wait: bool = True):
        """Straight-line Cartesian path through waypoints (Pose / tuples, same forms as move_pose)."""
        pts = [self._to_pose(w if isinstance(w, (tuple, list)) else (w,), None) for w in waypoints]
        sp = self._speed(speed)
        req = GetCartesianPath.Request()
        req.header.frame_id = pts[0].frame
        req.group_name = self.arm_group
        req.link_name = self.tcp_frame
        req.waypoints = [p.to_msg() for p in pts]
        req.max_step = step
        req.avoid_collisions = avoid_collisions
        if hasattr(req, "max_velocity_scaling_factor"):
            req.max_velocity_scaling_factor = sp
            req.max_acceleration_scaling_factor = sp
        req.start_state = self._current_robot_state()

        def run(motion):
            if not self._cart.wait_for_service(timeout_sec=5.0):
                return Result(False, "/compute_cartesian_path not available")
            r = self._call(self._cart, req, timeout=15.0)
            if r is None:
                return Result(False, "cartesian path: no reply")
            if r.fraction < min_fraction:
                return Result(False, "cartesian path only %.0f %% feasible" % (100 * r.fraction))
            bad = self._guard_traj(r.solution, True, [])
            if bad:
                return Result(False, "straight-line path refused: " + bad)
            return self._execute(r.solution, motion)
        return self._start(run, wait)

    def execute_joint_trajectory(self, points: Sequence[Sequence[float]], times: Sequence[float],
                                 velocities: Optional[Sequence[Sequence[float]]] = None, wait: bool = True,
                                 group: Optional[str] = None):
        """Send a joint trajectory straight to the arm controller (no planning, no collision check).
        For your own planners / RL policies. times = seconds from start for each point."""
        names = self.group_joints(group)
        jt = JointTrajectory(joint_names=names)
        for i, (p, t) in enumerate(zip(points, times)):
            pt = JointTrajectoryPoint(positions=[float(v) for v in p])
            if velocities is not None:
                pt.velocities = [float(v) for v in velocities[i]]
            pt.time_from_start = _dur(t)
            self._check_limits(dict(zip(names, pt.positions)))
            jt.points.append(pt)
        client = self._grip_jtc if group == self.gripper_group else self._arm_jtc
        return self._start(lambda m: self._follow(client, jt, m), wait)

    def gripper(self, command="open", duration: float = 1.0, wait: bool = True):
        """gripper("open") | gripper("close") | gripper(0.4)  (0 = closed ... 1 = open)."""
        poses = self.named_poses(self.gripper_group)
        if "open" not in poses or "close" not in poses:
            return Result(False, "no gripper in this robot description (launch with ee:=gripper_2f/3f/4f)")
        o, c = poses["open"], poses["close"]
        if isinstance(command, str):
            if command not in ("open", "close"):
                raise ValueError("command must be 'open', 'close' or a number 0..1")
            f = 1.0 if command == "open" else 0.0
        else:
            f = max(0.0, min(1.0, float(command)))
        names = list(o)
        jt = JointTrajectory(joint_names=names)
        jt.points.append(JointTrajectoryPoint(positions=[c.get(n, 0.0) + f * (o[n] - c.get(n, 0.0)) for n in names],
                                              time_from_start=_dur(max(0.1, duration))))
        return self._start(lambda m: self._follow(self._grip_jtc, jt, m), wait)

    def wait(self, timeout: Optional[float] = None) -> bool:
        """Wait until every running motion is finished."""
        end = None if timeout is None else time.time() + timeout
        for m in list(self._motions):
            if m.result(None if end is None else max(0.0, end - time.time())) is None:
                return False
        return True

    # ------------------------------------------------------------------ kinematics
    def ik(self, *pose, frame: Optional[str] = None, seed: Optional[Sequence[float]] = None,
           avoid_collisions: bool = True, timeout: float = 0.2) -> Optional[List[float]]:
        """Joint solution for a TCP pose (None if unreachable)."""
        target = self._to_pose(pose, frame)
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name = self.arm_group, self.tcp_frame
        r.pose_stamped = target.to_stamped()
        r.avoid_collisions = avoid_collisions
        r.timeout = _dur(timeout)
        r.robot_state = self._current_robot_state(seed)
        if not self._ik.wait_for_service(timeout_sec=5.0):
            raise FerroError("/compute_ik not available (move_group running?)")
        res = self._call(self._ik, req, timeout=5.0)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        js = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [js[n] for n in self.group_joints()]

    def fk(self, positions: Sequence[float], link: Optional[str] = None, frame: Optional[str] = None) -> Optional[Pose]:
        req = GetPositionFK.Request()
        req.header.frame_id = frame or self.base_frame
        req.fk_link_names = [link or self.tcp_frame]
        req.robot_state = self._current_robot_state(positions)
        if not self._fk.wait_for_service(timeout_sec=5.0):
            raise FerroError("/compute_fk not available (move_group running?)")
        res = self._call(self._fk, req, timeout=5.0)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS or not res.pose_stamped:
            return None
        return Pose.from_msg(res.pose_stamped[0])

    def check_state(self, positions: Optional[Sequence[float]] = None, group: Optional[str] = None):
        """Collision / limit check of a joint configuration (default: current) against the robot itself,
        the floor and every scene object. Returns (valid, [(link_a, link_b), ...])."""
        req = GetStateValidity.Request()
        req.group_name = group or self.arm_group
        req.robot_state = self._current_robot_state(positions)
        if not self._valid.wait_for_service(timeout_sec=3.0):
            raise FerroError("/check_state_validity not available (move_group running?)")
        res = self._call(self._valid, req, timeout=3.0)
        if res is None:
            raise FerroError("state validity: no reply")
        pairs = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in res.contacts})
        return bool(res.valid), pairs

    # ------------------------------------------------------------------ planning scene
    def add_box(self, name: str, size: Sequence[float], pose, frame: Optional[str] = None) -> Result:
        """add_box("fixture", (0.2, 0.3, 0.1), (0.6, 0, 0.05)) - pose as Pose or (x,y,z[,r,p,y])."""
        return self._add_shape(name, SolidPrimitive.BOX, list(size), pose, frame)

    def add_cylinder(self, name: str, height: float, radius: float, pose, frame: Optional[str] = None) -> Result:
        return self._add_shape(name, SolidPrimitive.CYLINDER, [height, radius], pose, frame)

    def add_sphere(self, name: str, radius: float, pose, frame: Optional[str] = None) -> Result:
        return self._add_shape(name, SolidPrimitive.SPHERE, [radius], pose, frame)

    def add_mesh(self, name: str, file: str, pose=(0.0, 0.0, 0.0), frame: Optional[str] = None, scale: float = 1.0,
                 units: Optional[str] = None, max_triangles: int = 20000) -> Result:
        """CAD model as a collision object: add_mesh("cell", "rob Layout.stp", (1.2, 0, 0, 0, 0, 3.1416)).
        file: STEP / STP / IGES / IGS (needs 'pip install gmsh'), STL, OBJ, PLY, or a FERRO Studio data/cad/*.npz.
        Simplified to max_triangles for fast checking. units: mesh files have none - None = auto (mm when the part
        is > 20 units across) | 'mm' | 'm' | 'inch'. Placed with pose (x, y, z[, roll, pitch, yaw]) in frame."""
        try:
            V, F = mesh_for_scene(file, max_triangles, scale, units)
        except ImportError as e:
            return Result(False, "STEP / IGES import needs gmsh: pip install gmsh (%s)" % e)
        except Exception as e:  # noqa: BLE001
            return Result(False, "CAD file not loaded: %s" % e)
        p = self._to_pose(pose if isinstance(pose, (tuple, list)) else (pose,), frame)
        m = Mesh()
        m.vertices = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in V]
        m.triangles = [MeshTriangle(vertex_indices=[int(i), int(j), int(k)]) for i, j, k in F]
        o = CollisionObject(id=name, operation=CollisionObject.ADD)
        o.header.frame_id = p.frame
        o.meshes.append(m)
        o.mesh_poses.append(p.to_msg())
        sc = PlanningScene(is_diff=True)
        sc.world.collision_objects.append(o)
        res = self._apply_scene(sc)
        if res:
            ext = V.max(0) - V.min(0)
            res.message = "mesh '%s' added: %d triangles, %.2f x %.2f x %.2f m" % (name, len(F), *ext)
        return res

    def suggest_pose(self, *pose, frame: Optional[str] = None, max_tilt: float = 30.0, limit: int = 3,
                     budget_s: float = 4.0):
        """a pose that is not reachable / singular / in collision: the nearest poses that work - tool turned about
        its axis, tilted (5 ... max_tilt deg), then the point moved (20 ... 500 mm). -> [(text, Pose, joints)]"""
        target = self._to_pose(pose, frame)
        g = self.guard()
        T = np.eye(4)
        T[:3, :3] = _R_from_quat(target.qx, target.qy, target.qz, target.qw)
        T[:3, 3] = (target.x, target.y, target.z)
        sh = (0.0, 0.0, 0.163)
        if g is not None:
            try:
                sh = tuple(g._frames([0.0] * len(g.names))[1][1][1])
            except Exception:  # noqa: BLE001
                pass
        out, end, seed = [], time.time() + budget_s, self.joints()
        for text, M in suggestion_poses(T, sh, max_tilt):
            if time.time() > end or len(out) >= limit:
                break
            if text.startswith("moved") and any(o[0].split(" mm ")[-1] == text.split(" mm ")[-1] for o in out):
                continue                                   # one (the nearest) move per direction
            r, pch, y = _rpy_from_R(M[:3, :3])
            cand = Pose.from_rpy(M[0, 3], M[1, 3], M[2, 3], r, pch, y, frame=target.frame)
            try:
                q = self.ik(cand, seed=seed, timeout=0.05)
            except FerroError:
                q = None
            if q is None:
                continue
            if g is not None and g.sigma(q) < g.warn_sigma:
                continue
            out.append((text, cand, q))
        return out

    def remove_object(self, name: str) -> Result:
        o = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        a = AttachedCollisionObject(object=CollisionObject(id=name, operation=CollisionObject.REMOVE))
        sc = PlanningScene(is_diff=True)
        sc.world.collision_objects.append(o)
        if name in self._attached:                       # only detach what is attached (no MoveIt error)
            sc.robot_state.attached_collision_objects.append(a)
            sc.robot_state.is_diff = True
            self._attached.discard(name)
        return self._apply_scene(sc)

    def attach_object(self, name: str, touch_links: Optional[Sequence[str]] = None) -> Result:
        """Attach a world object to the TCP (after grasping) so MoveIt carries it along."""
        a = AttachedCollisionObject(link_name=self.tcp_frame)
        a.object.id, a.object.operation = name, CollisionObject.ADD
        a.touch_links = list(touch_links) if touch_links else self._ee_links()
        sc = PlanningScene(is_diff=True)
        sc.robot_state.attached_collision_objects.append(a)
        sc.robot_state.is_diff = True
        rm = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        sc.world.collision_objects.append(rm)
        r = self._apply_scene(sc)
        if r:
            self._attached.add(name)
        return r

    def detach_object(self, name: str) -> Result:
        a = AttachedCollisionObject(link_name=self.tcp_frame)
        a.object.id, a.object.operation = name, CollisionObject.REMOVE
        sc = PlanningScene(is_diff=True)
        sc.robot_state.attached_collision_objects.append(a)
        sc.robot_state.is_diff = True
        self._attached.discard(name)
        return self._apply_scene(sc)

    # ------------------------------------------------------------------ lifecycle
    def shutdown(self):
        self.stop()
        if self._own:
            self._running = False
            self._spin.join(timeout=2.0)
            try:
                self._exec.shutdown(timeout_sec=1.0)
            except Exception:  # noqa: BLE001
                pass
            self.node.destroy_node()
            if self._inited:
                rclpy.try_shutdown()

    def _spin_loop(self):
        while self._running and rclpy.ok():
            try:
                self._exec.spin_once(timeout_sec=0.05)
            except Exception as e:  # noqa: BLE001 - keep spinning, report once in a while
                if self._running and rclpy.ok():
                    self.log.error("spin: %s" % e, throttle_duration_sec=5.0)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.shutdown()

    # ================================================================== internals
    def _speed(self, speed):
        s = self.default_speed if speed is None or speed <= 0 else float(speed)
        return max(0.01, min(1.0, s))

    def _check_limits(self, target):
        lim = self.joint_limits()
        for n, v in target.items():
            if n in lim and not (lim[n]["lower"] - 1e-6 <= v <= lim[n]["upper"] + 1e-6):
                raise ValueError("%s = %.4f rad outside limits [%.4f, %.4f]" % (n, v, lim[n]["lower"], lim[n]["upper"]))

    def _to_pose(self, args, frame) -> Pose:
        if len(args) == 1 and isinstance(args[0], (tuple, list)):
            args = tuple(args[0])
        if len(args) == 1:
            a = args[0]
            if isinstance(a, Pose):
                p = Pose(**{k: getattr(a, k) for k in ("x", "y", "z", "qx", "qy", "qz", "qw", "frame")})
            elif isinstance(a, (PoseStamped, PoseMsg)):
                p = Pose.from_msg(a, frame or self.base_frame)
            elif isinstance(a, dict):
                d = dict(a)
                if "roll" in d or "pitch" in d or "yaw" in d:
                    p = Pose.from_rpy(d["x"], d["y"], d["z"], d.get("roll", 0), d.get("pitch", 0), d.get("yaw", 0),
                                      d.get("frame", frame or self.base_frame))
                else:
                    p = Pose(d["x"], d["y"], d["z"], d.get("qx", 0), d.get("qy", 0), d.get("qz", 0), d.get("qw", 1),
                             d.get("frame", frame or self.base_frame))
            else:
                raise TypeError("unsupported pose type %r" % type(a))
        elif len(args) == 3:
            cur = self.tcp_pose(frame or self.base_frame)
            if cur is None:
                raise FerroError("TCP orientation unknown (no TF) - give a full pose")
            p = Pose(args[0], args[1], args[2], cur.qx, cur.qy, cur.qz, cur.qw, frame or self.base_frame)
        elif len(args) == 6:
            p = Pose.from_rpy(*args, frame=frame or self.base_frame)
        elif len(args) == 7:
            p = Pose(*args, frame=frame or self.base_frame)
        else:
            raise TypeError("pose must be Pose, PoseStamped, dict, (x,y,z), (x,y,z,r,p,y) or (x,y,z,qx,qy,qz,qw)")
        if frame and not p.frame:
            p.frame = frame
        p.frame = p.frame or self.base_frame
        return p

    def _pose_constraints(self, p: Pose, tol: float) -> Constraints:
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = p.frame
        pc.link_name = self.tcp_frame
        box = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[max(tol, 1e-5)])
        pc.constraint_region.primitives.append(box)
        bp = PoseMsg()
        bp.position = p.to_msg().position
        bp.orientation.w = 1.0
        pc.constraint_region.primitive_poses.append(bp)
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = p.frame
        oc.link_name = self.tcp_frame
        oc.orientation = p.to_msg().orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = max(tol * 2, 1e-3)
        oc.weight = 1.0
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        return c

    def _current_robot_state(self, positions=None) -> MoveItRobotState:
        rs = MoveItRobotState()
        with self._lock:
            names = list(self._js)
            pos = [self._js[n][0] for n in names]
        if positions is not None:
            override = dict(zip(self.group_joints(), positions))
            pos = [override.get(n, v) for n, v in zip(names, pos)]
            for n, v in override.items():
                if n not in names:
                    names.append(n)
                    pos.append(v)
        rs.joint_state.name, rs.joint_state.position = names, [float(v) for v in pos]
        rs.is_diff = False
        return rs

    def _ee_links(self):
        if self._urdf is None:
            return [self.tcp_frame]
        return [lk.get("name") for lk in self._urdf.findall("link")
                if lk.get("name").startswith(("ee_", "tcp", "tool0", "flange", "wrist_3", "camera"))]

    def _add_shape(self, name, typ, dims, pose, frame):
        p = self._to_pose(pose if isinstance(pose, (tuple, list)) else (pose,), frame)
        o = CollisionObject(id=name, operation=CollisionObject.ADD)
        o.header.frame_id = p.frame
        o.primitives.append(SolidPrimitive(type=typ, dimensions=[float(d) for d in dims]))
        o.primitive_poses.append(p.to_msg())
        sc = PlanningScene(is_diff=True)
        sc.world.collision_objects.append(o)
        return self._apply_scene(sc)

    def _apply_scene(self, sc) -> Result:
        if not self._scene.wait_for_service(timeout_sec=5.0):
            return Result(False, "/apply_planning_scene not available (move_group running?)")
        r = self._call(self._scene, ApplyPlanningScene.Request(scene=sc), timeout=5.0)
        if r and r.success:
            self._scene_ver += 1                 # a running motion checks its remaining path again
        return Result(bool(r and r.success), "scene updated" if r and r.success else "scene update failed")

    def _call(self, client, req, timeout=10.0):
        fut = client.call_async(req)
        end = time.time() + timeout
        while not fut.done():
            if time.time() > end:
                client.remove_pending_request(fut)
                return None
            time.sleep(0.002)
        return fut.result()

    def _wait_future(self, fut, timeout):
        end = None if timeout is None else time.time() + timeout
        while not fut.done():
            if end is not None and time.time() > end:
                return None
            time.sleep(0.002)
        return fut.result()

    def _start(self, runner, wait):
        if not self.ready:
            msg = "robot not enabled - call enable() first"
            if wait:
                return Result(False, msg)
            return Motion(self, lambda m: Result(False, msg))
        m = Motion(self, runner)
        self._motions.add(m)
        if wait:
            res = m.result()
            self.last_message = res.message if res else ""
            return res
        return m

    def _motion_finished(self, m):
        res = m._result
        if res is not None:
            self.last_message = res.message
        self._motions.discard(m)

    def _plan_execute(self, constraints, speed, planner, group, wait, warns=None, joint_goal=None, pose_goal=None,
                      accel=None, profile=None):
        pipeline, planner_id = self.PLANNERS.get(planner, (None, None))
        if pipeline is None:
            raise ValueError("planner must be one of %s" % ", ".join(self.PLANNERS))
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = group
        r.pipeline_id, r.planner_id = pipeline, planner_id
        r.num_planning_attempts = 5 if pipeline == "ompl" else 1      # several solutions: MoveIt keeps the shortest
        r.allowed_planning_time = self.planning_time
        sp = self._speed(speed)
        r.max_velocity_scaling_factor = sp
        r.max_acceleration_scaling_factor = (max(0.01, min(1.0, float(accel))) if accel and accel > 0 else sp)
        r.goal_constraints.append(constraints)
        r.start_state.is_diff = True
        goal.planning_options.plan_only = False
        goal.planning_options.replan = pipeline == "ompl"
        goal.planning_options.replan_attempts = 2
        guarded = self.guard_enabled and group == self.arm_group and self.guard() is not None
        prof = parse_profile(profile if profile is not None else self.default_profile, self.profiles) \
            if group == self.arm_group else None
        if guarded or prof:                  # plan first, check / re-time the trajectory, then execute
            goal.planning_options.plan_only = True
            goal.planning_options.replan = False
        warns = list(warns or [])

        def run(motion):
            if guarded or prof:
                return self._guarded_run(goal, motion, planner, speed, warns, joint_goal, pose_goal, prof=prof,
                                         accel=accel)
            if not self._move.wait_for_server(timeout_sec=10.0):
                return Result(False, "/move_action not available (move_group running?)")
            gh = self._wait_future(self._move.send_goal_async(goal), 10.0)
            if gh is None or not gh.accepted:
                return Result(False, "MoveGroup goal rejected")
            motion._goal_handles.append(gh)
            res = self._wait_future(gh.get_result_async(), None)
            if res is None:
                return Result(False, "no result")
            out = res.result
            code = out.error_code.val
            jt = out.planned_trajectory.joint_trajectory
            dur = jt.points[-1].time_from_start if jt.points else None
            return Result(code == MoveItErrorCodes.SUCCESS, _ERR.get(code, str(code)), code,
                          dur.sec + dur.nanosec * 1e-9 if dur else 0.0, out.planning_time, out.planned_trajectory)
        return self._start(run, wait)

    # ------------------------------------------------------------------ motion guard
    def guard(self):
        """The singularity / range guard (None until the robot description is known)."""
        if self._guard is None and self._urdf is not None and self.guard_enabled:
            for base in (self.base_frame, "base_link"):
                try:
                    self._guard = Guard(self._urdf, base, self.tcp_frame, self.group_joints(), self.joint_limits())
                    break
                except Exception:  # noqa: BLE001
                    continue
        return self._guard

    def check_trajectory(self, positions_list, cartesian=False):
        """Check a list of joint vectors (rad, group order): range + singularity. Returns the report dict."""
        g = self.guard()
        if g is None:
            raise FerroError("no robot description yet")
        return g.check_path(self.group_joints(), positions_list, cartesian=cartesian)

    def _warn(self, warns):
        for w in warns or []:
            self.log.warn("GUARD: " + w)
            self._warn_pub.publish(String(data=w))

    def _with_warns(self, res, warns):
        if res is not None and warns:
            res.message = "%s | WARNING: %s" % (res.message, " | ".join(warns))
        return res

    def _reach_warning(self, target):
        g = self.guard()
        if g is None:
            return []
        try:
            T0, axes = g._frames([0.0] * len(g.names))
            sh = axes[1][1]                                      # J2 (shoulder) position
            d = math.dist((target.x, target.y, target.z), tuple(sh))
            reach = math.dist(tuple(sh), tuple(T0[:3, 3]))       # zero pose = arm stretched = max reach
            if d > reach:
                return ["pose (%.3f, %.3f, %.3f) is %.0f mm from the shoulder - OUT OF REACH (max %.0f mm)"
                        % (target.x, target.y, target.z, 1000 * d, 1000 * reach)]
        except Exception:  # noqa: BLE001
            pass
        return ["no joint solution for pose (%.3f, %.3f, %.3f) rpy (%.1f, %.1f, %.1f) deg - out of reach, "
                "outside the joint range or in collision" % ((target.x, target.y, target.z) +
                                                              tuple(math.degrees(a) for a in target.rpy))]

    def _better_ik(self, target, q):
        """If the IK solution is near a singularity, look for another solution of the SAME pose that is not."""
        g = self.guard()
        if g is None:
            return q, []
        s0 = g.sigma(q)
        if s0 >= g.warn_sigma:
            return q, []
        best, sb = q, s0
        cur = self.joints()
        for d5 in (0.35, -0.35, 0.8, -0.8):                    # nudge the wrist seed to the other side
            seed = list(cur)
            seed[4] += d5
            try:
                qq = self.ik(target, seed=seed)
            except FerroError:
                qq = None
            if qq is not None and g.sigma(qq) > sb:
                best, sb = qq, g.sigma(qq)
        if sb >= g.warn_sigma:
            return best, ["IK solution was near a singularity (%s) - corrected to another arm configuration "
                          "for the same pose" % ", ".join(g.kind(q))]
        return best, []

    def _guard_traj(self, robot_traj, cartesian, warns):
        """Check a planned RobotTrajectory. Returns '' if it may run, else the reason. Adds warnings."""
        g = self.guard()
        jt = robot_traj.joint_trajectory
        if g is None or not jt.points:
            return ""
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in jt.points]
        rep = g.check_path(list(jt.joint_names), [list(p.positions) for p in jt.points], times, cartesian)
        warns += rep["warnings"]
        self._warn(rep["warnings"])
        return "" if rep["ok"] else "; ".join(rep["warnings"])

    def _retimed(self, robot_traj, prof, speed, accel):
        """same path, new timing: the motion profile along the planned joint path"""
        jt = robot_traj.joint_trajectory
        if len(jt.points) < 2:
            return robot_traj
        lim = self.joint_limits()
        vmax = [lim.get(n, {}).get("velocity", float("nan")) for n in jt.joint_names]
        vmax = None if any(not (v == v and v > 0) for v in vmax) else vmax
        t, q, qd, qdd = retime([list(p.positions) for p in jt.points], prof, self._speed(speed),
                               accel if accel and accel > 0 else None, vmax=vmax, dt=0.02)
        new = JointTrajectory(joint_names=list(jt.joint_names))
        new.header = jt.header
        for i in range(len(t)):
            new.points.append(JointTrajectoryPoint(positions=[float(x) for x in q[i]],
                                                   velocities=[float(x) for x in qd[i]],
                                                   accelerations=[float(x) for x in qdd[i]],
                                                   time_from_start=_dur(t[i])))
        robot_traj.joint_trajectory = new
        return robot_traj

    def _guarded_run(self, goal, motion, planner, speed, warns, joint_goal, pose_goal, prof=None, accel=None):
        """plan -> check range + singularities -> correct (straight line -> joint move) -> execute."""
        def plan(g):
            if not self._move.wait_for_server(timeout_sec=10.0):
                return None, Result(False, "/move_action not available (move_group running?)")
            gh = self._wait_future(self._move.send_goal_async(g), 10.0)
            if gh is None or not gh.accepted:
                return None, Result(False, "MoveGroup goal rejected")
            motion._goal_handles.append(gh)
            res = self._wait_future(gh.get_result_async(), None)
            if res is None:
                return None, Result(False, "no result")
            out = res.result
            code = out.error_code.val
            if code != MoveItErrorCodes.SUCCESS:
                return None, Result(False, _ERR.get(code, str(code)), code, 0.0, out.planning_time)
            return out, None

        cartesian = planner in ("lin", "circ")
        out, err = plan(goal)
        reason = ""
        if out is not None:
            reason = self._guard_traj(out.planned_trajectory, cartesian, warns)
        if (err is not None or reason) and cartesian and self.linear_fallback:
            # correction: the straight line is impossible -> same goal as a collision-free joint move
            q = joint_goal
            if q is None and pose_goal is not None:
                try:
                    q = self.ik(pose_goal, seed=self.joints())
                except FerroError:
                    q = None
                if q is not None:
                    q, w = self._better_ik(pose_goal, q)
                    warns += w
            if q is not None:
                why = reason or (err.message if err else "")
                w = "straight line not possible (%s) -> CORRECTED to a collision-free joint move (OMPL)" % why
                warns.append(w)
                self._warn([w])
                g2 = MoveGroup.Goal()
                g2.request = goal.request
                g2.request.pipeline_id, g2.request.planner_id = self.PLANNERS["ompl"]
                g2.request.num_planning_attempts = 3
                c = Constraints()
                for n, v in zip(self.group_joints(), q):
                    c.joint_constraints.append(JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-4,
                                                               tolerance_below=1e-4, weight=1.0))
                g2.request.goal_constraints = [c]
                g2.planning_options = goal.planning_options
                out, err = plan(g2)
                reason = self._guard_traj(out.planned_trajectory, False, warns) if out is not None else ""
        if err is not None:
            return self._with_warns(err, warns)
        if reason:
            return self._with_warns(Result(False, "trajectory refused by guard: " + reason), warns)
        if getattr(motion, "_cancelled", False):
            return self._with_warns(Result(False, "motion cancelled"), warns)
        if prof:                                   # MoveIt planned the path, the motion profile times it
            out.planned_trajectory = self._retimed(out.planned_trajectory, prof, speed, accel)
        if not cartesian:
            out.planned_trajectory = self._cap_tcp(out.planned_trajectory, warns)
        res = self._execute(out.planned_trajectory, motion, replan=True)
        tries = 0
        while res is not None and str(res.message).startswith("REPLAN:") and tries < 3:
            tries += 1                             # an object came into the path: stopped - plan again
            why = res.message[7:].strip()
            w = "object in the path (%s) - stopped, re-planning to the same target" % why
            warns.append(w)
            self._warn([w])
            jt = out.planned_trajectory.joint_trajectory
            last = dict(zip(jt.joint_names, jt.points[-1].positions))
            g3 = MoveGroup.Goal()
            g3.request = copy.deepcopy(goal.request)
            g3.request.pipeline_id, g3.request.planner_id = self.PLANNERS["ompl"]
            g3.request.num_planning_attempts = 5
            c = Constraints()
            for n in self.group_joints():
                c.joint_constraints.append(JointConstraint(joint_name=n, position=float(last[n]), tolerance_above=1e-4,
                                                           tolerance_below=1e-4, weight=1.0))
            g3.request.goal_constraints = [c]
            g3.request.start_state = MoveItRobotState(is_diff=True)
            g3.planning_options = copy.deepcopy(goal.planning_options)
            g3.planning_options.plan_only = True
            g3.planning_options.replan = False
            end = time.time() + self.replan_wait_s
            out3 = None
            while out3 is None and time.time() < end and not getattr(motion, "_cancelled", False):
                out3, _err3 = plan(g3)
                if out3 is None:
                    time.sleep(1.0)
            if out3 is None:
                return self._with_warns(Result(False, "path blocked (%s) - no collision-free way around (waited %.0f s)"
                                               % (why, self.replan_wait_s)), warns)
            reason = self._guard_traj(out3.planned_trajectory, False, warns)
            if reason:
                return self._with_warns(Result(False, "trajectory refused by guard: " + reason), warns)
            if prof:
                out3.planned_trajectory = self._retimed(out3.planned_trajectory, prof, speed, accel)
            out3.planned_trajectory = self._cap_tcp(out3.planned_trajectory, warns)
            out = out3
            res = self._execute(out.planned_trajectory, motion, replan=True)
        if res is not None and str(res.message).startswith("REPLAN:"):
            res = Result(False, "path blocked again and again (%s) - stopped" % res.message[7:].strip())
        res.planning_time = out.planning_time
        return self._with_warns(res, warns)

    def _cap_tcp(self, robot_traj, warns):
        """a planned detour (the joint path leaves the straight joint line): stretch the time so the TCP stays
        <= free_tcp_speed"""
        g = self.guard()
        jt = robot_traj.joint_trajectory
        if g is None or len(jt.points) < 3 or self.free_tcp_speed <= 0:
            return robot_traj
        try:
            idx = [list(jt.joint_names).index(n) for n in g.names]
        except ValueError:
            return robot_traj
        pts = [[p.positions[i] for i in idx] for p in jt.points]
        if not is_detour(pts):
            return robot_traj
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in jt.points]
        k = tcp_time_scale(g.fk, pts, times, self.free_tcp_speed)
        if k <= 1.0:
            return robot_traj
        for p, t in zip(jt.points, times):
            p.time_from_start = _dur(t * k)
            p.velocities = [v / k for v in p.velocities]
            p.accelerations = [a / (k * k) for a in p.accelerations]
        w = "planned detour slowed down %.1fx (TCP <= %.0f mm/s)" % (k, 1000 * self.free_tcp_speed)
        warns.append(w)
        self.log.info(w)
        return robot_traj

    def _path_blocked(self, robot_traj, elapsed):
        """'' or the collision of the first blocked point of the rest of the trajectory (scene changed)"""
        jt = robot_traj.joint_trajectory
        names = self.group_joints()
        try:
            idx = [list(jt.joint_names).index(n) for n in names]
        except ValueError:
            return ""
        rest = [p for p in jt.points if p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 >= elapsed]
        step = max(1, len(rest) // 25)
        for p in rest[::step] + rest[-1:]:
            try:
                ok, pairs = self.check_state([p.positions[i] for i in idx])
            except FerroError:
                return ""
            if not ok:
                return ", ".join("%s <-> %s" % pr for pr in pairs[:2]) or "collision"
        return ""

    def _execute(self, robot_traj, motion, replan=False):
        if not self._exe.wait_for_server(timeout_sec=10.0):
            return Result(False, "/execute_trajectory not available")
        g = ExecuteTrajectory.Goal(trajectory=robot_traj)
        gh = self._wait_future(self._exe.send_goal_async(g), 10.0)
        if gh is None or not gh.accepted:
            return Result(False, "execution rejected")
        motion._goal_handles.append(gh)
        fut = gh.get_result_async()
        ver, t0 = self._scene_ver, time.time()
        while not fut.done():                      # scene changed while moving: is the rest still free?
            time.sleep(0.05)
            if replan and self.auto_replan and self._scene_ver != ver and not fut.done():
                ver = self._scene_ver
                why = self._path_blocked(robot_traj, time.time() - t0)
                if why:
                    gh.cancel_goal_async()         # the controller holds the current position
                    self._wait_future(fut, 3.0)
                    return Result(False, "REPLAN: " + why)
        res = fut.result().result
        jt = robot_traj.joint_trajectory
        dur = jt.points[-1].time_from_start if jt.points else None
        code = res.error_code.val
        return Result(code == MoveItErrorCodes.SUCCESS, _ERR.get(code, str(code)), code,
                      dur.sec + dur.nanosec * 1e-9 if dur else 0.0, 0.0, robot_traj)

    def _follow(self, client, jt, motion):
        if not client.wait_for_server(timeout_sec=5.0):
            return Result(False, "%s not available" % client._action_name)
        gh = self._wait_future(client.send_goal_async(FollowJointTrajectory.Goal(trajectory=jt)), 10.0)
        if gh is None or not gh.accepted:
            return Result(False, "trajectory rejected by controller")
        motion._goal_handles.append(gh)
        res = self._wait_future(gh.get_result_async(), None).result
        last = jt.points[-1].time_from_start
        ok = res.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        return Result(ok, "SUCCESS" if ok else (res.error_string or "error %d" % res.error_code), int(res.error_code),
                      last.sec + last.nanosec * 1e-9)


def _R_from_quat(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _rpy_from_R(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-6:
        return math.atan2(R[2, 1], R[2, 2]), p, math.atan2(R[1, 0], R[0, 0])
    return math.atan2(-R[1, 2], R[1, 1]), p, 0.0


def _dur(t: float) -> DurationMsg:
    t = max(0.0, float(t))
    return DurationMsg(sec=int(t), nanosec=int((t - int(t)) * 1e9))
