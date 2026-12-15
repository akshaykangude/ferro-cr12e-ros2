#!/usr/bin/env python3
"""
ferro_web - operator / monitoring web page for the FERRO arm (runs on the NUC next to the robot).

Open  http://<NUC-IP>:8090  in any browser on the plant network (PC, tablet, phone). No software on the client.

It talks ONLY to the public FERRO interfaces (nothing else is visible to the browser):
  /ferro/state                 ferro_msgs/RobotState   (joints)         from ferro_api
  /joint_states                sensor_msgs/JointState  (fallback)
  /ferro_driver/drive_states   ferro_msgs/DriveStates  (drive health)   from ferro_driver/can_bridge
  /ferro/warnings              std_msgs/String
  /ferro/move_joints, /ferro/move_named, /ferro/{enable,disable,fault_reset,stop,estop}

Parameters:
  port 8090 | host 0.0.0.0 | rate 20.0 (Hz to the browser)
  operator_pin "1234"  (CHANGE IT)  | viewer_pin "" (empty = anyone on the network may watch)
  allow_control true   (false = monitor-only page: no jog / teach / run)
  max_speed 0.25 (cap of every motion from the web) | max_jog_deg 10.0 | home_pose "ready"
  data_dir ~/.ferro_web (programs + event log) | title "FERRO Cobot"
  ros_commands true (accept JSON commands on /ferro_web/command, see INTERFACE.md)
"""
import json
import math
import os
import threading
import time
from collections import deque

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

try:
    from ferro_msgs.msg import DriveStates, RobotState
    from ferro_msgs.srv import MoveJoints, MoveNamed, MovePose
except ImportError:                      # page still works as a monitor of /joint_states
    DriveStates = RobotState = MoveJoints = MoveNamed = MovePose = None
try:
    from ferro_msgs.srv import SetGripper
except ImportError:
    SetGripper = None

from .core import Core, TRIGGERS
from .urdf_model import UrdfModel
from .server import serve

STALE = 1.0      # s without data -> link shown as lost


class RosLink:
    def __init__(self, node):
        self.n = node
        self.cg = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.rs = self.js = self.ds = None
        self.t_rs = self.t_js = self.t_ds = 0.0
        self.warn = deque(maxlen=50)
        if RobotState:
            node.create_subscription(RobotState, "/ferro/state", self._rs, 10, callback_group=self.cg)
            node.create_subscription(DriveStates, "/ferro_driver/drive_states", self._ds, 10, callback_group=self.cg)
        node.create_subscription(JointState, "/joint_states", self._js, 10, callback_group=self.cg)
        # communication rates (messages / s): CAN feedback from the real driver, robot state, drives
        self.stamps = {k: deque(maxlen=600) for k in ("can_feedback", "joint_states", "ferro_state", "drive_states")}
        node.create_subscription(JointState, "/ferro_hw/joint_states",
                                 lambda m: self.stamps["can_feedback"].append(time.time()),
                                 qos_profile_sensor_data, callback_group=self.cg)
        node.create_subscription(String, "/ferro/warnings", lambda m: self.warn.append(m.data), 50,
                                 callback_group=self.cg)
        # 3D view: URDF from robot_state_publisher (latched), link poses computed here on the NUC
        self.model, self.mesh_cache = None, {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, "/robot_description", self._urdf, latched, callback_group=self.cg)
        self.trig = {t: node.create_client(Trigger, "/ferro/" + t, callback_group=self.cg) for t in TRIGGERS}
        self.mj = node.create_client(MoveJoints, "/ferro/move_joints", callback_group=self.cg) if MoveJoints else None
        self.mn = node.create_client(MoveNamed, "/ferro/move_named", callback_group=self.cg) if MoveNamed else None
        self.mp = node.create_client(MovePose, "/ferro/move_pose", callback_group=self.cg) if MovePose else None
        self.gr = node.create_client(SetGripper, "/ferro/gripper", callback_group=self.cg) if SetGripper else None

    def _urdf(self, m):
        def pkg_dir(name):
            try:
                from ament_index_python.packages import get_package_share_directory
                return get_package_share_directory(name)
            except Exception:       # noqa: BLE001
                return None
        try:
            model = UrdfModel(m.data, pkg_dir)
            self.model, self.mesh_cache = model, {}
            self.n.get_logger().info("3D view: %d link meshes from /robot_description" % len(model.meshes))
        except Exception as e:      # noqa: BLE001
            self.n.get_logger().warn("3D view: cannot read /robot_description: %s" % e)

    def model_info(self):
        return self.model.info() if self.model else []

    def mesh_bytes(self, i):
        if not self.model or not 0 <= i < len(self.model.meshes):
            return None
        if i not in self.mesh_cache:
            with open(self.model.meshes[i]["file"], "rb") as f:
                self.mesh_cache[i] = f.read()
        return self.mesh_cache[i]

    def rates(self):
        now = time.time()
        return {k: round(sum(1 for t in list(d) if t > now - 2.0) / 2.0, 1) for k, d in self.stamps.items()}

    def _rs(self, m):
        self.stamps["ferro_state"].append(time.time())
        with self.lock:
            self.rs, self.t_rs = m, time.time()

    def _js(self, m):
        self.stamps["joint_states"].append(time.time())
        with self.lock:
            self.js, self.t_js = m, time.time()

    def _ds(self, m):
        self.stamps["drive_states"].append(time.time())
        with self.lock:
            self.ds, self.t_ds = m, time.time()

    # ------------------------------------------------------------------ data out (user data only)
    def snapshot(self):
        now = time.time()
        with self.lock:
            rs, js, ds = self.rs, self.js, self.ds
            t_rs, t_js, t_ds = self.t_rs, self.t_js, self.t_ds
            warnings = list(self.warn)
            self.warn.clear()
        out = {"names": [], "position": [], "velocity": [], "stamp": now, "mode": "unknown", "ready": False,
               "moving": False, "message": "", "drives": [], "warnings": warnings, "loop_hz": None}
        if rs is not None and now - t_rs < STALE:
            n = list(rs.joint_names)
            out.update(names=n, position=list(rs.position)[:len(n)], velocity=list(rs.velocity)[:len(n)],
                       effort=list(rs.effort)[:len(n)],
                       stamp=t_rs, mode=rs.mode, ready=rs.ready, moving=rs.moving, message=rs.message)
            p, o = rs.tcp_pose.position, rs.tcp_pose.orientation
            if o.x or o.y or o.z or o.w:
                out["tcp"] = {"xyz": [p.x, p.y, p.z], "quat": [o.x, o.y, o.z, o.w],
                              "base_frame": rs.base_frame, "tcp_frame": rs.tcp_frame}
        elif js is not None and now - t_js < STALE:
            idx = [i for i, nm in enumerate(js.name) if nm.startswith("joint_")]
            out.update(names=[js.name[i] for i in idx], position=[js.position[i] for i in idx],
                       velocity=[js.velocity[i] if i < len(js.velocity) else 0.0 for i in idx],
                       effort=[js.effort[i] if i < len(js.effort) else float("nan") for i in idx], stamp=t_js)
        if self.model and out["names"]:
            try:
                out["model"] = self.model.poses(dict(zip(out["names"], out["position"])))
            except Exception:       # noqa: BLE001
                out["model"] = None
        if ds is not None and now - t_ds < STALE:
            out["loop_hz"] = ds.loop_hz
            if not out["message"]:
                out["message"] = ds.message
            out["drives"] = [{"joint": d.joint, "online": d.online, "enabled": d.enabled, "fault": d.fault,
                              "state": d.state, "error_code": d.error_code, "error_text": d.error_text,
                              "temperature": d.temperature, "torque": d.torque, "current": d.current}
                             for d in ds.drives]
        out["rates"] = self.rates()
        ready = {t: c.service_is_ready() for t, c in self.trig.items()}
        ready["move_joints"] = bool(self.mj and self.mj.service_is_ready())
        ready["move_named"] = bool(self.mn and self.mn.service_is_ready())
        ready["move_pose"] = bool(self.mp and self.mp.service_is_ready())
        out["links"] = {
            "api": {"ok": rs is not None and now - t_rs < STALE, "age": round(now - t_rs, 2) if t_rs else None},
            "driver": {"ok": ds is not None and now - t_ds < STALE, "age": round(now - t_ds, 2) if t_ds else None},
            "joint_states": {"ok": js is not None and now - t_js < STALE, "age": round(now - t_js, 2) if t_js else None},
            "services": ready,
        }
        return out

    # ------------------------------------------------------------------ commands
    def _call(self, cli, req, timeout):
        if cli is None or not cli.wait_for_service(timeout_sec=0.5):
            return None, "service not available (is ferro_api running?)"
        ev = threading.Event()
        fut = cli.call_async(req)
        fut.add_done_callback(lambda f: ev.set())
        if not ev.wait(timeout):
            return None, "no reply within %.0f s" % timeout
        r = fut.result()
        return (r, "") if r is not None else (None, "call failed")

    def trigger(self, name):
        r, err = self._call(self.trig[name], Trigger.Request(), 15.0)
        return (r.success, r.message) if r else (False, err)

    @staticmethod
    def _prof(req, profile):
        """motion profile (name or JSON) - older ferro_msgs without the field: MoveIt timing"""
        if profile:
            try:
                req.profile = str(profile)
            except (AttributeError, TypeError):
                pass

    def move_joints(self, rad, speed, relative, planner, accel=0.0, profile=None):
        req = MoveJoints.Request()
        req.positions = [float(x) for x in rad]
        req.speed, req.relative, req.planner = float(speed), bool(relative), planner
        try:
            req.accel = float(accel or 0.0)
        except (AttributeError, TypeError):
            pass
        self._prof(req, profile)
        r, err = self._call(self.mj, req, 180.0)
        return (r.success, r.message) if r else (False, err)

    def move_pose(self, xyz, quat, relative, tool_frame, linear, speed, profile=None):
        """xyz m, quat [x y z w]; relative=True: offset in the base frame or (tool_frame) the TCP frame."""
        req = MovePose.Request()
        t = req.target
        t.header.frame_id = "tcp" if tool_frame else ""
        t.pose.position.x, t.pose.position.y, t.pose.position.z = (float(v) for v in xyz)
        (t.pose.orientation.x, t.pose.orientation.y, t.pose.orientation.z,
         t.pose.orientation.w) = (float(v) for v in quat)
        req.speed, req.linear, req.relative = float(speed), bool(linear), bool(relative)
        self._prof(req, profile)
        r, err = self._call(self.mp, req, 180.0)
        return (r.success, r.message) if r else (False, err)

    def gripper(self, action):
        """grip steps of a program: action close | open (ferro_api /ferro/gripper)"""
        if self.gr is None:
            return False, "gripper service not available"
        req = SetGripper.Request()
        req.command, req.position, req.duration = action, 0.0, 0.0
        r, err = self._call(self.gr, req, 15.0)
        return (r.success, r.message) if r else (False, err)

    def move_named(self, name, speed, accel=0.0, profile=None):
        req = MoveNamed.Request()
        req.name, req.group, req.speed = name, "", float(speed)
        try:
            req.accel = float(accel or 0.0)
        except (AttributeError, TypeError):
            pass
        self._prof(req, profile)
        r, err = self._call(self.mn, req, 180.0)
        return (r.success, r.message) if r else (False, err)


class RosInterface:
    """Plain ROS 2 interface of the operator station (see INTERFACE.md).

    publishes  /ferro_web/joint_states  sensor_msgs/JointState      rad, rad/s          (rate Hz)
               /ferro_web/joints_deg    std_msgs/Float64MultiArray  [pos 6 deg, vel 6 deg/s, acc 6 deg/s^2]
               /ferro_web/status        std_msgs/String (JSON)      robot / drives / program  (5 Hz)
               /ferro_web/events        std_msgs/String (JSON)      one message per fault / warning
               /ferro_web/result        std_msgs/String (JSON)      reply to every command
    subscribes /ferro_web/command       std_msgs/String (JSON)      {"cmd": ..., "id": ...}
    """

    def __init__(self, node, core, rate, accept_commands):
        self.n, self.core = node, core
        self.p_js = node.create_publisher(JointState, "/ferro_web/joint_states", 10)
        self.p_deg = node.create_publisher(Float64MultiArray, "/ferro_web/joints_deg", 10)
        self.p_st = node.create_publisher(String, "/ferro_web/status", 10)
        self.p_ev = node.create_publisher(String, "/ferro_web/events", 50)
        self.p_res = node.create_publisher(String, "/ferro_web/result", 50)
        core.on_event = lambda e: self.p_ev.publish(String(data=json.dumps(e)))
        if accept_commands:
            node.create_subscription(String, "/ferro_web/command", self._cmd, 20,
                                     callback_group=ReentrantCallbackGroup())
        node.create_timer(1.0 / max(1.0, rate), self._tick)
        self.k = 0

    def _tick(self):
        st = self.core.state()
        if st["pos"] and None not in st["pos"]:
            js = JointState()
            js.header.stamp = self.n.get_clock().now().to_msg()
            js.name = ["joint_%s" % j[1:] for j in st["joints"]]
            js.position = [math.radians(x) for x in st["pos"]]
            js.velocity = [math.radians(x or 0.0) for x in st["vel"]]
            self.p_js.publish(js)
            m = Float64MultiArray()
            n = len(st["pos"])
            m.layout.dim = [MultiArrayDimension(label="pos_vel_acc", size=3, stride=3 * n),
                            MultiArrayDimension(label="joint", size=n, stride=n)]
            m.data = [float(x or 0.0) for x in st["pos"] + st["vel"] + st["acc"]]
            self.p_deg.publish(m)
        self.k += 1
        if self.k % 4 == 0:
            keep = ("t", "mode", "ready", "moving", "enabled", "fault", "message", "joints", "drives",
                    "loop_hz", "run", "selected", "errors_24h", "last_cmd", "coll",
            "profiles")
            links = {k: v["ok"] for k, v in st["links"].items() if isinstance(v, dict) and "ok" in v}
            self.p_st.publish(String(data=json.dumps(dict({k: st[k] for k in keep}, links=links), default=str)))

    def _cmd(self, msg):
        def work():
            try:
                c = json.loads(msg.data)
                ok, text, data = self.core.command(c)
            except Exception as e:      # noqa: BLE001
                c, ok, text, data = {}, False, str(e), None
            self.p_res.publish(String(data=json.dumps({"id": c.get("id"), "cmd": c.get("cmd"), "ok": bool(ok),
                                                       "msg": text, "data": data}, default=str)))
        threading.Thread(target=work, daemon=True).start()     # motions block: never block the executor


def _seed_demo_programs(core, log):
    """On first run, copy the bundled demo programs into the data dir so the web page shows them."""
    import glob
    import shutil
    try:
        from ament_index_python.packages import get_package_share_directory
        demo = os.path.join(get_package_share_directory("ferro_web"), "demo")
    except Exception:       # noqa: BLE001  (running from source tree)
        demo = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "demo")
    if not os.path.isdir(demo):
        return
    n = 0
    for f in glob.glob(os.path.join(demo, "*.json")):
        dst = os.path.join(core.prog_dir, os.path.basename(f))
        if not os.path.exists(dst):
            try:
                shutil.copy(f, dst)
                n += 1
            except OSError:
                pass
    if n:
        log.info("seeded %d demo program(s) into %s" % (n, core.prog_dir))


def web_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        d = os.path.join(get_package_share_directory("ferro_web"), "web")
        if os.path.isdir(d):
            return d
    except Exception:       # noqa: BLE001  (not installed: run from the source tree)
        pass
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "web")


def main():
    rclpy.init()
    node = Node("ferro_web")
    P = {"port": 8090, "host": "0.0.0.0", "rate": 20.0, "operator_pin": "1234", "viewer_pin": "", "developer_pin": "",
         "allow_control": True, "max_speed": 0.25, "max_jog_deg": 10.0, "home_pose": "ready",
         "data_dir": "~/.ferro_web", "title": "FERRO Cobot", "ros_commands": True}
    for k, v in P.items():
        node.declare_parameter(k, v)
    g = {k: node.get_parameter(k).value for k in P}
    log = node.get_logger()
    link = RosLink(node)
    core = Core(link, g["data_dir"], operator_pin=g["operator_pin"], viewer_pin=g["viewer_pin"],
                allow_control=g["allow_control"], max_speed=g["max_speed"], max_jog_deg=g["max_jog_deg"],
                home_pose=g["home_pose"], log=log.info, developer_pin=g["developer_pin"])
    if g["operator_pin"] in ("1234", "") and g["allow_control"]:
        log.warn("operator_pin is the default 1234 - set your own in config/ferro_web.yaml")
    _seed_demo_programs(core, log)
    RosInterface(node, core, float(g["rate"]), g["ros_commands"] and g["allow_control"])
    srv = serve(core, web_dir(), g["host"], int(g["port"]), float(g["rate"]), g["title"],
                link.model_info, link.mesh_bytes)
    log.info("FERRO web page: http://%s:%d   (control %s)" % (
        g["host"], g["port"], "ON" if g["allow_control"] else "OFF - monitor only"))
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, getattr(rclpy.executors, "ExternalShutdownException", KeyboardInterrupt)):
        pass
    finally:
        srv.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
