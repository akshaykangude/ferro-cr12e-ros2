#!/usr/bin/env python3
"""
ferro_api - one stable interface to the FERRO arm for other ROS nodes AND non-ROS software.

ROS 2 (any language - C++, Python, ...):
  topic    /ferro/state          ferro_msgs/msg/RobotState     (20 Hz: joints, TCP pose, ready, moving, gripper)
  service  /ferro/move_joints    ferro_msgs/srv/MoveJoints
           /ferro/move_pose      ferro_msgs/srv/MovePose        (free path or straight line, absolute/relative)
           /ferro/move_named     ferro_msgs/srv/MoveNamed       (zero, ready, pick_low, open, close ...)
           /ferro/gripper        ferro_msgs/srv/SetGripper
           /ferro/stop           std_srvs/srv/Trigger           (cancel motion, hold position)
           /ferro/estop          std_srvs/srv/Trigger           (real arm: quick stop + disable)
           /ferro/enable, /ferro/disable, /ferro/fault_reset    std_srvs/srv/Trigger

REST / JSON (Windows apps, PLC gateways, web pages, Excel, LabVIEW ... - no ROS needed):
  http://localhost:8080/            endpoint list
  GET  /api/state  /api/info
  POST /api/move/joints  {"positions":[...], "speed":0.3, "planner":"ompl|ptp", "relative":false}
  POST /api/move/pose    {"x":..,"y":..,"z":..,"roll":..,"pitch":..,"yaw":.. | "qx".."qw", "frame":"world",
                          "linear":false, "speed":0.3}
  POST /api/move/relative {"dx":0,"dy":0,"dz":-0.05,"droll":0,"dpitch":0,"dyaw":0,"frame":"world|tool","linear":true}
  POST /api/move/named   {"name":"ready", "group":"arm"}
  any move: "profile": "Soft quintic" | "scurve" | {"type":"scurve7","acc":0.8,"dec":0.4,...}  (motion profile:
           MoveIt plans the path, the profile times it)   POST /api/profiles   POST /api/profile/default {"name"}
  POST /api/gripper      {"command":"open|close"} or {"position":0.5}
  POST /api/stop | /api/estop | /api/enable | /api/disable | /api/fault_reset
  POST /api/scene/box    {"name":"fixture","size":[0.2,0.3,0.1],"x":0.6,"y":0,"z":0.05}
  POST /api/scene/mesh   {"name":"cell","file":"/home/me/cell.step","x":1.2,"y":0,"z":0,"yaw":3.14,"scale":1,"units":"mm"}
                         CAD model (STEP / IGES / STL / OBJ / PLY / FERRO Studio .npz) as a collision object
  POST /api/scene/remove {"name":"fixture"}
  POST /api/suggest      {"x":..,"y":..,"z":..,"roll":..,"pitch":..,"yaw":..}  -> nearest poses that work
  POST /api/ik           {"x":..,"y":..,"z":..,"roll":..,"pitch":..,"yaw":..}  -> {"joints":[...]}
  POST /api/check        {"positions":[...]} -> range + singularity report of the joint move (nothing moves)
  any POST: "deg": true  -> positions / roll pitch yaw (and droll ..) in DEGREES

Topic inputs (any ROS node or `ros2 topic pub --once`):
  /ferro/goal/joints_deg   std_msgs/Float64MultiArray  [j1..j6 deg (, speed 0..1)]
  /ferro/goal/pose_xyzrpy  std_msgs/Float64MultiArray  [x y z (m), roll pitch yaw (deg) (, linear 0/1, speed)]
  /ferro/goal/pose         geometry_msgs/PoseStamped
  -> result on /ferro/goal/result (std_msgs/String).  Guard warnings: /ferro/warnings (std_msgs/String)

Parameters: mode (shown in state), http_port (8080, 0 = off), http_host (127.0.0.1; WSL forwards it to
Windows localhost; use 0.0.0.0 for the LAN), api_token ("" = no auth, else header
"Authorization: Bearer <token>"), state_rate (20.0).
"""
import json
import math
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Float64MultiArray, String
from geometry_msgs.msg import PoseStamped

from ferro_msgs.msg import RobotState
from ferro_msgs.srv import MoveJoints, MoveNamed, MovePose, SetGripper
from ferro_sdk.robot import Ferro, Pose


class Busy(Exception):
    pass


class FerroApi(Node):
    def __init__(self):
        super().__init__("ferro_api")
        self.declare_parameter("mode", "unknown")
        self.declare_parameter("http_port", 8080)
        self.declare_parameter("http_host", "127.0.0.1")
        self.declare_parameter("api_token", "")
        self.declare_parameter("state_rate", 20.0)
        self.declare_parameter("base_frame", "world")
        self.robot = Ferro(base_frame=self.get_parameter("base_frame").value)
        self.motion_lock = threading.Lock()
        cg = ReentrantCallbackGroup()
        self.pub = self.create_publisher(RobotState, "/ferro/state", 10)
        self.create_timer(1.0 / float(self.get_parameter("state_rate").value), self._publish, callback_group=cg)
        self.create_service(MoveJoints, "/ferro/move_joints", self._srv_joints, callback_group=cg)
        self.create_service(MovePose, "/ferro/move_pose", self._srv_pose, callback_group=cg)
        self.create_service(MoveNamed, "/ferro/move_named", self._srv_named, callback_group=cg)
        self.create_service(SetGripper, "/ferro/gripper", self._srv_gripper, callback_group=cg)
        for name in ("stop", "estop", "enable", "disable", "fault_reset"):
            self.create_service(Trigger, "/ferro/" + name,
                                lambda req, res, n=name: self._srv_trigger(n, res), callback_group=cg)
        # topic inputs: joint angles in degrees, or TCP x y z + roll pitch yaw
        self.goal_pub = self.create_publisher(String, "/ferro/goal/result", 10)
        self.create_subscription(Float64MultiArray, "/ferro/goal/joints_deg", self._on_goal_joints, 10, callback_group=cg)
        self.create_subscription(Float64MultiArray, "/ferro/goal/pose_xyzrpy", self._on_goal_xyzrpy, 10, callback_group=cg)
        self.create_subscription(PoseStamped, "/ferro/goal/pose", self._on_goal_pose, 10, callback_group=cg)
        self.warnings = []                  # recent guard warnings (SDK + RViz plan check) for /api/state
        self.create_subscription(String, "/ferro/warnings", self._on_warning, 50, callback_group=cg)
        port = int(self.get_parameter("http_port").value)
        if port > 0:
            self._start_http(self.get_parameter("http_host").value, port)
        self.get_logger().info("ferro_api ready: /ferro/* services + /ferro/state%s" % (
            "  |  REST http://%s:%d/" % (self.get_parameter("http_host").value, port) if port > 0 else ""))

    # ------------------------------------------------------------------ helpers
    @property
    def mode(self):
        return "real" if self.robot.is_real else self.get_parameter("mode").value

    def _motion(self, fn):
        """Run one motion at a time; a second request while moving is refused (call stop first)."""
        if not self.motion_lock.acquire(blocking=False):
            raise Busy("robot is busy with another motion (call stop first)")
        try:
            return fn()
        finally:
            self.motion_lock.release()

    def _on_warning(self, m):
        self.warnings = (self.warnings + [{"t": time.time(), "text": m.data}])[-12:]

    def _goal(self, label, fn):
        def run():
            try:
                r = self._motion(fn)
                txt = "%s: %s - %s" % (label, "OK" if r.success else "FAILED", r.message)
            except Exception as e:  # noqa: BLE001
                txt = "%s: REFUSED - %s" % (label, e)
            self.get_logger().info(txt)
            self.goal_pub.publish(String(data=txt))
        threading.Thread(target=run, daemon=True).start()

    def _on_goal_joints(self, m):
        v = list(m.data)
        if len(v) < 6:
            self.goal_pub.publish(String(data="joints_deg: need 6 values [deg], got %d" % len(v)))
            return
        sp = v[6] if len(v) > 6 else None
        self._goal("joints %s deg" % [round(x, 2) for x in v[:6]],
                   lambda: self.robot.move_joints([math.radians(x) for x in v[:6]], speed=sp, planner="ompl"))

    def _on_goal_xyzrpy(self, m):
        v = list(m.data)
        if len(v) < 6:
            self.goal_pub.publish(String(data="pose_xyzrpy: need x y z [m] roll pitch yaw [deg], got %d values" % len(v)))
            return
        lin = len(v) > 6 and v[6] > 0.5
        sp = v[7] if len(v) > 7 else None
        p = Pose.from_rpy(v[0], v[1], v[2], *(math.radians(a) for a in v[3:6]), frame=self.robot.base_frame)
        self._goal("pose %s" % [round(x, 4) for x in v[:6]],
                   lambda: self.robot.move_pose(p, speed=sp, linear=lin))

    def _on_goal_pose(self, m):
        p = Pose.from_msg(m, self.robot.base_frame)
        if not m.header.frame_id:
            p.frame = self.robot.base_frame
        self._goal("pose %s" % p, lambda: self.robot.move_pose(p))

    def state_dict(self):
        r = self.robot
        p = r.tcp_pose(timeout=0.05)
        g = r.gripper_opening()
        names = r.group_joints()
        js = r.joint_state()
        return {
            "mode": self.mode, "ready": r.ready, "moving": r.moving or self.motion_lock.locked(),
            "message": r.last_message, "joint_names": names,
            "position": [js.get(n, {}).get("position", float("nan")) for n in names],
            "velocity": [js.get(n, {}).get("velocity", 0.0) for n in names],
            "effort": [js.get(n, {}).get("effort", 0.0) for n in names],
            "tcp_frame": r.tcp_frame, "base_frame": r.base_frame,
            "tcp_pose": p.as_dict() if p else None,
            "gripper": None if math.isnan(g) else g,
            "warnings": self.warnings,
            "stamp": time.time(),
        }

    def _publish(self):
        r = self.robot
        m = RobotState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = r.base_frame
        m.mode, m.ready = self.mode, r.ready
        m.moving = r.moving or self.motion_lock.locked()
        m.message = r.last_message
        names = r.group_joints()
        js = r.joint_state()
        m.joint_names = names
        m.position = [float(js.get(n, {}).get("position", float("nan"))) for n in names]
        m.velocity = [float(js.get(n, {}).get("velocity", 0.0)) for n in names]
        m.effort = [float(js.get(n, {}).get("effort", 0.0)) for n in names]
        p = r.tcp_pose(timeout=0.0)
        if p is not None:
            m.tcp_pose = p.to_msg()
        m.base_frame, m.tcp_frame = r.base_frame, r.tcp_frame
        m.gripper = float(r.gripper_opening())
        self.pub.publish(m)

    @staticmethod
    def _fill(res, result):
        res.success = bool(result.success)
        res.message = result.message
        if hasattr(res, "duration"):
            res.duration = float(result.duration)
        return res

    # ------------------------------------------------------------------ ROS services
    def _srv_joints(self, req, res):
        try:
            r = self._motion(lambda: self.robot.move_joints(list(req.positions), speed=req.speed or None,
                                                            planner=req.planner or "ompl", relative=req.relative,
                                                            accel=getattr(req, "accel", 0.0) or None,
                                                            profile=getattr(req, "profile", "") or None))
            return self._fill(res, r)
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, str(e)
            return res

    def _srv_pose(self, req, res):
        try:
            t = req.target
            p = Pose.from_msg(t, self.robot.base_frame)
            if not t.header.frame_id:
                p.frame = self.robot.base_frame
            if req.relative:
                r = self._motion(lambda: self._relative_from_pose(p, req.linear, req.speed,
                                                                  getattr(req, "profile", "") or None))
            else:
                r = self._motion(lambda: self.robot.move_pose(p, speed=req.speed or None, linear=req.linear,
                                                              planner=req.planner or None,
                                                              profile=getattr(req, "profile", "") or None))
            return self._fill(res, r)
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, str(e)
            return res

    def _relative_from_pose(self, p, linear, speed, profile=None):
        rr, pp, yy = p.rpy
        frame = "tool" if p.frame in ("tool", "tcp", self.robot.tcp_frame) else "world"
        return self.robot.move_relative(p.x, p.y, p.z, rr, pp, yy, frame=frame, linear=linear, speed=speed or None,
                                        profile=profile)

    def _srv_named(self, req, res):
        try:
            r = self._motion(lambda: self.robot.move_named(req.name, speed=req.speed or None, group=req.group or None,
                                                           accel=getattr(req, "accel", 0.0) or None,
                                                           profile=getattr(req, "profile", "") or None))
            return self._fill(res, r)
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, str(e)
            return res

    def _srv_gripper(self, req, res):
        try:
            cmd = req.command if req.command else req.position
            r = self.robot.gripper(cmd, duration=req.duration or 1.0)
            return self._fill(res, r)
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, str(e)
            return res

    def _srv_trigger(self, name, res):
        r = getattr(self.robot, name)()
        res.success, res.message = bool(r.success), r.message
        return res

    # ------------------------------------------------------------------ REST
    def _start_http(self, host, port):
        api = self
        token = self.get_parameter("api_token").value

        class Handler(BaseHTTPRequestHandler):
            server_version = "FerroAPI/1.0"

            def log_message(self, fmt, *args):     # keep the console clean
                pass

            def _send(self, code, obj):
                body = json.dumps(_clean(obj), default=_json_default).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Headers", "Content-Type, Authorization")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _auth(self):
                if token and self.headers.get("Authorization", "") != "Bearer " + token:
                    self._send(401, {"success": False, "message": "unauthorized"})
                    return False
                return True

            def do_OPTIONS(self):                   # CORS pre-flight for browser apps
                self._send(204, {})

            def do_GET(self):
                if not self._auth():
                    return
                path = self.path.split("?")[0].rstrip("/")
                if path in ("", "/api"):
                    self._send(200, {"name": "FERRO REST API", "endpoints": ENDPOINTS})
                elif path == "/api/state":
                    self._send(200, api.state_dict())
                elif path == "/api/info":
                    r = api.robot
                    self._send(200, {"mode": api.mode, "joint_names": r.group_joints(),
                                     "limits": {k: v for k, v in r.joint_limits().items()},
                                     "named_poses": r.named_poses(),
                                     "gripper_poses": r.named_poses(r.gripper_group),
                                     "tcp_frame": r.tcp_frame, "base_frame": r.base_frame,
                                     "planners": list(Ferro.PLANNERS)})
                else:
                    self._send(404, {"success": False, "message": "unknown endpoint %s" % path})

            def do_POST(self):
                if not self._auth():
                    return
                try:
                    n = int(self.headers.get("Content-Length", 0) or 0)
                    body = json.loads(self.rfile.read(n) or b"{}") if n else {}
                except ValueError as e:
                    self._send(400, {"success": False, "message": "bad JSON: %s" % e})
                    return
                path = self.path.split("?")[0].rstrip("/")
                try:
                    out = api._rest(path, body)
                    if out is None:
                        self._send(404, {"success": False, "message": "unknown endpoint %s" % path})
                    else:
                        self._send(200 if out.get("success", True) else 422, out)
                except Busy as e:
                    self._send(409, {"success": False, "message": str(e)})
                except (ValueError, TypeError, KeyError) as e:
                    self._send(400, {"success": False, "message": "%s: %s" % (type(e).__name__, e)})
                except Exception as e:  # noqa: BLE001
                    api.get_logger().error(traceback.format_exc())
                    self._send(500, {"success": False, "message": str(e)})

        self.httpd = ThreadingHTTPServer((host, port), Handler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def _rest(self, path, b):
        r = self.robot
        speed = b.get("speed")
        if b.get("deg"):                    # angles given in degrees
            b = dict(b)
            for k in ("positions",):
                if k in b:
                    b[k] = [math.radians(float(x)) for x in b[k]]
            for k in ("roll", "pitch", "yaw", "droll", "dpitch", "dyaw"):
                if k in b:
                    b[k] = math.radians(float(b[k]))
        if path == "/api/check":
            names = r.group_joints()
            tgt = [float(x) for x in b["positions"]]
            if b.get("relative"):
                tgt = [a + c for a, c in zip(tgt, r.joints())]
            g = r.guard()
            fixed, w = g.correct_range(dict(zip(names, tgt)))
            tq = [fixed[n] for n in names]
            w += g.check_goal(tq)[1]
            rep = g.check_path(names, [r.joints(), tq])
            w += rep["warnings"]
            return {"success": True, "corrected_deg": [math.degrees(x) for x in tq], "warnings": w,
                    "dexterity_min": rep["min_sigma"], "message": "; ".join(w) if w else "OK - no warnings"}

        def res(x):
            return {"success": bool(x.success), "message": x.message, "duration": getattr(x, "duration", 0.0)}

        prof = b.get("profile") or None          # motion profile: name or dict (see /api/profiles)
        if path == "/api/profiles":                # GET-like: list the library (POST {} works too)
            r.profiles.reload_if_changed()
            return {"success": True, "profiles": list(r.profiles.items.values()), "builtin": ["scurve", "trapezoid",
                    "quintic"], "default": r.default_profile}
        if path == "/api/profile/default":         # {"name": "Soft quintic"} | {"name": ""} = MoveIt timing
            r.default_profile = b.get("name") or None
            return {"success": True, "message": "default motion profile: %s" % (r.default_profile or "MoveIt timing")}
        if path == "/api/move/joints":
            return res(self._motion(lambda: r.move_joints(b["positions"], speed=speed, planner=b.get("planner", "ompl"),
                                                          relative=bool(b.get("relative", False)), profile=prof)))
        if path == "/api/move/pose":
            p = _pose_from_json(b, r.base_frame)
            return res(self._motion(lambda: r.move_pose(p, speed=speed, linear=bool(b.get("linear", False)),
                                                        planner=b.get("planner"), profile=prof)))
        if path == "/api/move/relative":
            return res(self._motion(lambda: r.move_relative(
                b.get("dx", 0.0), b.get("dy", 0.0), b.get("dz", 0.0), b.get("droll", 0.0), b.get("dpitch", 0.0),
                b.get("dyaw", 0.0), frame=b.get("frame", "world"), linear=bool(b.get("linear", True)), speed=speed,
                profile=prof)))
        if path == "/api/move/named":
            return res(self._motion(lambda: r.move_named(b["name"], speed=speed, group=b.get("group"), profile=prof)))
        if path == "/api/move/path":
            pts = [_pose_from_json(w, r.base_frame) for w in b["waypoints"]]
            return res(self._motion(lambda: r.move_path(pts, speed=speed)))
        if path == "/api/gripper":
            cmd = b.get("command") or b.get("position", 1.0)
            return res(r.gripper(cmd, duration=b.get("duration", 1.0)))
        if path in ("/api/stop", "/api/estop", "/api/enable", "/api/disable", "/api/fault_reset"):
            return res(getattr(r, path.rsplit("/", 1)[1])())
        if path == "/api/scene/box":
            return res(r.add_box(b["name"], b["size"], _pose_from_json(b, r.base_frame)))
        if path == "/api/scene/cylinder":
            return res(r.add_cylinder(b["name"], b["height"], b["radius"], _pose_from_json(b, r.base_frame)))
        if path == "/api/scene/mesh":
            return res(r.add_mesh(b["name"], b["file"], _pose_from_json(b, r.base_frame), scale=float(b.get("scale", 1.0)),
                                  units=b.get("units")))
        if path == "/api/suggest":
            sug = r.suggest_pose(_pose_from_json(b, r.base_frame))
            return {"success": bool(sug), "suggestions": [{"text": t, "pose": p.as_dict(), "joints": q} for t, p, q in sug],
                    "message": sug[0][0] if sug else "nothing nearby works"}
        if path == "/api/scene/remove":
            return res(r.remove_object(b["name"]))
        if path == "/api/scene/attach":
            return res(r.attach_object(b["name"]))
        if path == "/api/scene/detach":
            return res(r.detach_object(b["name"]))
        if path == "/api/ik":
            q = r.ik(_pose_from_json(b, r.base_frame))
            return {"success": q is not None, "joints": q, "message": "ok" if q else "no solution"}
        if path == "/api/fk":
            p = r.fk(b["positions"])
            return {"success": p is not None, "pose": p.as_dict() if p else None}
        return None

    def shutdown(self):
        if hasattr(self, "httpd"):
            self.httpd.shutdown()
        self.robot.shutdown()


ENDPOINTS = {
    "GET /api/state": "joints, TCP pose, ready, moving, gripper",
    "GET /api/info": "joint names, limits, named poses, frames, planners",
    "POST /api/move/joints": '{"positions":[6 rad], "speed":0.3, "planner":"ompl|ptp", "relative":false, '
                             '"profile":"Soft quintic"}',
    "POST /api/profiles": "motion profile library (~/.ferro/motion_profiles.json) + built-in names",
    "POST /api/profile/default": '{"name":"S-curve 7-segment"} - used by every move without "profile" ("" = MoveIt)',
    "POST /api/move/pose": '{"x","y","z", "roll","pitch","yaw" | "qx","qy","qz","qw", "frame":"world", '
                           '"linear":false, "speed":0.3}',
    "POST /api/move/relative": '{"dx","dy","dz","droll","dpitch","dyaw", "frame":"world|tool", "linear":true}',
    "POST /api/move/named": '{"name":"ready", "group":"arm|gripper"}',
    "POST /api/move/path": '{"waypoints":[{pose}, ...], "speed":0.2}  straight-line Cartesian path',
    "POST /api/gripper": '{"command":"open|close"} or {"position":0..1, "duration":1.0}',
    "POST /api/stop": "cancel motion, hold position",
    "POST /api/estop": "real arm: quick stop + disable all drives",
    "POST /api/enable | /api/disable | /api/fault_reset": "real-arm driver",
    "POST /api/scene/box": '{"name","size":[x,y,z],"x","y","z"[,"roll","pitch","yaw"]}',
    "POST /api/scene/mesh": '{"name","file","x","y","z"[,"roll","pitch","yaw","scale","units"]}',
    "POST /api/suggest": '{"x","y","z","roll","pitch","yaw"} -> nearest poses that work',
    "POST /api/scene/cylinder": '{"name","height","radius","x","y","z"}',
    "POST /api/scene/remove | attach | detach": '{"name"}',
    "POST /api/ik": "{pose} -> joints",
    "POST /api/fk": '{"positions":[...]} -> pose',
    "POST /api/check": '{"positions":[...]} -> range + singularity report, nothing moves',
    "any POST": '"deg": true -> angles in degrees',
}


def _pose_from_json(b, default_frame):
    frame = b.get("frame", default_frame)
    if "qw" in b:
        return Pose(b["x"], b["y"], b["z"], b.get("qx", 0.0), b.get("qy", 0.0), b.get("qz", 0.0), b["qw"], frame)
    return Pose.from_rpy(b["x"], b["y"], b["z"], b.get("roll", 0.0), b.get("pitch", 0.0), b.get("yaw", 0.0), frame)


def _clean(o):
    """NaN/inf -> null so every JSON parser accepts the reply."""
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    return o


def _json_default(o):
    if isinstance(o, float) and math.isnan(o):
        return None
    return str(o)


def main(args=None):
    rclpy.init(args=args)
    node = FerroApi()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, getattr(rclpy.executors, "ExternalShutdownException", KeyboardInterrupt)):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
