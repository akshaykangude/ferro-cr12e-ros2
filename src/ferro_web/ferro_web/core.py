"""
ferro_web.core - the web gateway logic, independent of ROS (so it can be tested without a robot).

Only USER data leaves this module:
  joint position / velocity / acceleration (deg, deg/s, deg/s^2), drive on-line / enabled / fault / alarm text,
  link health (ages, loop rate), event log + error frequency, taught points and programs.
Nothing about kinematics, dynamics, torque model, compliance, limits or configuration is exposed, and only the
whitelisted commands below can be sent to the robot (jog step, enable, disable, fault reset, stop, e-stop,
home, move to a taught point, run a taught program).

A Link object (ros_node.RosLink, or a fake in the tests) supplies:
  link.snapshot()                       -> dict (see RosLink.snapshot)
  link.trigger(name)                    -> (ok, msg)   name in enable|disable|fault_reset|stop|estop
  link.move_joints(rad, speed, relative, planner) -> (ok, msg)   blocking until the motion is done
  link.move_named(name, speed)          -> (ok, msg)
"""
import json
import math
import os
import re
import secrets
import threading
import time
from collections import deque

from .collguard import CollisionGuard
from .motion_profiles import BUILTIN as PROF_BUILTIN, ProfileLib, preview as prof_preview

TRIGGERS = ("enable", "disable", "fault_reset", "stop", "estop")
NAME_RE = re.compile(r"^[A-Za-z0-9_\-]{1,40}$")
ERR_WORDS = re.compile(r"(error|fault|fail|trip|alarm|lost|timeout|reject|not feasible|collision)", re.I)


def rpy_to_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy]


def quat_to_rpy(x, y, z, w):
    r = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    p = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yy = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return r, p, yy


def quat_mul(a, b):
    """Hamilton product a*b, quaternions [x, y, z, w]."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def quat_conj(q):
    return [-q[0], -q[1], -q[2], q[3]]


def quat_rot(q, v):
    """Rotate vector v by quaternion q [x, y, z, w]."""
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return [vx + w * tx + (y * tz - z * ty), vy + w * ty + (z * tx - x * tz), vz + w * tz + (x * ty - y * tx)]


# End-effector presets (mirrors the Windows app ferro.endeffector). xyz_mm = TCP offset from the flange
# along the flange frame; rpy_deg tool orientation; radius_mm / wheel_mm for the 3D drawing.
TOOLS = {
    "none":      {"label": "No tool (flange)",   "xyz_mm": [0, 0, 0],   "rpy_deg": [0, 0, 0], "mass_kg": 0.0, "radius_mm": 35, "wheel_mm": 0},
    "pneumatic": {"label": "Pneumatic gripper",  "xyz_mm": [0, 0, 150], "rpy_deg": [0, 0, 0], "mass_kg": 1.0, "radius_mm": 45, "wheel_mm": 0},
    "electric":  {"label": "Electric gripper",   "xyz_mm": [0, 0, 180], "rpy_deg": [0, 0, 0], "mass_kg": 1.5, "radius_mm": 50, "wheel_mm": 0},
    "vacuum":    {"label": "Vacuum gripper",     "xyz_mm": [0, 0, 120], "rpy_deg": [0, 0, 0], "mass_kg": 0.5, "radius_mm": 30, "wheel_mm": 0},
    "custom":    {"label": "Custom tool",        "xyz_mm": [0, 0, 100], "rpy_deg": [0, 0, 0], "mass_kg": 0.5, "radius_mm": 35, "wheel_mm": 0},
    "cutting":   {"label": "Cutting wheel",      "xyz_mm": [0, 0, 190], "rpy_deg": [0, 0, 0], "mass_kg": 2.2, "radius_mm": 60, "wheel_mm": 125},
    "drilling":  {"label": "Drilling / deburring", "xyz_mm": [0, 0, 210], "rpy_deg": [0, 0, 0], "mass_kg": 1.8, "radius_mm": 35, "wheel_mm": 8},
    "grinding":  {"label": "Grinding tool",      "xyz_mm": [0, 0, 170], "rpy_deg": [0, 0, 0], "mass_kg": 2.5, "radius_mm": 45, "wheel_mm": 100},
    "probe":     {"label": "Touch probe",        "xyz_mm": [0, 0, 140], "rpy_deg": [0, 0, 0], "mass_kg": 0.3, "radius_mm": 15, "wheel_mm": 4},
    "welding":   {"label": "Welding torch",      "xyz_mm": [0, 0, 330], "rpy_deg": [0, 0, 0], "mass_kg": 1.6, "radius_mm": 25, "wheel_mm": 15},
}

TCP_AXES = ("x", "y", "z", "rx", "ry", "rz")


def _deg(x):
    return round(math.degrees(x), 3) if x is not None and math.isfinite(x) else None


class Core:
    def __init__(self, link, data_dir, operator_pin="1234", viewer_pin="", allow_control=True,
                 max_speed=0.25, max_jog_deg=10.0, home_pose="ready", log=print, developer_pin=""):
        self.link = link
        self.data_dir = os.path.expanduser(data_dir)
        self.prog_dir = os.path.join(self.data_dir, "programs")
        os.makedirs(self.prog_dir, exist_ok=True)
        self.ev_file = os.path.join(self.data_dir, "events.jsonl")
        self.operator_pin, self.viewer_pin = str(operator_pin), str(viewer_pin)
        self.tool = "none"                                      # active end-effector (see TOOLS)
        self.allow_control = bool(allow_control)
        self.max_speed, self.max_jog = float(max_speed), float(max_jog_deg)
        self.max_jog_mm = 50.0
        self.home_pose = home_pose
        self.log = log
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.tlock = threading.Lock()
        self.tokens = {}                 # token -> {"role", "exp", "name"}
        self.controller = None           # operator token that owns control
        self.events = deque(maxlen=5000)
        self._load_events()
        self.prev = {}                   # edge detection
        self.motion_lock = threading.Lock()
        self.run = {"running": False, "name": "", "step": -1, "loop": 0, "loops": 0, "msg": "idle"}
        self._stop_run = threading.Event()
        self.last_cmd = {"t": 0, "ok": True, "msg": ""}
        self.sel_file = os.path.join(self.data_dir, "selected.txt")
        try:
            self.selected = open(self.sel_file).read().strip()
        except OSError:
            self.selected = ""
        self.on_event = None             # ros_node publishes events on /ferro_web/events
        self.rec_dir = os.path.join(self.data_dir, "recordings")
        os.makedirs(self.rec_dir, exist_ok=True)
        self.rec = {"on": False, "name": "", "t0": 0.0, "n": 0}
        self._rec_stop = threading.Event()
        # acceleration estimate
        self._v_prev, self._t_prev, self._acc = None, None, None
        # collision detection of taught programs; developer = operator + record references / edit limits
        self.developer_pin = str(developer_pin or "")
        self.part_kg = 0.0                  # part held by the gripper (set by grip steps)
        self.coll = CollisionGuard(self, self.data_dir, log)
        # motion profiles (~/.ferro/motion_profiles.json, shared with ferro_api / SDK): "" = MoveIt timing
        self.profiles = ProfileLib()
        self.move_profile = ""              # moves: program steps without own curve, Home / Zero / Go-to
        self.jog_profile = ""               # jog steps (joint + TCP)

    # ------------------------------------------------------------------ sessions
    def login(self, pin, want):
        pin = str(pin or "")
        dev = want == "developer"
        if dev:                             # developer: operator rights + collision recording / limits
            if not self.allow_control:
                return None, "control is disabled on this robot (monitor only)"
            if pin != (self.developer_pin or self.operator_pin):
                return None, "wrong password"
            want = "operator"
        elif want == "operator":
            if not self.allow_control:
                return None, "control is disabled on this robot (monitor only)"
            if pin != self.operator_pin:
                return None, "wrong password"
        elif self.viewer_pin and pin not in (self.viewer_pin, self.operator_pin):
            return None, "wrong password"
        tok = secrets.token_urlsafe(18)
        with self.tlock:
            now = time.time()
            self.tokens = {k: v for k, v in self.tokens.items() if v["exp"] > now}
            self.tokens[tok] = {"role": want if want == "operator" else "viewer", "exp": now + 12 * 3600,
                                "dev": dev}
            if want == "operator":
                self.controller = tok
        self.event("SESSION", None, 0, "%s logged in" % ("developer" if dev else want), level="info")
        return tok, "ok"

    def role(self, tok):
        s = self.tokens.get(tok or "")
        if not s or s["exp"] < time.time():
            return None
        return s["role"]

    def is_dev(self, tok):
        s = self.tokens.get(tok or "")
        return bool(s and s["exp"] >= time.time() and s.get("dev"))

    def take_control(self, tok):
        if self.role(tok) != "operator":
            return False, "operator login required"
        self.controller = tok
        return True, "you have control"

    def can_control(self, tok):
        if self.role(tok) != "operator":
            return False, "operator login required"
        if self.controller != tok:
            return False, "another operator has control - press 'Take control'"
        return True, ""

    # ------------------------------------------------------------------ events / error frequency
    def _load_events(self):
        try:
            with open(self.ev_file) as f:
                for line in f.readlines()[-5000:]:
                    try:
                        self.events.append(json.loads(line))
                    except ValueError:
                        pass
        except OSError:
            pass

    def event(self, kind, joint, code, text, level="error"):
        e = {"t": round(time.time(), 3), "kind": kind, "joint": joint, "code": int(code or 0),
             "text": str(text)[:200], "level": level}
        self.events.append(e)
        if self.on_event:
            try:
                self.on_event(e)
            except Exception:       # noqa: BLE001
                pass
        try:
            with open(self.ev_file, "a") as f:
                f.write(json.dumps(e) + "\n")
        except OSError:
            pass

    def errors_summary(self, hours=24):
        now = time.time()
        evs = [e for e in self.events if e.get("level") != "info"]
        recent = [e for e in evs if e["t"] > now - hours * 3600]
        by_type, by_joint = {}, {}
        for e in recent:
            key = ("%s %s" % (e["kind"], ("0x%04X" % e["code"]) if e["code"] else "")).strip()
            d = by_type.setdefault(key, {"key": key, "count": 0, "text": e["text"], "last": 0})
            d["count"] += 1
            d["last"] = max(d["last"], e["t"])
            d["text"] = e["text"]
            j = e["joint"] or "system"
            by_joint[j] = by_joint.get(j, 0) + 1
        hist = [0] * hours
        for e in recent:
            i = int((now - e["t"]) // 3600)
            if 0 <= i < hours:
                hist[hours - 1 - i] += 1
        day0 = time.mktime(time.localtime(now)[:3] + (0, 0, 0, 0, 0, -1))
        first = min([e["t"] for e in self.events] + [self.t0])
        up = max(1.0, (now - max(first, now - hours * 3600)) / 3600.0)    # at least 1 h, no false spikes
        return {"now": now, "hours": hours, "total": len(evs), "window": len(recent),
                "today": sum(1 for e in evs if e["t"] >= day0),
                "per_hour": round(len(recent) / up, 2),
                "by_type": sorted(by_type.values(), key=lambda d: -d["count"]),
                "by_joint": by_joint, "hist": hist,
                "events": list(self.events)[-300:][::-1]}

    def _detect(self, s):
        """Edge detection on the raw snapshot -> events (fault, offline, link loss, warnings)."""
        p = self.prev
        for d in s.get("drives", []):
            k = d["joint"]
            if d.get("fault") and not p.get(k + ".fault"):
                self.event("DRIVE FAULT", k, d.get("error_code", 0), d.get("error_text") or "drive fault")
            if p.get(k + ".online") and not d.get("online"):
                self.event("COMM LOST", k, 0, "drive does not answer")
            p[k + ".fault"], p[k + ".online"] = bool(d.get("fault")), bool(d.get("online"))
        for link in ("api", "driver"):
            ok = s["links"][link]["ok"]
            if p.get(link) and not ok:
                self.event("LINK LOST", None, 0, "%s stream stopped" % link)
            p[link] = ok
        for w in s.get("warnings", []):
            self.event("WARNING", None, 0, w, level="warn")
        msg = s.get("message") or ""
        if msg and msg != p.get("msg") and ERR_WORDS.search(msg):
            self.event("ROBOT", None, 0, msg)
        p["msg"] = msg

    # ------------------------------------------------------------------ state for the browser
    def state(self):
        """Cached so many browsers cost one snapshot per 40 ms (edge detection runs once)."""
        with self.lock:
            now = time.time()
            if getattr(self, "_cache", None) is None or now - self._cache_t > 0.04:
                self._cache, self._cache_t = self._build_state(), now
            return dict(self._cache)

    def _build_state(self):
        s = self.link.snapshot()
        self._detect(s)
        names = s.get("names") or ["joint_%d" % i for i in range(1, 7)]
        pos, vel, t = s.get("position") or [], s.get("velocity") or [], s.get("stamp") or time.time()
        if vel and self._v_prev is not None and len(vel) == len(self._v_prev) and t > self._t_prev:
            dt = t - self._t_prev
            raw = [(a - b) / dt for a, b in zip(vel, self._v_prev)]
            self._acc = raw if self._acc is None or len(self._acc) != len(raw) else \
                [0.6 * a + 0.4 * r for a, r in zip(self._acc, raw)]
        if vel and (self._t_prev is None or t > self._t_prev):
            self._v_prev, self._t_prev = list(vel), t
        acc = self._acc or [0.0] * len(pos)
        fin = lambda v: round(v, 2) if v is not None and math.isfinite(v) else None
        dt_ = {d["joint"]: d for d in s.get("drives", [])}
        eff = [fin(dt_[n]["torque"]) if n in dt_ and fin(dt_[n].get("torque")) is not None
               else (fin(e) if e is not None else None)
               for n, e in zip(names, (s.get("effort") or []) + [None] * len(names))]
        cur = [fin(dt_[n].get("current")) if n in dt_ else None for n in names]
        drives = [{"joint": d["joint"], "online": bool(d.get("online")), "enabled": bool(d.get("enabled")),
                   "fault": bool(d.get("fault")), "state": d.get("state", ""),
                   "alarm": ("0x%04X %s" % (d.get("error_code", 0), d.get("error_text", ""))).strip()
                   if d.get("fault") or d.get("error_code") else "",
                   "temp": d.get("temperature") if d.get("temperature") is not None and
                   math.isfinite(d.get("temperature")) else None}
                  for d in s.get("drives", [])]
        return {
            "t": round(time.time(), 3), "uptime": round(time.time() - self.t0),
            "mode": s.get("mode", "unknown"), "ready": bool(s.get("ready")), "moving": bool(s.get("moving")),
            "enabled": (all(d["enabled"] for d in drives) if drives else bool(s.get("ready"))),
            "fault": any(d["fault"] for d in drives), "message": s.get("message", ""),
            "joints": ["J%s" % n.split("_")[-1] if n.startswith("joint_") else n for n in names],
            "pos": [_deg(x) for x in pos], "vel": [_deg(x) for x in vel], "acc": [_deg(x) for x in acc],
            "eff": eff, "cur": cur,                               # operator only (server strips for viewers)
            "tcp": self._tcp_report(s.get("tcp")),
            "tool": self._tool_info(),
            "drives": drives, "links": s["links"],
            "loop_hz": s.get("loop_hz") if s.get("loop_hz") else (s.get("rates") or {}).get("can_feedback"),
            "run": dict(self.run), "last_cmd": dict(self.last_cmd), "selected": self.selected,
            "model": s.get("model"), "rates": s.get("rates") or {},
            "rec": {"on": self.rec["on"], "name": self.rec["name"], "n": self.rec["n"],
                    "dur": round(time.time() - self.rec["t0"], 1) if self.rec["on"] else 0},
            "errors_24h": sum(1 for e in self.events if e["t"] > time.time() - 86400 and e.get("level") != "info"),
            "profiles": {"move": self.move_profile, "jog": self.jog_profile},
            "coll": {"mode": self.coll.mode, "held": self.coll.held, "need_manual": self.coll.need_manual,
                     "event": self.coll.event, "trips": self.coll.trips, "dev": self.coll.dev, "lim": self.coll.lim,
                     "auto_in": (round(max(0.0, float(self.coll.settings["auto_s"]) -
                                           (time.time() - getattr(self.coll, "trip_t", 0))), 1)
                                 if self.coll.held and not self.coll.need_manual
                                 and self.coll.settings["reaction"] == "auto" else None)},
        }

    # ------------------------------------------------------------------ commands (whitelist)
    def _result(self, ok, msg, what):
        self.last_cmd = {"t": time.time(), "ok": bool(ok), "msg": "%s: %s" % (what, msg)}
        if not ok:
            self.event("COMMAND", None, 0, "%s failed: %s" % (what, msg), level="warn")
        return ok, msg

    def _pkw(self, name):
        """kwargs for a link move: the profile definition travels with the request (JSON), so ferro_api needs no
        copy of the library. "" / unknown = MoveIt timing."""
        name = (name or "").strip()
        if not name:
            return {}
        if name in PROF_BUILTIN:
            return {"profile": name}
        self.profiles.reload_if_changed()
        p = self.profiles.get(name)
        return {"profile": json.dumps(p)} if p else {}

    def _speed(self, v):
        try:
            v = float(v)
        except (TypeError, ValueError):
            v = 0.1
        return max(0.01, min(self.max_speed, v))

    def trigger(self, name):
        if name not in TRIGGERS:
            return False, "unknown command"
        if name in ("stop", "estop"):
            self._stop_run.set()
        return self._result(*self.link.trigger(name), name)

    def _ready_guard(self):
        """Refuse motion when the robot can't actually move: no connection, or not ready/enabled.
        In simulation ready is always true; on the real arm ready means the driver is armed (CAN up
        + drives enabled), so this blocks programs/jog when the CANalyst-II is not connected."""
        s = self.link.snapshot()
        links = s.get("links") or {}
        live = (links.get("api", {}).get("ok") or links.get("joint_states", {}).get("ok")
                or links.get("driver", {}).get("ok"))
        if not live:
            return False, "no connection to the robot - is the launch running? (real arm: connect the CANalyst-II)"
        if not s.get("ready"):
            return False, ("robot not ready - press Enable first"
                           " (real arm: check the CANalyst-II / run 'ros2 run ferro_driver can_doctor')")
        return True, ""

    def jog(self, joint, direction, step_deg, speed):
        n = len(self.link.snapshot().get("position") or []) or 6
        try:
            j, d, st = int(joint), (1 if float(direction) > 0 else -1), abs(float(step_deg))
        except (TypeError, ValueError):
            return False, "bad jog request"
        if not 0 <= j < n:
            return False, "bad joint"
        st = min(st, self.max_jog)
        if self.run["running"]:
            return False, "program running"
        ok, why = self._ready_guard()
        if not ok:
            return False, why
        if not self.motion_lock.acquire(blocking=False):
            return False, "busy - previous jog still running"
        try:
            delta = [0.0] * n
            delta[j] = math.radians(d * st)
            return self._result(*self.link.move_joints(delta, self._speed(speed), True, "ptp",
                                                       **self._pkw(self.jog_profile)),
                                "jog J%d %+.1f°" % (j + 1, d * st))
        finally:
            self.motion_lock.release()

    def home(self, speed):
        ok, why = self._ready_guard()
        if not ok:
            return False, why
        if not self.motion_lock.acquire(blocking=False):
            return False, "busy"
        try:
            return self._result(*self.link.move_named(self.home_pose, self._speed(speed),
                                                      **self._pkw(self.move_profile)), "home")
        finally:
            self.motion_lock.release()

    def _motion(self, fn, what):
        if self.run["running"]:
            return False, "program running"
        ok, why = self._ready_guard()
        if not ok:
            return False, why
        if not self.motion_lock.acquire(blocking=False):
            return False, "busy - previous move still running"
        try:
            return self._result(*fn(), what)
        finally:
            self.motion_lock.release()

    # ---------------------------------------------------------------- end effector / tool
    def _tool_tf(self):
        """Active tool TCP offset as (translation [m, 3], quaternion [x y z w]) in the flange frame."""
        d = TOOLS.get(self.tool, TOOLS["none"])
        t = [v / 1000.0 for v in d["xyz_mm"]]
        q = rpy_to_quat(*[math.radians(a) for a in d["rpy_deg"]])
        return t, q

    def load(self):
        """[kg, com x y z (m, flange frame)] of tool + held part (tool CoM taken at half its length,
        part at the TCP)"""
        d = TOOLS.get(self.tool, TOOLS["none"])
        mt, mp = float(d["mass_kg"]), float(self.part_kg)
        t = [v / 1000.0 for v in d["xyz_mm"]]
        m = mt + mp
        com = [(mt * 0.5 * a + mp * a) / m for a in t] if m > 0 else [0.0, 0.0, 0.0]
        return [m] + com

    # ------------------------------------------------------------------ motion profiles
    def profile_info(self):
        self.profiles.reload_if_changed()
        return {"profiles": list(self.profiles.items.values()), "builtin": list(PROF_BUILTIN),
                "move": self.move_profile, "jog": self.jog_profile}

    def set_active_profiles(self, move=None, jog=None):
        names = set(PROF_BUILTIN) | set(self.profiles.names()) | {""}
        for v in (move, jog):
            if v is not None and v not in names:
                return False, "unknown motion profile %s" % v
        if move is not None:
            self.move_profile = move
        if jog is not None:
            self.jog_profile = jog
        self.log("motion profile: moves %s, jog %s" % (self.move_profile or "MoveIt", self.jog_profile or "MoveIt"))
        return True, "moves: %s · jog: %s" % (self.move_profile or "MoveIt timing", self.jog_profile or "MoveIt timing")

    def profile_save(self, p, old_name=None):
        try:
            c = self.profiles.put(p or {}, old_name=old_name or None)
        except ValueError as e:
            return False, str(e)
        if old_name and old_name != c["name"]:
            self.move_profile = c["name"] if self.move_profile == old_name else self.move_profile
            self.jog_profile = c["name"] if self.jog_profile == old_name else self.jog_profile
        return True, "profile saved: %s" % c["name"]

    def profile_delete(self, name):
        if not self.profiles.delete(name):
            return False, "no profile %s" % name
        self.move_profile = "" if self.move_profile == name else self.move_profile
        self.jog_profile = "" if self.jog_profile == name else self.jog_profile
        return True, "profile deleted: %s" % name

    def profile_preview(self, p, joint=0, dist_deg=60.0, speed=0.2):
        """position / velocity / acceleration / jerk of one joint, rest to rest (for the page)"""
        prof = p if isinstance(p, dict) else (self.profiles.get(p) or (p if p in PROF_BUILTIN else "scurve"))
        t, q, v, a, j = prof_preview(prof, math.radians(max(1.0, min(360.0, float(dist_deg)))),
                                     max(0, min(5, int(joint))), self._speed(speed))
        k = max(1, len(t) // 300)
        deg = 180.0 / math.pi
        r = lambda arr: [round(float(x) * deg, 3) for x in arr[::k]]      # noqa: E731
        trap = (prof == "trapezoid") or (isinstance(prof, dict) and prof.get("type") == "trapezoid")
        return {"t": [round(float(x), 4) for x in t[::k]], "pos": r(q), "vel": r(v), "acc": r(a), "jerk": r(j),
                "T": round(float(t[-1]), 3), "vmax": round(float(max(abs(x) for x in v)) * deg, 1),
                "amax": round(float(max(abs(x) for x in a)) * deg, 1),
                "jmax": None if trap else round(float(max(abs(x) for x in j)) * deg, 1)}

    def set_part(self, kg):
        self.part_kg = max(0.0, min(50.0, float(kg)))
        self.log("payload: tool + part %.2f kg" % self.part_kg)
        return True, "part %.2f kg" % self.part_kg

    def _tool_info(self):
        d = TOOLS.get(self.tool, TOOLS["none"])
        return {"type": self.tool, "label": d["label"], "xyz_mm": d["xyz_mm"], "rpy_deg": d["rpy_deg"],
                "radius_mm": d["radius_mm"], "wheel_mm": d["wheel_mm"], "mass_kg": d["mass_kg"],
                "part_kg": self.part_kg}

    def _tcp_report(self, tcp):
        """Flange pose from the backend, shifted to the TOOL TIP of the active tool. Returns
        [x y z mm, roll pitch yaw deg] in the base frame, or None."""
        if not tcp:
            return None
        p, q = list(tcp["xyz"]), list(tcp["quat"])
        if self.tool != "none":
            t, qt = self._tool_tf()
            off = quat_rot(q, t)
            p = [p[i] + off[i] for i in range(3)]
            q = quat_mul(q, qt)
        return [round(v * 1000.0, 2) for v in p] + [round(math.degrees(a), 2) for a in quat_to_rpy(*q)]

    def set_tool(self, typ):
        """Select the end effector. Changes the TCP (tip), so the 3D tool, the TCP read-out and absolute
        TCP moves all follow the tool."""
        typ = (typ or "none").strip()
        if typ not in TOOLS:
            return False, "unknown tool '%s'" % typ
        self.tool = typ
        self.log("tool: %s" % TOOLS[typ]["label"])
        return True, "tool set: %s" % TOOLS[typ]["label"]

    def jog_tcp(self, axis, direction, step, speed, tool_frame=False, linear=True):
        """One Cartesian jog step of the TCP: x/y/z in mm, rx/ry/rz in deg, base or tool frame."""
        if axis not in TCP_AXES:
            return False, "axis must be one of %s" % ", ".join(TCP_AXES)
        try:
            d = 1.0 if float(direction) > 0 else -1.0
            st = abs(float(step))
        except (TypeError, ValueError):
            return False, "bad jog request"
        xyz, rpy = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        if axis in ("x", "y", "z"):
            xyz["xyz".index(axis)] = d * min(st, self.max_jog_mm) / 1000.0
        else:
            rpy["xyz".index(axis[1])] = math.radians(d * min(st, self.max_jog))
            if self.tool != "none":
                # pivot the rotation about the TOOL TIP, not the flange: the flange also translates by
                # (I - dR) * v, where v is the tool offset expressed in the jog frame (tool or base).
                dq = rpy_to_quat(*rpy)
                t, _ = self._tool_tf()
                v = t
                if not tool_frame:
                    tcp = (self.link.snapshot() or {}).get("tcp")
                    v = quat_rot(tcp["quat"], t) if tcp and tcp.get("quat") else None
                if v is not None:
                    r = quat_rot(dq, v)
                    xyz = [v[i] - r[i] for i in range(3)]
        return self._motion(lambda: self.link.move_pose(xyz, rpy_to_quat(*rpy), True, bool(tool_frame), bool(linear),
                                                        self._speed(speed), **self._pkw(self.jog_profile)),
                            "TCP %s %+g %s (%s%s)" % (axis.upper(), d * st, "mm" if axis in "xyz" else "deg",
                                                      "tool" if tool_frame else "base",
                                                      "" if self.tool == "none" or axis in "xyz" else ", about tool tip"))

    def goto_pose(self, xyz_mm, rpy_deg, speed, linear=False):
        """Move the TCP to an absolute pose in the base frame: x y z mm, roll pitch yaw deg."""
        try:
            xyz = [float(v) / 1000.0 for v in xyz_mm]
            rpy = [math.radians(float(v)) for v in rpy_deg]
        except (TypeError, ValueError):
            return False, "bad pose"
        if len(xyz) != 3 or len(rpy) != 3:
            return False, "pose needs x y z (mm) and roll pitch yaw (deg)"
        quat = rpy_to_quat(*rpy)
        if self.tool != "none":
            # the target is the TOOL TIP; convert to the flange pose the planner needs
            t, qt = self._tool_tf()
            quat = quat_mul(quat, quat_conj(qt))         # flange orientation
            off = quat_rot(quat, t)
            xyz = [xyz[i] - off[i] for i in range(3)]    # flange position = tip - R(flange)*tool_offset
        return self._motion(lambda: self.link.move_pose(xyz, quat, False, False, bool(linear),
                                                        self._speed(speed), **self._pkw(self.move_profile)),
                            "TCP to %s mm %s deg" % ([round(v, 1) for v in xyz_mm], [round(v, 1) for v in rpy_deg]))

    def zero(self, speed):
        if self.run["running"]:
            return False, "program running"
        ok, why = self._ready_guard()
        if not ok:
            return False, why
        if not self.motion_lock.acquire(blocking=False):
            return False, "busy"
        try:
            return self._result(*self.link.move_named("zero", self._speed(speed),
                                                      **self._pkw(self.move_profile)), "zero")
        finally:
            self.motion_lock.release()

    def goto(self, joints_deg, speed, planner="ptp"):
        n = len(self.link.snapshot().get("position") or []) or 6
        try:
            q = [math.radians(float(x)) for x in joints_deg]
        except (TypeError, ValueError):
            return False, "bad point"
        if len(q) != n:
            return False, "point has %d joints, robot has %d" % (len(q), n)
        ok, why = self._ready_guard()
        if not ok:
            return False, why
        if not self.motion_lock.acquire(blocking=False):
            return False, "busy"
        try:
            return self._result(*self.link.move_joints(q, self._speed(speed), False,
                                                       "ompl" if planner == "free" else "ptp",
                                                       **self._pkw(self.move_profile)), "move")
        finally:
            self.motion_lock.release()

    def teach_point(self):
        pos = self.link.snapshot().get("position") or []
        if not pos:
            return None
        return [round(math.degrees(x), 3) for x in pos]

    # ------------------------------------------------------------------ programs (teach pendant)
    def _pfile(self, name):
        if not NAME_RE.match(name or ""):
            raise ValueError("program name: letters, digits, _ and - only (max 40)")
        return os.path.join(self.prog_dir, name + ".json")

    def list_programs(self):
        out = []
        for f in sorted(os.listdir(self.prog_dir)):
            if f.endswith(".json"):
                p = os.path.join(self.prog_dir, f)
                out.append({"name": f[:-5], "mtime": os.path.getmtime(p)})
        return out

    def load_program(self, name):
        with open(self._pfile(name)) as f:
            return json.load(f)

    def save_program(self, prog):
        name = prog.get("name", "")
        path = self._pfile(name)
        points = {}
        for k, v in (prog.get("points") or {}).items():
            if not NAME_RE.match(k) or len(v) > 12:
                raise ValueError("bad point %s" % k)
            points[k] = [round(float(x), 3) for x in v]
        steps = []
        for s in prog.get("steps") or []:
            t = s.get("type")
            if t in ("ptp", "free"):
                if s.get("point") not in points:
                    raise ValueError("step uses unknown point %s" % s.get("point"))
                steps.append({"type": t, "point": s["point"], "joints_deg": points[s["point"]],
                              "speed": self._speed(s.get("speed", 0.2))})
                if s.get("profile"):                                  # own motion profile for this step
                    steps[-1]["profile"] = str(s["profile"])[:40]
            elif t == "wait":
                steps.append({"type": "wait", "s": max(0.0, min(600.0, float(s.get("s", 1))))})
            elif t in ("home", "zero"):
                steps.append({"type": t, "speed": self._speed(s.get("speed", 0.2))})
                if s.get("profile"):
                    steps[-1]["profile"] = str(s["profile"])[:40]
            elif t == "grip":               # close / open the gripper; part_kg = weight now held (None: unchanged)
                if s.get("action") not in ("close", "open"):
                    raise ValueError("grip step: action close or open")
                pk = s.get("part_kg")
                steps.append({"type": "grip", "action": s["action"],
                              "part_kg": None if pk in (None, "") else max(0.0, min(50.0, float(pk))),
                              "wait_s": max(0.0, min(10.0, float(s.get("wait_s", 0.5))))})
            else:
                raise ValueError("unknown step type %s" % t)
        if len(steps) > 500:
            raise ValueError("max 500 steps")
        data = {"name": name, "format": "ferro_web/1", "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                "points": points, "steps": steps}
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(data, f, indent=1)
        os.replace(tmp, path)
        return data

    def delete_program(self, name):
        os.replace(self._pfile(name), self._pfile(name) + ".deleted")

    def _exec_step(self, s):
        sc = getattr(self, "_run_scale", 1.0)
        ac = getattr(self, "_run_accel", 0.0)
        if s["type"] in ("ptp", "free"):
            return self.link.move_joints([math.radians(x) for x in s["joints_deg"]],
                                         self._speed(s["speed"] * sc), False,
                                         "ompl" if s["type"] == "free" else "ptp", accel=ac,
                                         **self._pkw(s.get("profile") or self.move_profile))
        if s["type"] in ("home", "zero"):
            return self.link.move_named(self.home_pose if s["type"] == "home" else "zero",
                                        self._speed(s.get("speed", 0.2) * sc), accel=ac,
                                        **self._pkw(s.get("profile") or self.move_profile))
        if s["type"] == "grip":
            ok, m = (self.link.gripper(s["action"]) if hasattr(self.link, "gripper")
                     else (True, "no gripper service"))
            if not ok and "not available" not in m:
                return False, m
            if s.get("part_kg") is not None:
                self.set_part(s["part_kg"])
            end = time.time() + float(s.get("wait_s", 0.5))
            while time.time() < end:
                if self._stop_run.is_set():
                    return False, "stopped"
                time.sleep(0.05)
            return True, "gripper %s%s" % (s["action"], "" if ok else " (%s)" % m)
        if s["type"] == "wait":
            end = time.time() + s["s"]
            while time.time() < end:
                if self._stop_run.is_set():
                    return False, "stopped"
                time.sleep(0.05)
            return True, "waited"
        return False, "unknown step"

    def run_program(self, prog, loops=1, start=0, single=False, speed_scale=1.0, accel=0.0, collision="off"):
        """collision: off | monitor (stop on a collision, needs a reference) | record | add (developer:
        record the reference / one more reference run; the program runs 2 cycles, keep the area clear)"""
        collision = collision if collision in ("monitor", "record", "add") else "off"
        if collision != "off" and (single or int(start or 0) != 0):
            return False, "collision runs start at step 1 and run whole cycles (no single step)"
        if self.run["running"]:
            return False, "already running"
        ok, why = self._ready_guard()
        if not ok:
            return False, why
        if not self.motion_lock.acquire(blocking=False):
            return False, "busy"
        try:
            self._run_scale = max(0.05, min(1.0, float(speed_scale) or 1.0))
            self._run_accel = max(0.0, min(1.0, float(accel) or 0.0))
        except (TypeError, ValueError):
            self._run_scale, self._run_accel = 1.0, 0.0
        pts = prog.get("points") or {}
        steps = []
        for st in prog.get("steps") or []:          # files written by hand / copied: resolve point -> angles
            st = dict(st)
            if st.get("type") in ("ptp", "free") and "joints_deg" not in st:
                if st.get("point") not in pts:
                    self.motion_lock.release()
                    return False, "step uses unknown point %s" % st.get("point")
                st["joints_deg"] = pts[st["point"]]
            st.setdefault("speed", 0.2)
            steps.append(st)
        if not steps:
            self.motion_lock.release()
            return False, "program is empty"
        loops = max(0, min(10000, int(loops)))
        start = max(0, min(len(steps) - 1, int(start)))
        if collision != "off":
            try:
                self.coll.prepare(prog["name"], steps, collision)
            except ValueError as e:
                self.motion_lock.release()
                return False, str(e)
            if self.coll.mode == "record":
                loops = 2                   # first cycle + a following cycle (they start from different poses)
            else:
                self._run_scale = self.coll.run_speed(self._run_scale)
                self._run_accel = float(self.coll.meta.get("accel", self._run_accel) or 0.0)
        cg = self.coll if collision != "off" else None
        self._stop_run.clear()
        self.run = {"running": True, "name": prog["name"], "step": start, "loop": 1, "loops": loops,
                    "msg": "running", "single": single, "collision": collision}

        def worker():
            ok, msg = True, "done"
            try:
                loop = 1
                if cg is not None and steps[0]["type"] in ("ptp", "free"):
                    self.run.update(msg="moving to the start pose (not monitored)")   # step 1 = same short move
                    ok, m = self._exec_step(steps[0])                                 # every time
                    if not ok:
                        msg = "move to the start pose failed: %s" % m
                while ok and (loops == 0 or loop <= max(1, loops)):
                    first = start if loop == 1 else 0
                    for i in range(first, len(steps)):
                        if self._stop_run.is_set():
                            ok, msg = False, "stopped by operator"
                            break
                        self.run.update(step=i, loop=loop, msg="step %d / %d" % (i + 1, len(steps)))
                        while True:
                            if cg is not None:
                                cg.begin_step(i, loop, steps[i], self.link.snapshot().get("position"))
                                n_hit = cg.trips
                            ok, m = self._exec_step(steps[i])
                            if cg is None or (cg.trips == n_hit and not cg.tripped()):
                                break
                            self.run.update(msg="COLLISION - arm holding (step %d) - reset to continue" % (i + 1))
                            if cg.tripped() and not cg.wait_reset(self._stop_run):
                                ok, m = False, "stopped after a collision"
                                break
                            self.run.update(msg="step %d / %d (again after the collision)" % (i + 1, len(steps)))
                        if not ok:
                            msg = ("stopped by operator (loop %d, step %d)" % (loop, i + 1)
                                   if self._stop_run.is_set() else "step %d failed: %s" % (i + 1, m))
                            break
                        if single:
                            msg = "step %d done" % (i + 1)
                            break
                    if single:
                        break
                    if cg is not None and ok:
                        cg.end_cycle(loop)
                    loop += 1
            except Exception as e:      # never leave the robot "running" in the UI
                ok, msg = False, "error: %s" % e
            finally:
                if cg is not None:
                    try:
                        cm = cg.finish(ok, self._run_scale, self._run_accel, self.tool)
                        msg = "%s - %s" % (msg, cm) if cm else msg
                    except Exception as e:      # noqa: BLE001
                        msg = "%s - collision data: %s" % (msg, e)
                self.run.update(running=False, msg=msg)
                self.motion_lock.release()
                self._result(ok, msg, "program %s" % prog["name"])
        threading.Thread(target=worker, daemon=True).start()
        return True, "started"

    def select_program(self, name):
        if name:
            self.load_program(name)          # must exist
        self.selected = name or ""
        with open(self.sel_file, "w") as f:
            f.write(self.selected)
        return True, "selected %s" % (name or "none")

    def set_point(self, program, point, joints_deg=None):
        """Write a point into a program (joints_deg None = teach the current pose). Creates the program."""
        if not NAME_RE.match(point or ""):
            raise ValueError("point name: letters, digits, _ and - only")
        try:
            prog = self.load_program(program)
        except OSError:
            prog = {"name": program, "points": {}, "steps": []}
        q = joints_deg if joints_deg is not None else self.teach_point()
        if not q:
            raise ValueError("no joint data")
        prog.setdefault("points", {})[point] = [float(x) for x in q]
        return self.save_program(prog)

    def command(self, c):
        """One JSON command (ROS topic /ferro_web/command or tests) -> (ok, msg, data)."""
        cmd = c.get("cmd", "")
        sp = c.get("speed", 0.2)
        if cmd in TRIGGERS:
            return self.trigger(cmd) + (None,)
        if cmd == "home":
            return self.home(sp) + (None,)
        if cmd == "zero":
            return self.zero(sp) + (None,)
        if cmd == "goto":
            return self.goto(c.get("joints_deg") or [], sp, c.get("planner", "ptp")) + (None,)
        if cmd == "goto_point":
            p = self.load_program(c.get("program") or self.selected)["points"][c["point"]]
            return self.goto(p, sp, c.get("planner", "ptp")) + (None,)
        if cmd == "jog":
            return self.jog(c.get("joint"), c.get("dir", 1), c.get("step", 1), sp) + (None,)
        if cmd == "jog_tcp":
            return self.jog_tcp(c.get("axis"), c.get("dir", 1), c.get("step", 1), sp,
                                c.get("frame", "base") == "tool", c.get("linear", True)) + (None,)
        if cmd == "goto_pose":
            return self.goto_pose(c.get("xyz_mm") or [], c.get("rpy_deg") or [], sp, c.get("linear", False)) + (None,)
        if cmd == "set_tool":
            return self.set_tool(c.get("type") or c.get("tool") or "none") + (None,)
        if cmd == "teach":
            d = self.set_point(c.get("program") or self.selected, c.get("point"))
            return True, "taught %s" % c.get("point"), d["points"][c["point"]]
        if cmd == "set_point":
            d = self.set_point(c.get("program") or self.selected, c.get("point"), c.get("joints_deg"))
            return True, "point %s written" % c.get("point"), d["points"][c["point"]]
        if cmd == "save_program":
            d = self.save_program(c.get("program") or {})
            return True, "saved %s" % d["name"], None
        if cmd == "get_program":
            return True, "", self.load_program(c.get("program") or self.selected)
        if cmd == "list_programs":
            return True, "", self.list_programs()
        if cmd == "delete_program":
            self.delete_program(c.get("program", ""))
            return True, "deleted", None
        if cmd == "select":
            return self.select_program(c.get("program", "")) + (None,)
        if cmd in ("run", "step"):
            name = c.get("program") or self.selected
            if not name:
                return False, "no program selected", None
            col = c.get("collision", "off")
            if col in ("record", "add"):
                return False, "recording a collision reference: developer login on the web page", None
            return self.run_program(self.load_program(name), c.get("loops", 1), c.get("start", 0),
                                    cmd == "step", c.get("speed_scale", 1.0), c.get("accel", 0.0), col) + (None,)
        if cmd == "stop_program":
            return self.stop_program() + (None,)
        if cmd == "profiles":
            return True, "", self.profile_info()
        if cmd == "profile_active":
            return self.set_active_profiles(c.get("move"), c.get("jog")) + (None,)
        if cmd == "coll_info":
            return True, "", self.coll.info(c.get("program") or self.selected)
        if cmd == "coll_reset":
            return self.coll.reset() + (None,)
        if cmd == "set_part":
            return self.set_part(c.get("kg", 0.0)) + (None,)
        return False, "unknown cmd '%s'" % cmd, None

    # ------------------------------------------------------------------ recordings (operator only)
    REC_COLS = ["t"] + ["J%d_pos" % i for i in range(1, 7)] + ["J%d_vel" % i for i in range(1, 7)] + \
               ["J%d_acc" % i for i in range(1, 7)] + ["enabled", "moving", "fault", "comm_hz"] + \
               ["J%d_torque_Nm" % i for i in range(1, 7)] + ["J%d_current" % i for i in range(1, 7)]

    def rec_start(self, name="", max_s=4 * 3600):
        if self.rec["on"]:
            return False, "already recording %s" % self.rec["name"]
        name = name or time.strftime("rec_%Y%m%d_%H%M%S")
        if not NAME_RE.match(name):
            return False, "name: letters, digits, _ and - only"
        path = os.path.join(self.rec_dir, name + ".csv")
        self._rec_stop.clear()
        self.rec = {"on": True, "name": name, "t0": time.time(), "n": 0}

        def worker():
            with open(path, "w") as f:
                f.write("# FERRO recording %s  started %s  units: deg, deg/s, deg/s^2, N*m, A (or %% rated)\n" % (
                    name, time.strftime("%Y-%m-%d %H:%M:%S")))
                f.write(",".join(self.REC_COLS) + "\n")
                t0 = time.time()
                while not self._rec_stop.is_set() and time.time() - t0 < max_s:
                    st = self.state()
                    if st["pos"] and None not in st["pos"]:
                        row = [round(time.time() - t0, 3)] + st["pos"] + st["vel"] + st["acc"] + \
                              [int(st["enabled"]), int(st["moving"]), int(st["fault"]), st["loop_hz"] or ""] + \
                              (st["eff"] + [None] * 6)[:6] + (st["cur"] + [None] * 6)[:6]
                        f.write(",".join("" if v is None else str(v) for v in row) + "\n")
                        self.rec["n"] += 1
                    time.sleep(0.05)
            self.rec["on"] = False
        threading.Thread(target=worker, daemon=True).start()
        self.event("RECORD", None, 0, "recording %s started" % name, level="info")
        return True, "recording %s" % name

    def rec_stop(self):
        if not self.rec["on"]:
            return False, "not recording"
        self._rec_stop.set()
        time.sleep(0.15)
        return True, "saved %s (%d samples)" % (self.rec["name"], self.rec["n"])

    def rec_list(self):
        out = []
        for f in sorted(os.listdir(self.rec_dir), reverse=True):
            if f.endswith(".csv"):
                p = os.path.join(self.rec_dir, f)
                out.append({"name": f[:-4], "mtime": os.path.getmtime(p), "kb": round(os.path.getsize(p) / 1024)})
        return sorted(out, key=lambda r: -r["mtime"])          # newest first

    def rec_path(self, name):
        if not NAME_RE.match(name or ""):
            raise ValueError("bad recording name")
        return os.path.join(self.rec_dir, name + ".csv")

    def rec_load(self, name, max_points=6000):
        rows = []
        with open(self.rec_path(name)) as f:
            for line in f:
                if line[:1].isdigit() or line[:1] == "-":
                    rows.append([float(x) if x else None for x in line.strip().split(",")])
        step = max(1, len(rows) // max_points)
        rows = rows[::step]
        col = lambda i: [r[i] if i < len(r) else None for r in rows]
        return {"name": name, "n": len(rows), "step": step, "t": col(0),
                "pos": [col(1 + j) for j in range(6)], "vel": [col(7 + j) for j in range(6)],
                "acc": [col(13 + j) for j in range(6)], "comm_hz": col(22),
                "tq": [col(23 + j) for j in range(6)], "cur": [col(29 + j) for j in range(6)]}

    def rec_delete(self, name):
        p = self.rec_path(name)
        os.replace(p, p + ".deleted")
        return True, "deleted %s" % name

    def stop_program(self):
        self._stop_run.set()
        return self._result(*self.link.trigger("stop"), "stop")
