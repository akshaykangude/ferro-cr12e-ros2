"""
Jog panel for the FERRO monitor (left side): move each joint - / + by a step, from buttons or the keyboard, and
send the arm to a joint array typed as a command. Works the same on mock, Gazebo, Isaac and the real arm.

  keyboard (tick "keyboard jog"):   J1 Q/A   J2 W/S   J3 E/D   J4 R/F   J5 T/G   J6 Y/H     (+ / -)
                                    Space = stop
  command line (degrees):           [0, -20, 60, 0, 60, 0]     0 -20 60 0 60 0     zero     now
                                    j3=45  j5=-30             (single joints, the rest stay)
                                    +j2=5                      (relative: J2 +5 deg)

* - / + and keyboard: one straight joint move to the arm controller (fast, inside the joint range, NO collision
  check - like a teach-pendant jog).
* "Go": MoveIt plan through /ferro/move_joints (collision-checked, range + singularity guard) when the FERRO
  API runs; tick "direct" to send it straight to the controller instead.
"""
import math
import re
import threading
import xml.etree.ElementTree as ET

from pyqtgraph.Qt import QtCore, QtGui, QtWidgets
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

try:
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
except ImportError:                      # pragma: no cover
    FollowJointTrajectory = None
try:
    from ferro_msgs.srv import MoveJoints
except ImportError:                      # pragma: no cover
    MoveJoints = None
try:
    from ferro_sdk.guard import Guard
except ImportError:                      # pragma: no cover
    Guard = None

ARM = ["joint_%d" % i for i in range(1, 7)]
KEYS = [("Q", "A"), ("W", "S"), ("E", "D"), ("R", "F"), ("T", "G"), ("Y", "H")]
STEPS = [0.5, 1.0, 2.0, 5.0, 10.0, 15.0, 30.0]
GUARD_RAD = math.radians(0.5)
PRESETS = {"zero": [0, 0, 0, 0, 0, 0],                  # model zero = arm straight up (offsets applied)
           "home": [0, 0, 0, 0, 0, 0],
           "now": [0, 0, -90, 0, 90, 0]}                 # the "RViz NOW" figure (bent elbow + wrist)


def parse_command(text, current_deg):
    """-> (list of 6 target degrees, description). Raises ValueError with a readable message."""
    t = text.strip().lower()
    if not t:
        raise ValueError("empty command")
    if t in PRESETS:
        return list(map(float, PRESETS[t])), t
    tgt = list(current_deg)
    kv = re.findall(r"([+-]?)j([1-6])\s*=\s*([-+]?\d+(?:\.\d+)?)", t)
    if kv:
        for rel, i, v in kv:
            k = int(i) - 1
            tgt[k] = (tgt[k] + float(v)) if rel == "+" else float(v)
        return tgt, "joints " + ", ".join("%sJ%s=%s" % (r, i, v) for r, i, v in kv)
    nums = re.findall(r"[-+]?\d+(?:\.\d+)?", t)
    if len(nums) != 6:
        raise ValueError("need 6 angles, e.g. [0, -20, 60, 0, 60, 0] (got %d numbers)" % len(nums))
    return [float(x) for x in nums], "array"


class JogBackend:
    """ROS side of the jog panel (created on the monitor node)."""

    def __init__(self, node, store, controller="arm_controller"):
        self.node, self.s = node, store
        self.limits = {}
        self.guard = None
        self.urdf = self.srdf = None
        self.goal = None
        self.busy = False
        self.lock = threading.Lock()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "/robot_description", self._on_urdf, latched)
        node.create_subscription(String, "/robot_description_semantic", self._on_srdf, latched)
        self.act = (ActionClient(node, FollowJointTrajectory, "/%s/follow_joint_trajectory" % controller)
                    if FollowJointTrajectory else None)
        self.move = node.create_client(MoveJoints, "/ferro/move_joints") if MoveJoints else None
        self.api_stop = node.create_client(Trigger, "/ferro/stop")
        self.on_result = None          # callback(ok, text) - set by the GUI
        self.on_warning = None         # callback(text) - guard / goal-gate warnings (/ferro/warnings)
        node.create_subscription(String, "/ferro/warnings",
                                 lambda m: self.on_warning and self.on_warning(m.data), 20)

    # ---------------------------------------------------------------- description
    def _on_urdf(self, m):
        try:
            root = ET.fromstring(m.data)
        except ET.ParseError:
            return
        lim = {}
        for j in root.findall("joint"):
            li = j.find("limit")
            if j.get("name") in ARM and li is not None:
                lim[j.get("name")] = {k: float(li.get(k, "nan")) for k in ("lower", "upper", "velocity")}
        self.urdf, self.limits, self.guard = root, lim, None

    def _on_srdf(self, m):
        try:
            self.srdf = ET.fromstring(m.data)
        except ET.ParseError:
            return
        self.guard = None

    def get_guard(self):
        if self.guard is None and Guard is not None and self.urdf is not None and len(self.limits) == 6:
            tip = "tool0"
            if self.srdf is not None:
                c = self.srdf.find("./group[@name='arm']/chain")
                tip = c.get("tip_link") if c is not None else tip
            for base in ("world", "base_link"):
                try:
                    self.guard = Guard(self.urdf, base, tip, ARM, self.limits)
                    break
                except Exception:  # noqa: BLE001
                    continue
        return self.guard

    # ---------------------------------------------------------------- state
    def current(self):
        with self.s.lock:
            last = {j: self.s.last.get(j, {}).get("position") for j in ARM}
        if any(v is None for v in last.values()):
            return None
        return [last[j] for j in ARM]

    def check(self, tgt):
        """-> (corrected target rad, [warnings]). Range: same pose +-360 or clamp; singularity: warn."""
        warns = []
        g = self.get_guard()
        if g is not None:
            fixed, w = g.correct_range(dict(zip(ARM, tgt)))
            tgt = [fixed[j] for j in ARM]
            warns += w + g.check_goal(tgt)[1]
            cur = self.current()
            if cur is not None:
                warns += [w for w in g.check_path(ARM, [cur, tgt])["warnings"] if w not in warns]
        elif self.limits:
            for k, j in enumerate(ARM):
                L = self.limits.get(j)
                if L and not (L["lower"] <= tgt[k] <= L["upper"]):
                    nv = min(max(tgt[k], L["lower"] + GUARD_RAD), L["upper"] - GUARD_RAD)
                    warns.append("%s %.1f deg out of range -> clamped to %.1f deg"
                                 % (j, math.degrees(tgt[k]), math.degrees(nv)))
                    tgt[k] = nv
        return tgt, warns

    # ---------------------------------------------------------------- motions
    def _done(self, ok, text):
        with self.lock:
            self.busy = False
            self.goal = None
        if self.on_result:
            self.on_result(ok, text)

    def direct(self, tgt, speed_rad_s, label):
        """Straight joint move through the arm controller (no planner, no collision check)."""
        if self.act is None:
            return False, "control_msgs not available"
        if not self.act.server_is_ready():
            return False, "arm controller action not available (is the launch running?)"
        cur = self.current()
        if cur is None:
            return False, "no /joint_states yet"
        for k, j in enumerate(ARM):
            L = self.limits.get(j)
            if L and not (L["lower"] - 1e-6 <= tgt[k] <= L["upper"] + 1e-6):
                return False, "%s target %.2f deg outside the joint range [%.1f, %.1f]" % (
                    j, math.degrees(tgt[k]), math.degrees(L["lower"]), math.degrees(L["upper"]))
        if self.s.header:                                  # real driver: its trip speed is set from planning_velocity
            cap = min((L["velocity"] / 3.0 for L in self.limits.values()), default=speed_rad_s)
            speed_rad_s = min(speed_rad_s, cap)
        d = max(abs(a - b) for a, b in zip(tgt, cur))
        T = max(0.4, 1.5 * d / max(1e-3, speed_rad_s))       # 1.5 = room for accel / decel
        with self.lock:
            if self.busy:
                return False, "busy - previous move still running"
            self.busy = True
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(ARM)
        p = JointTrajectoryPoint()
        p.positions = [float(x) for x in tgt]
        p.velocities = [0.0] * 6
        p.time_from_start.sec = int(T)
        p.time_from_start.nanosec = int((T % 1) * 1e9)
        g.trajectory.points = [p]
        fut = self.act.send_goal_async(g)

        def accepted(f):
            gh = f.result()
            if gh is None or not gh.accepted:
                self._done(False, "%s: rejected by the controller (drives enabled?)" % label)
                return
            self.goal = gh
            gh.get_result_async().add_done_callback(
                lambda r: self._done(r.result() is not None and r.result().result.error_code == 0,
                                     "%s: %s" % (label, "done" if r.result() is not None and
                                                 r.result().result.error_code == 0 else
                                                 "FAILED %s" % (r.result().result.error_string
                                                                if r.result() else "no result"))))
        fut.add_done_callback(accepted)
        return True, "%s (%.1f s)" % (label, T)

    def planned(self, tgt, speed_scale, label):
        """MoveIt plan through the FERRO API (collision check + guard in the SDK)."""
        if self.move is None or not self.move.service_is_ready():
            return False, "/ferro/move_joints not available (FERRO API not running) - tick 'direct'"
        with self.lock:
            if self.busy:
                return False, "busy - previous move still running"
            self.busy = True
        req = MoveJoints.Request()
        req.positions = [float(x) for x in tgt]
        req.speed = float(speed_scale)
        req.planner = "ompl"
        req.relative = False
        fut = self.move.call_async(req)
        fut.add_done_callback(lambda f: self._done(
            bool(f.result() and f.result().success),
            "%s: %s" % (label, f.result().message if f.result() else "no reply")))
        return True, "%s: planning (MoveIt, collision-checked) ..." % label

    def stop(self):
        gh = self.goal
        if gh is not None:
            gh.cancel_goal_async()
        if self.api_stop.service_is_ready():
            self.api_stop.call_async(Trigger.Request())
        with self.lock:
            self.busy = False


class JogPanel(QtWidgets.QGroupBox):
    sig = QtCore.Signal(bool, str)

    def __init__(self, backend, status, parent=None):
        super().__init__("Jog  (joint - / +, keys, command)", parent)
        self.b, self.status = backend, status
        self.b.on_result = lambda ok, t: self.sig.emit(ok, t)
        self.sig.connect(self._result)
        self.b.on_warning = lambda t: self.sig.emit(not t.startswith("NOT FEASIBLE"), "MoveIt: " + t)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setSpacing(4)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("step"))
        self.step = QtWidgets.QComboBox()
        for s in STEPS:
            self.step.addItem("%g°" % s, s)
        self.step.setCurrentIndex(STEPS.index(5.0))
        row.addWidget(self.step)
        row.addWidget(QtWidgets.QLabel("speed"))
        self.speed = QtWidgets.QSpinBox()
        self.speed.setRange(1, 60)
        self.speed.setValue(10)
        self.speed.setSuffix(" °/s")
        row.addWidget(self.speed)
        lay.addLayout(row)

        self.c_keys = QtWidgets.QCheckBox("keyboard jog (+ key / - key, Space = stop)")
        self.c_keys.setToolTip("J1 Q/A   J2 W/S   J3 E/D   J4 R/F   J5 T/G   J6 Y/H")
        self.c_keys.setStyleSheet("font-size: 11px")
        lay.addWidget(self.c_keys)

        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(4)
        mono = QtGui.QFont("Monospace")
        mono.setStyleHint(QtGui.QFont.TypeWriter)
        self.val = []
        for i in range(6):
            grid.addWidget(QtWidgets.QLabel("J%d" % (i + 1)), i, 0)
            v = QtWidgets.QLabel("   -   ")
            v.setFont(mono)
            v.setMinimumWidth(64)
            v.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            self.val.append(v)
            grid.addWidget(v, i, 1)
            bm = QtWidgets.QPushButton("−  %s" % KEYS[i][1])
            bp = QtWidgets.QPushButton("+  %s" % KEYS[i][0])
            for btn in (bm, bp):
                btn.setMinimumWidth(50)
            bm.clicked.connect(lambda _=False, k=i: self.jog(k, -1))
            bp.clicked.connect(lambda _=False, k=i: self.jog(k, +1))
            grid.addWidget(bm, i, 2)
            grid.addWidget(bp, i, 3)
        lay.addLayout(grid)

        hint = QtWidgets.QLabel("command (deg): [j1..j6] | j3=45 | +j2=5 | zero | now   (Enter = GO)")
        hint.setWordWrap(True)
        hint.setStyleSheet("font-size: 11px; color: #9fb3c8")
        lay.addWidget(hint)
        self.cmd = QtWidgets.QLineEdit()
        self.cmd.setPlaceholderText("[0, -20, 60, 0, 60, 0]")
        self.cmd.returnPressed.connect(self.go)
        lay.addWidget(self.cmd)
        row = QtWidgets.QHBoxLayout()
        b_cur = QtWidgets.QPushButton("current")
        b_cur.setToolTip("put the current joint angles into the command line")
        b_cur.clicked.connect(self.fill_current)
        b_chk = QtWidgets.QPushButton("check")
        b_chk.setToolTip("range + singularity check, nothing moves")
        b_chk.clicked.connect(self.check)
        self.b_go = QtWidgets.QPushButton("GO")
        self.b_go.setStyleSheet("font-weight: 700; background: #1b5e20")
        self.b_go.clicked.connect(self.go)
        b_st = QtWidgets.QPushButton("stop")
        b_st.clicked.connect(self.stop)
        for w in (b_cur, b_chk, self.b_go, b_st):
            row.addWidget(w)
        lay.addLayout(row)
        self.c_direct = QtWidgets.QCheckBox("direct (no MoveIt, no collision check)")
        self.c_direct.setStyleSheet("font-size: 11px")
        lay.addWidget(self.c_direct)
        self.hist = []

        self.shortcuts = []
        for i, (kp, km) in enumerate(KEYS):
            for key, sgn in ((kp, +1), (km, -1)):
                sc = QtWidgets.QShortcut(QtGui.QKeySequence(key), self.window() or self)
                sc.setContext(QtCore.Qt.ApplicationShortcut)
                sc.activated.connect(lambda k=i, s=sgn: self._key(k, s))
                self.shortcuts.append(sc)
        sc = QtWidgets.QShortcut(QtGui.QKeySequence("Space"), self.window() or self)
        sc.setContext(QtCore.Qt.ApplicationShortcut)
        sc.activated.connect(lambda: self.stop() if self.c_keys.isChecked() else None)
        self.shortcuts.append(sc)

    # ---------------------------------------------------------------- helpers
    def say(self, ok, text):
        self.status.showMessage(("" if ok else "!! ") + text, 12000)
        print(("JOG  " if ok else "JOG !! ") + text, flush=True)

    def _result(self, ok, text):
        self.say(ok, text)

    def refresh(self, deg=True):
        cur = self.b.current()
        for i, v in enumerate(self.val):
            if cur is None:
                v.setText("-")
            else:
                v.setText("%8.2f%s" % ((math.degrees(cur[i]), "°") if deg else (cur[i], "")))
        self.b_go.setEnabled(not self.b.busy)

    def _key(self, k, sgn):
        if self.c_keys.isChecked() and not self.cmd.hasFocus():
            self.jog(k, sgn)

    # ---------------------------------------------------------------- actions
    def jog(self, k, sgn):
        cur = self.b.current()
        if cur is None:
            self.say(False, "no /joint_states yet")
            return
        step = math.radians(self.step.currentData())
        tgt = list(cur)
        tgt[k] += sgn * step
        L = self.b.limits.get(ARM[k])
        if L and not (L["lower"] + GUARD_RAD <= tgt[k] <= L["upper"] - GUARD_RAD):
            self.say(False, "J%d %+.1f°: would leave the joint range [%.1f, %.1f]" % (
                k + 1, sgn * self.step.currentData(), math.degrees(L["lower"]), math.degrees(L["upper"])))
            return
        g = self.b.get_guard()
        if g is not None and g.sigma(tgt) < g.warn_sigma:
            self.say(True, "note: near a singularity (%s) - fine for a joint jog" % ", ".join(g.kind(tgt)))
        ok, msg = self.b.direct(tgt, math.radians(self.speed.value()),
                                "J%d %+g° -> %.2f°" % (k + 1, sgn * self.step.currentData(), math.degrees(tgt[k])))
        if not ok:
            self.say(False, msg)

    def _target(self):
        cur = self.b.current()
        if cur is None:
            raise ValueError("no /joint_states yet")
        tgt_deg, what = parse_command(self.cmd.text(), [math.degrees(x) for x in cur])
        tgt, warns = self.b.check([math.radians(x) for x in tgt_deg])
        return tgt, warns, what

    def fill_current(self):
        cur = self.b.current()
        if cur is not None:
            self.cmd.setText("[" + ", ".join("%.2f" % math.degrees(x) for x in cur) + "]")

    def check(self):
        try:
            tgt, warns, _ = self._target()
        except ValueError as e:
            self.say(False, str(e))
            return
        self.say(not warns, "check -> [%s] deg: %s" % (", ".join("%.1f" % math.degrees(x) for x in tgt),
                                                        " | ".join(warns) if warns else "OK, no warnings"))

    def go(self):
        try:
            tgt, warns, what = self._target()
        except ValueError as e:
            self.say(False, str(e))
            return
        for w in warns:
            print("JOG GUARD: " + w, flush=True)
        label = "go %s [%s]" % (what, ", ".join("%.1f" % math.degrees(x) for x in tgt))
        if warns:
            label += "  (WARN: %s)" % " | ".join(warns)
        if self.c_direct.isChecked() or not (self.b.move and self.b.move.service_is_ready()):
            if not self.c_direct.isChecked():
                label += "  [API not running -> direct]"
            ok, msg = self.b.direct(tgt, math.radians(self.speed.value()), label)
        else:
            vmax = min((L["velocity"] for L in self.b.limits.values()), default=math.radians(60))
            ok, msg = self.b.planned(tgt, min(1.0, math.radians(self.speed.value()) / vmax), label)
        self.say(ok, msg)
        if ok:
            self.hist.append(self.cmd.text())

    def stop(self):
        self.b.stop()
        self.say(True, "stop: move cancelled")
