#!/usr/bin/env python3
"""
ferro_jog - collision-checked teach / jog panel for FERRO (mock, Gazebo, real arm, Isaac).

    ros2 run ferro_sdk ferro_jog

Unlike the joint_state_publisher sliders (a viewer only), every target here is checked by MoveIt
against self-collision, the floor and scene objects BEFORE anything moves:
  * joint sliders / spin boxes set a TARGET -> live green/red check + ghost in RViz -> "Move to target"
  * -/+ buttons jog one joint by the chosen step (planned, collision-checked)
  * Cartesian X/Y/Z/Rx/Ry/Rz jog in world or tool frame (straight lines)
  * named poses, gripper, speed, Enable / Disable / STOP
The target ghost is published on /ferro_jog/target_state (moveit_msgs/DisplayRobotState):
shown in the MoveIt RViz config as "JogTarget" (red links = collision).
"""
import math
import os
import sys
import threading
import time

try:                                      # same Qt as the monitor / rqt
    import PyQt5  # noqa: F401
    os.environ.setdefault("PYQTGRAPH_QT_LIB", "PyQt5")
except ImportError:
    pass
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

import rclpy
from moveit_msgs.msg import DisplayRobotState, ObjectColor
from std_msgs.msg import ColorRGBA

from ferro_sdk import Ferro

GREEN, RED, AMBER, GREY = "#43a047", "#e53935", "#fb8c00", "#90a4ae"


class Jog(QtWidgets.QMainWindow):
    sig_result = QtCore.Signal(str, bool, str)
    sig_check = QtCore.Signal(bool, str)

    def __init__(self, robot: Ferro):
        super().__init__()
        self.r = robot
        self.setWindowTitle("FERRO Jog / Teach")
        self.names = robot.group_joints()
        lim = robot.joint_limits()
        self.lim = [(lim.get(n, {}).get("lower", -math.pi), lim.get(n, {}).get("upper", math.pi)) for n in self.names]
        self.motion = None
        self.busy_label = ""
        self.target = list(robot.joints())
        self.editing = False
        self._last_edit = 0.0                     # time of the last user change to the target
        self._check_pending = None
        self._check_lock = threading.Lock()
        self.pub = robot.node.create_publisher(DisplayRobotState, "/ferro_jog/target_state", 1)
        self.sig_result.connect(self._on_result)
        self.sig_check.connect(self._on_check)
        self._build()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(100)
        self._sync_target()

    # ------------------------------------------------------------------ UI
    def _build(self):
        w = QtWidgets.QWidget()
        self.setCentralWidget(w)
        root = QtWidgets.QVBoxLayout(w)

        # top bar
        top = QtWidgets.QHBoxLayout()
        self.l_state = QtWidgets.QLabel("-")
        self.l_state.setStyleSheet("font-weight:600")
        top.addWidget(self.l_state, 1)
        for lab, fn in (("Enable", self.r.enable), ("Disable", self.r.disable)):
            b = QtWidgets.QPushButton(lab)
            b.clicked.connect(lambda _=False, f=fn, n=lab: self._async(n, f))
            top.addWidget(b)
        stop = QtWidgets.QPushButton("STOP")
        stop.setObjectName("stop")
        stop.setMinimumWidth(110)
        stop.clicked.connect(self._stop)
        top.addWidget(stop)
        root.addLayout(top)

        # speed
        sp = QtWidgets.QHBoxLayout()
        sp.addWidget(QtWidgets.QLabel("Speed"))
        self.speed = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed.setRange(1, 100)
        self.speed.setValue(int(self.r.default_speed * 100))
        self.l_speed = QtWidgets.QLabel()
        self.speed.valueChanged.connect(lambda v: self.l_speed.setText("%d %%" % v))
        self.l_speed.setText("%d %%" % self.speed.value())
        sp.addWidget(self.speed, 1)
        sp.addWidget(self.l_speed)
        root.addLayout(sp)

        # joints
        jb = QtWidgets.QGroupBox("Joints  (target is checked for collisions before moving)")
        g = QtWidgets.QGridLayout(jb)
        g.addWidget(QtWidgets.QLabel("step"), 0, 0)
        self.jstep = QtWidgets.QComboBox()
        self.jstep.addItems(["1°", "5°", "10°", "30°"])
        self.jstep.setCurrentIndex(1)
        g.addWidget(self.jstep, 0, 1)
        for c, h in enumerate(["", "", "actual", "target", "", "", ""]):
            if h:
                g.addWidget(QtWidgets.QLabel("<b>%s</b>" % h), 0, c)
        self.rows = []
        for i, n in enumerate(self.names):
            lo, hi = (math.degrees(v) for v in self.lim[i])
            lab = QtWidgets.QLabel(n)
            act = QtWidgets.QLabel("-")
            act.setMinimumWidth(70)
            sl = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            sl.setRange(int(lo * 10), int(hi * 10))
            sl.setMinimumWidth(260)
            spn = QtWidgets.QDoubleSpinBox()
            spn.setRange(lo, hi)
            spn.setDecimals(1)
            spn.setSuffix(" °")
            minus, plus = QtWidgets.QPushButton("−"), QtWidgets.QPushButton("+")
            for b in (minus, plus):
                b.setFixedWidth(38)
            sl.valueChanged.connect(lambda v, k=i: self._set_target(k, v / 10.0, src="slider"))
            spn.valueChanged.connect(lambda v, k=i: self._set_target(k, v, src="spin"))
            minus.clicked.connect(lambda _=False, k=i: self._jog_joint(k, -1))
            plus.clicked.connect(lambda _=False, k=i: self._jog_joint(k, +1))
            r = i + 1
            g.addWidget(lab, r, 0)
            g.addWidget(minus, r, 1)
            g.addWidget(act, r, 2)
            g.addWidget(spn, r, 3)
            g.addWidget(sl, r, 4)
            g.addWidget(plus, r, 5)
            self.rows.append((act, sl, spn))
        row = QtWidgets.QHBoxLayout()
        self.l_check = QtWidgets.QLabel("target: -")
        self.l_check.setWordWrap(True)
        row.addWidget(self.l_check, 1)
        b_sync = QtWidgets.QPushButton("Target = actual")
        b_sync.clicked.connect(self._sync_target)
        self.b_go = QtWidgets.QPushButton("Move to target")
        self.b_go.setObjectName("go")
        self.b_go.clicked.connect(self._go_target)
        row.addWidget(b_sync)
        row.addWidget(self.b_go)
        g.addLayout(row, len(self.names) + 1, 0, 1, 6)
        root.addWidget(jb)

        # cartesian
        cb = QtWidgets.QGroupBox("TCP (straight-line jog)")
        cg = QtWidgets.QGridLayout(cb)
        self.frame = QtWidgets.QComboBox()
        self.frame.addItems(["world", "tool"])
        self.cstep = QtWidgets.QComboBox()
        self.cstep.addItems(["1 mm", "5 mm", "10 mm", "50 mm", "100 mm"])
        self.cstep.setCurrentIndex(2)
        self.rstep = QtWidgets.QComboBox()
        self.rstep.addItems(["1°", "5°", "15°", "45°"])
        self.rstep.setCurrentIndex(1)
        cg.addWidget(QtWidgets.QLabel("frame"), 0, 0)
        cg.addWidget(self.frame, 0, 1)
        cg.addWidget(QtWidgets.QLabel("step"), 0, 2)
        cg.addWidget(self.cstep, 0, 3)
        cg.addWidget(QtWidgets.QLabel("rot step"), 0, 4)
        cg.addWidget(self.rstep, 0, 5)
        for col, ax in enumerate(("X", "Y", "Z", "Rx", "Ry", "Rz")):
            for rowi, sgn in ((1, -1), (2, +1)):
                b = QtWidgets.QPushButton("%s %s" % (ax, "−" if sgn < 0 else "+"))
                b.clicked.connect(lambda _=False, a=ax, s=sgn: self._jog_cart(a, s))
                cg.addWidget(b, rowi, col)
        self.l_tcp = QtWidgets.QLabel("-")
        self.l_tcp.setStyleSheet("font-family: monospace")
        cg.addWidget(self.l_tcp, 3, 0, 1, 6)
        root.addWidget(cb)

        # poses + gripper
        pb = QtWidgets.QHBoxLayout()
        self.poses = QtWidgets.QComboBox()
        self.poses.addItems(sorted(self.r.named_poses()))
        b = QtWidgets.QPushButton("Go to pose")
        b.clicked.connect(lambda: self._async("pose " + self.poses.currentText(),
                                              lambda: self.r.move_named(self.poses.currentText(), speed=self._spd())))
        pb.addWidget(QtWidgets.QLabel("Named pose"))
        pb.addWidget(self.poses, 1)
        pb.addWidget(b)
        if self.r.has_gripper:
            pb.addSpacing(20)
            pb.addWidget(QtWidgets.QLabel("Gripper"))
            for lab in ("open", "close"):
                gb = QtWidgets.QPushButton(lab.capitalize())
                gb.clicked.connect(lambda _=False, c=lab: self._async("gripper " + c, lambda: self.r.gripper(c)))
                pb.addWidget(gb)
        root.addLayout(pb)
        self.status = self.statusBar()

    # ------------------------------------------------------------------ helpers
    def _spd(self):
        return self.speed.value() / 100.0

    def _busy(self):
        return self.motion is not None and self.motion.is_alive()

    def _async(self, label, fn):
        if self._busy():
            self.status.showMessage("busy: %s - wait or press STOP" % self.busy_label, 4000)
            return

        def run():
            try:
                r = fn()
                self.sig_result.emit(label, bool(r), getattr(r, "message", str(r)))
            except Exception as e:  # noqa: BLE001
                self.sig_result.emit(label, False, str(e))
        self.busy_label = label
        self.status.showMessage("%s ..." % label)
        self.motion = threading.Thread(target=run, daemon=True)
        self.motion.start()

    def _on_result(self, label, ok, msg):
        self.status.showMessage(("✔ " if ok else "✖ ") + "%s: %s" % (label, msg), 8000)
        self._sync_target()

    def _stop(self):
        r = self.r.estop() if self.r.is_real else self.r.stop()
        self.status.showMessage("STOP: %s" % r.message, 8000)

    # ------------------------------------------------------------------ joint target
    def _sync_target(self):
        q = self.r.joints()
        if any(math.isnan(v) for v in q):
            return
        self.target = list(q)
        self._write_rows()
        self._schedule_check()

    def _write_rows(self):
        for i, (act, sl, spn) in enumerate(self.rows):
            for wdg in (sl, spn):
                wdg.blockSignals(True)
            sl.setValue(int(round(math.degrees(self.target[i]) * 10)))
            spn.setValue(math.degrees(self.target[i]))
            for wdg in (sl, spn):
                wdg.blockSignals(False)

    def _set_target(self, k, deg, src):
        self._last_edit = time.time()
        self.target[k] = math.radians(deg)
        act, sl, spn = self.rows[k]
        other = spn if src == "slider" else sl
        other.blockSignals(True)
        other.setValue(deg if src == "slider" else int(round(deg * 10)))
        other.blockSignals(False)
        self._schedule_check()

    def _schedule_check(self):
        self._check_pending = list(self.target)
        threading.Thread(target=self._check_worker, daemon=True).start()

    def _check_worker(self):
        if not self._check_lock.acquire(blocking=False):
            return                                   # the running check picks up the newest target
        try:
            while self._check_pending is not None:
                q, self._check_pending = self._check_pending, None
                try:
                    ok, pairs = self.r.check_state(q)
                    self._publish_ghost(q, pairs)
                    txt = "free" if ok else "COLLISION: " + ", ".join("%s ↔ %s" % p for p in pairs[:4])
                    if not ok and not pairs:
                        txt = "invalid (joint limits / constraints)"
                    self.sig_check.emit(ok, txt)
                except Exception as e:  # noqa: BLE001
                    self.sig_check.emit(False, "check unavailable: %s" % e)
                time.sleep(0.05)
        finally:
            self._check_lock.release()

    def _on_check(self, ok, txt):
        self.l_check.setText("target: " + txt)
        self.l_check.setStyleSheet("color:%s; font-weight:600" % (GREEN if ok else RED))
        self.b_go.setEnabled(ok)

    def _publish_ghost(self, q, pairs):
        m = DisplayRobotState()
        m.state = self.r._current_robot_state(q)
        bad = {b for p in pairs for b in p}
        for link in bad:
            m.highlight_links.append(ObjectColor(id=link, color=ColorRGBA(r=0.9, g=0.1, b=0.1, a=0.9)))
        self.pub.publish(m)

    def _go_target(self):
        q = list(self.target)
        self._async("move to target", lambda: self.r.move_joints(q, speed=self._spd()))

    def _jog_joint(self, k, sgn):
        step = math.radians(float(self.jstep.currentText().rstrip("°")))
        q = list(self.r.joints())
        q[k] = min(max(q[k] + sgn * step, self.lim[k][0]), self.lim[k][1])
        ok, pairs = self.r.check_state(q)
        if not ok:
            self.status.showMessage("✖ %s %+g°: would collide (%s)" % (
                self.names[k], sgn * math.degrees(step), ", ".join("%s↔%s" % p for p in pairs[:3])), 6000)
            return

        def run():
            r = self.r.move_joints(q, speed=self._spd(), planner="ptp")
            return r if r else self.r.move_joints(q, speed=self._spd(), planner="ompl")
        self._async("%s %+g°" % (self.names[k], sgn * math.degrees(step)), run)

    def _jog_cart(self, ax, sgn):
        d = float(self.cstep.currentText().split()[0]) / 1000.0
        a = math.radians(float(self.rstep.currentText().rstrip("°")))
        kw = {"X": ("dx", d), "Y": ("dy", d), "Z": ("dz", d), "Rx": ("droll", a), "Ry": ("dpitch", a),
              "Rz": ("dyaw", a)}[ax]
        frame = self.frame.currentText()
        self._async("%s %s %s" % (frame, ax, "+" if sgn > 0 else "−"),
                    lambda: self.r.move_relative(**{kw[0]: sgn * kw[1]}, frame=frame, linear=True, speed=self._spd()))

    # ------------------------------------------------------------------ refresh
    def _tick(self):
        q = self.r.joints()
        # target follows the robot (moved by MoveIt / CLI / API) unless the user edited it in the last 3 s
        if (time.time() - self._last_edit > 3.0 and not any(math.isnan(v) for v in q)
                and max(abs(a - b) for a, b in zip(q, self.target)) > math.radians(0.2)):
            self._sync_target()
        for i, (act, sl, spn) in enumerate(self.rows):
            act.setText("-" if math.isnan(q[i]) else "%.1f°" % math.degrees(q[i]))
        p = self.r.tcp_pose(timeout=0.0)
        if p is not None:
            rr, pp, yy = (math.degrees(v) for v in p.rpy)
            self.l_tcp.setText("TCP  x %8.1f  y %8.1f  z %8.1f mm   rpy %7.1f %7.1f %7.1f °" % (
                p.x * 1000, p.y * 1000, p.z * 1000, rr, pp, yy))
        mode = "REAL ARM" if self.r.is_real else "simulation"
        state = "busy: " + self.busy_label if self._busy() else ("ready" if self.r.ready else "DISABLED - press Enable")
        self.l_state.setText("%s  |  %s" % (mode, state))
        self.l_state.setStyleSheet("font-weight:600; color:%s" % (
            AMBER if self._busy() else (GREEN if self.r.ready else RED)))


def style(app):
    app.setStyle("Fusion")
    app.setStyleSheet("""
        QPushButton { padding: 5px 10px; }
        QPushButton#stop { background: #c62828; color: white; font-weight: 700; font-size: 15px; }
        QPushButton#go { background: #1565c0; color: white; font-weight: 600; }
        QPushButton#go:disabled { background: #90a4ae; }
        QGroupBox { font-weight: 600; }
    """)


def main():
    rclpy.init(args=sys.argv)
    robot = Ferro()
    app = QtWidgets.QApplication(sys.argv[:1])
    style(app)
    w = Jog(robot)
    w.resize(820, 640)
    w.show()
    if os.environ.get("FERRO_JOG_SCREENSHOT"):                # used by the automated test
        QtCore.QTimer.singleShot(int(float(os.environ.get("FERRO_JOG_AFTER", "5")) * 1000),
                                 lambda: (w.grab().save(os.environ["FERRO_JOG_SCREENSHOT"]), app.quit()))
    rc = app.exec() if hasattr(app, "exec") else app.exec_()
    robot.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
