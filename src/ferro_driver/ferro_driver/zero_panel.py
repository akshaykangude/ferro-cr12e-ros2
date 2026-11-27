"""
ferro_zero_panel - move the real arm joint by joint, slowly, with - / + / "toward 0" buttons.

  ros2 run ferro_driver ferro_zero_panel

* one joint at a time, at most 10 deg per click, at 1..5 deg/s (straight joint move, no planner)
* "toward 0" steps to the NEAREST zero of that joint (a multiple of 360 deg): J3 at -238.6 deg goes to
  -360 deg (121 deg away), not the long way round to 0 deg
* every target must lie inside the session window (0.5 deg guard); all other layers still enforce it
* E-STOP = quick stop + disable all drives.   Stop = cancel the move, drives keep holding.
"""
import math
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets

STEPS = [0.5, 1.0, 2.0, 5.0, 10.0]
GUARD = math.radians(0.5)


def nearest_zero(q):
    return round(q / (2 * math.pi)) * 2 * math.pi


class Panel(QtWidgets.QWidget):
    def __init__(self, robot):
        super().__init__()
        self.r = robot
        self.names = robot.group_joints()
        self.lim = robot.joint_limits()
        self.motion = None
        self.motion_info = ""
        self.setWindowTitle("FERRO - joint to zero (slow)")
        f = self.font()
        f.setPointSize(11)
        self.setFont(f)
        lay = QtWidgets.QVBoxLayout(self)

        # ---- top: state + enable / disable / stop / e-stop
        top = QtWidgets.QHBoxLayout()
        self.state = QtWidgets.QLabel("...")
        self.state.setMinimumWidth(380)
        top.addWidget(self.state, 1)
        self.b_en = QtWidgets.QPushButton("Enable drives")
        self.b_dis = QtWidgets.QPushButton("Disable drives")
        self.b_stop = QtWidgets.QPushButton("Stop move")
        self.b_estop = QtWidgets.QPushButton("E-STOP")
        self.b_estop.setStyleSheet("background:#c62828;color:white;font-weight:bold;padding:6px 18px")
        for b in (self.b_en, self.b_dis, self.b_stop, self.b_estop):
            top.addWidget(b)
        self.b_en.clicked.connect(self.enable)
        self.b_dis.clicked.connect(lambda: self.log("disable: %s" % self.r.disable().message))
        self.b_stop.clicked.connect(self.stop)
        self.b_estop.clicked.connect(self.estop)
        lay.addLayout(top)

        # ---- settings
        st = QtWidgets.QHBoxLayout()
        st.addWidget(QtWidgets.QLabel("Step per click:"))
        self.step = QtWidgets.QComboBox()
        for s in STEPS:
            self.step.addItem("%g deg" % s, s)
        self.step.setCurrentIndex(STEPS.index(2.0))
        st.addWidget(self.step)
        st.addSpacing(20)
        st.addWidget(QtWidgets.QLabel("Speed:"))
        self.speed = QtWidgets.QSpinBox()
        self.speed.setRange(1, 5)
        self.speed.setValue(3)
        self.speed.setSuffix(" deg/s")
        st.addWidget(self.speed)
        st.addStretch(1)
        lay.addLayout(st)

        # ---- joint table
        g = QtWidgets.QGridLayout()
        heads = ["Joint", "Now [deg]", "Zero target", "To go", "Window [deg]", "Torque %", "", "", ""]
        for c, h in enumerate(heads):
            lb = QtWidgets.QLabel("<b>%s</b>" % h)
            g.addWidget(lb, 0, c)
        self.rows = []
        mono = QtGui.QFont("Monospace")
        mono.setStyleHint(QtGui.QFont.TypeWriter)
        for i, n in enumerate(self.names):
            lo, hi = self.lim[n]["lower"], self.lim[n]["upper"]
            w = {
                "now": QtWidgets.QLabel("-"), "zero": QtWidgets.QLabel("-"), "togo": QtWidgets.QLabel("-"),
                "win": QtWidgets.QLabel("%.1f ... %.1f" % (math.degrees(lo), math.degrees(hi))),
                "tq": QtWidgets.QLabel("-"),
                "minus": QtWidgets.QPushButton("  -  "), "plus": QtWidgets.QPushButton("  +  "),
                "zero_b": QtWidgets.QPushButton("toward 0"),
            }
            for k in ("now", "zero", "togo", "tq"):
                w[k].setFont(mono)
            g.addWidget(QtWidgets.QLabel("J%d" % (i + 1)), i + 1, 0)
            for c, k in enumerate(["now", "zero", "togo", "win", "tq", "minus", "plus", "zero_b"]):
                g.addWidget(w[k], i + 1, c + 1)
            w["minus"].clicked.connect(lambda _, i=i: self.step_joint(i, -1))
            w["plus"].clicked.connect(lambda _, i=i: self.step_joint(i, +1))
            w["zero_b"].clicked.connect(lambda _, i=i: self.toward_zero(i))
            self.rows.append(w)
        lay.addLayout(g)

        self.out = QtWidgets.QPlainTextEdit()
        self.out.setReadOnly(True)
        self.out.setMaximumBlockCount(500)
        self.out.setMinimumHeight(160)
        lay.addWidget(self.out)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)
        self.log("ready. Window per joint is the session window. Watch the ARM, not RViz.")

    # ---------------------------------------------------------------- helpers
    def log(self, s):
        line = "%s  %s" % (time.strftime("%H:%M:%S"), s)
        self.out.appendPlainText(line)
        print(line, flush=True)

    def moving(self):
        return self.motion is not None and not self.motion.done()

    def refresh(self):
        q = self.r.joints()
        ds = self.r.drive_states()
        by = {d.joint: d for d in ds.drives} if ds else {}
        armed = bool(ds and ds.armed) if self.r.is_real else True
        msg = ds.message if ds else "simulation"
        self.state.setText("<b>%s</b>  |  %s%s" % (
            "ENABLED" if armed else "DISABLED", msg, "  |  MOVING" if self.moving() else ""))
        busy = self.moving() or not armed
        for i, n in enumerate(self.names):
            w = self.rows[i]
            qi = q[i]
            if math.isfinite(qi):
                z = nearest_zero(qi)
                w["now"].setText("%9.2f" % math.degrees(qi))
                w["zero"].setText("%7.1f" % math.degrees(z))
                w["togo"].setText("%+8.2f" % math.degrees(z - qi))
            d = by.get(n)
            w["tq"].setText("%6.1f" % d.torque_percent if d else "-")
            for k in ("minus", "plus", "zero_b"):
                w[k].setEnabled(not busy)
        self.b_en.setEnabled(not armed)
        self.b_dis.setEnabled(armed and not self.moving())
        if self.motion is not None and self.motion.done():
            res = self.motion.result(0)
            i, tgt = self.motion_info
            err = math.degrees(self.r.joints()[i] - tgt)
            self.log("J%d %s: now %.2f deg (error %.3f deg)" % (
                i + 1, "done" if res else "FAILED: %s" % (res.message if res else "?"),
                math.degrees(self.r.joints()[i]), err))
            self.motion = None

    def move_to(self, i, target):
        n = self.names[i]
        lo, hi = self.lim[n]["lower"], self.lim[n]["upper"]
        if not (lo + GUARD <= target <= hi - GUARD):
            self.log("J%d: target %.2f deg is outside the window [%.1f, %.1f] - refused"
                     % (i + 1, math.degrees(target), math.degrees(lo), math.degrees(hi)))
            return
        q = self.r.joints()
        d = abs(target - q[i])
        if d < math.radians(0.05):
            self.log("J%d: already there" % (i + 1))
            return
        v = min(math.radians(self.speed.value()), self.lim[n]["velocity"])
        T = max(1.0, 1.5 * d / (0.8 * v))
        tgt = list(q)
        tgt[i] = target
        try:
            self.motion = self.r.execute_joint_trajectory([tgt], [T], velocities=[[0.0] * len(tgt)], wait=False)
        except ValueError as e:
            self.log("refused: %s" % e)
            return
        self.motion_info = (i, target)
        self.log("J%d: %.2f -> %.2f deg (%+.2f) in %.1f s" % (
            i + 1, math.degrees(q[i]), math.degrees(target), math.degrees(target - q[i]), T))

    # ---------------------------------------------------------------- buttons
    def step_joint(self, i, sign):
        s = math.radians(self.step.currentData())
        self.move_to(i, self.r.joints()[i] + sign * s)

    def toward_zero(self, i):
        q = self.r.joints()[i]
        z = nearest_zero(q)
        s = math.radians(self.step.currentData())
        d = max(-s, min(s, z - q))
        self.move_to(i, q + d)

    def enable(self):
        if QtWidgets.QMessageBox.question(
                self, "Enable drives", "Enable all drives?\nThe brakes release and the arm holds its pose.\n"
                "Keep the E-stop in reach.") != QtWidgets.QMessageBox.Yes:
            return
        self.log("enable: %s" % self.r.enable().message)

    def stop(self):
        self.r.stop()
        self.log("move cancelled - drives hold position")

    def estop(self):
        self.r.estop()
        self.log("E-STOP: quick stop + all drives disabled")

    def closeEvent(self, ev):
        if self.moving():
            self.r.stop()
        ev.accept()


def main():
    from ferro_sdk import Ferro
    app = QtWidgets.QApplication(sys.argv)
    print("connecting ...", flush=True)
    robot = Ferro(connect_timeout=20.0)
    end = time.time() + 5.0
    while robot.drive_states() is None and robot.is_real and time.time() < end:
        time.sleep(0.05)
    lim = robot.joint_limits()
    wide = [n for n in robot.group_joints() if lim[n]["upper"] - lim[n]["lower"] > math.radians(400)]
    if wide and "--no-window-check" not in sys.argv:
        print("REFUSING: no session window loaded (%s). Use ferro_session capture + the session launch." % wide)
        return 2
    w = Panel(robot)
    w.resize(1100, 560)
    w.show()
    rc = app.exec_()
    robot.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
