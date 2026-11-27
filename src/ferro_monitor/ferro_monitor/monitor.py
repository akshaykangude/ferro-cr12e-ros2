#!/usr/bin/env python3
"""
ferro_monitor - live status + plots for the FERRO arm (real robot, Gazebo, mock, Isaac).

    ros2 run ferro_monitor ferro_monitor
    ros2 run ferro_monitor ferro_monitor --ros-args -p window:=30.0 -p deg:=true
    ros2 run ferro_monitor ferro_monitor --ros-args -p "signals:=[position, velocity, acceleration, jerk, current]"

Sources (whatever exists is used):
  /joint_states                       position, velocity, effort        (every mode)
  /ferro_driver/drive_states          torque %, current, DC voltage, temperature, statusword,
                                      fault, command, following error  (real robot)
  /arm_controller/controller_state    reference + error                 (sim / mock / real)
Derived on the fly: acceleration, deceleration (braking part of the acceleration), jerk.

Pick joints and signals on the left; every selected signal gets its own plot.
Jog box (left, top): - / + per joint (or keys Q/A W/S E/D R/F T/G Y/H), and a command line for a joint array
in degrees, e.g. [0, -20, 60, 0, 60, 0]  (see ferro_monitor/jog_panel.py).
Buttons call the real driver services (/ferro_driver/enable, disable, stop, fault_reset).
"""
import csv
import math
import os
import sys
import threading
import time
from collections import deque

try:                                      # prefer the Qt that ROS (rqt) already ships
    import PyQt5  # noqa: F401
    os.environ.setdefault("PYQTGRAPH_QT_LIB", "PyQt5")
except ImportError:
    pass
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

try:
    from ferro_msgs.msg import DriveStates
except ImportError:
    DriveStates = None
try:
    from control_msgs.msg import JointTrajectoryControllerState
except ImportError:
    JointTrajectoryControllerState = None
from ferro_monitor.jog_panel import JogBackend, JogPanel

HIST = 60000
COLORS = ["#4FC3F7", "#FFB74D", "#81C784", "#E57373", "#BA68C8", "#FFF176",
          "#4DB6AC", "#F06292", "#A1887F", "#90A4AE"]
# key: (label, unit_rad, unit_deg, angular?)
SIGNALS = {
    "position": ("Position", "rad", "deg", True),
    "velocity": ("Velocity", "rad/s", "deg/s", True),
    "acceleration": ("Acceleration", "rad/s²", "deg/s²", True),
    "deceleration": ("Deceleration (braking)", "rad/s²", "deg/s²", True),
    "jerk": ("Jerk", "rad/s³", "deg/s³", True),
    "effort": ("Torque / effort", "N·m", "N·m", False),
    "torque_percent": ("Torque % rated", "%", "%", False),
    "current": ("Current", "% rated", "% rated", False),
    "dc_voltage": ("DC bus voltage", "V", "V", False),
    "command": ("Command (reference)", "rad", "deg", True),
    "following_error": ("Following error", "rad", "deg", True),
    "temperature": ("Temperature", "°C", "°C", False),
}
DEFAULT_SIGNALS = ("position", "velocity", "effort")


class Series:
    def __init__(self):
        self.t = deque(maxlen=HIST)
        self.v = deque(maxlen=HIST)

    def add(self, t, v):
        if v is None or (isinstance(v, float) and math.isnan(v)):
            return
        self.t.append(t)
        self.v.append(v)


class Deriv:
    """velocity -> acceleration -> jerk with time-constant low-pass filters (robust to jitter)."""

    def __init__(self):
        self.t = None
        self.p = None
        self.v = 0.0
        self.a = 0.0
        self.j = 0.0

    def update(self, t, p, v_meas):
        if self.t is None:
            self.t, self.p = t, p
            self.v = v_meas if v_meas is not None else 0.0
            return self.v, 0.0, 0.0
        dt = t - self.t
        if dt <= 1e-5:
            return self.v, self.a, self.j
        v_new = v_meas if v_meas is not None else (p - self.p) / dt
        k = min(1.0, dt / 0.015)
        v = self.v + k * (v_new - self.v)
        a_new = (v - self.v) / dt
        k = min(1.0, dt / 0.04)
        a = self.a + k * (a_new - self.a)
        j_new = (a - self.a) / dt
        k = min(1.0, dt / 0.08)
        self.j += k * (j_new - self.j)
        self.t, self.p, self.v, self.a = t, p, v, a
        return self.v, self.a, self.j


class Store:
    def __init__(self):
        self.lock = threading.Lock()
        self.data = {}                 # (joint, signal) -> Series
        self.deriv = {}
        self.joints = []
        self.drive = {}                # joint -> DriveState
        self.header = {}
        self.t0 = time.monotonic()
        self.last = {}                 # joint -> {signal: value}
        self.rates = {"joint_states": deque(maxlen=50), "drive_states": deque(maxlen=50)}

    def put(self, joint, sig, t, v):
        s = self.data.get((joint, sig))
        if s is None:
            s = self.data[(joint, sig)] = Series()
        s.add(t, v)
        self.last.setdefault(joint, {})[sig] = v

    def hz(self, key):
        r = self.rates[key]
        return (len(r) - 1) / (r[-1] - r[0]) if len(r) > 2 and r[-1] > r[0] else 0.0


class MonitorNode(Node):
    def __init__(self, store):
        super().__init__("ferro_monitor")
        self.s = store
        self.declare_parameter("window", 20.0)
        self.declare_parameter("deg", True)
        self.declare_parameter("controller", "arm_controller")
        self.declare_parameter("driver", "/ferro_driver")
        self.declare_parameter("signals", list(DEFAULT_SIGNALS))
        self.create_subscription(JointState, "/joint_states", self.on_js, qos_profile_sensor_data)
        if DriveStates is not None:
            self.create_subscription(DriveStates, self.get_parameter("driver").value + "/drive_states",
                                     self.on_ds, 10)
        if JointTrajectoryControllerState is not None:
            self.create_subscription(JointTrajectoryControllerState,
                                     "/%s/controller_state" % self.get_parameter("controller").value,
                                     self.on_cs, 10)
        drv = self.get_parameter("driver").value
        self.cli = {n: self.create_client(Trigger, "%s/%s" % (drv, n))
                    for n in ("enable", "disable", "stop", "fault_reset", "calibrate_zero")}
        self.have_drive = False
        self.jog = JogBackend(self, store, self.get_parameter("controller").value)

    def now(self):
        return time.monotonic() - self.s.t0

    def on_js(self, m):
        t = self.now()
        with self.s.lock:
            self.s.rates["joint_states"].append(time.monotonic())
            for i, n in enumerate(m.name):
                if n not in self.s.joints:
                    self.s.joints.append(n)
                p = m.position[i] if i < len(m.position) else None
                v = m.velocity[i] if i < len(m.velocity) else None
                e = m.effort[i] if i < len(m.effort) else None
                if p is None:
                    continue
                d = self.s.deriv.setdefault(n, Deriv())
                vf, a, j = d.update(t, p, v)
                self.s.put(n, "position", t, p)
                self.s.put(n, "velocity", t, v if v is not None else vf)
                self.s.put(n, "acceleration", t, a)
                self.s.put(n, "deceleration", t, abs(a) if a * vf < 0 else 0.0)
                self.s.put(n, "jerk", t, j)
                if e is not None and not self.have_drive:
                    self.s.put(n, "effort", t, e)

    def on_ds(self, m):
        t = self.now()
        self.have_drive = True
        with self.s.lock:
            self.s.rates["drive_states"].append(time.monotonic())
            self.s.header = {"armed": m.armed, "calibrated": m.calibrated, "loop_hz": m.loop_hz,
                             "message": m.message}
            for d in m.drives:
                self.s.drive[d.joint] = d
                for sig in ("torque_percent", "current", "dc_voltage", "temperature", "command",
                            "following_error"):
                    self.s.put(d.joint, sig, t, float(getattr(d, sig)))
                self.s.put(d.joint, "effort", t, float(d.torque))

    def on_cs(self, m):
        if self.have_drive:
            return
        t = self.now()
        with self.s.lock:
            for i, n in enumerate(m.joint_names):
                if i < len(m.reference.positions):
                    self.s.put(n, "command", t, m.reference.positions[i])
                if i < len(m.error.positions):
                    self.s.put(n, "following_error", t, m.error.positions[i])

    def call(self, name, cb):
        c = self.cli[name]
        if not c.service_is_ready():
            cb(False, "%s not available (real driver not running?)" % c.srv_name)
            return
        fut = c.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: cb(f.result().success, f.result().message) if f.result()
                              else cb(False, "no reply"))


# ============================================================================ GUI
class Window(QtWidgets.QMainWindow):
    sig_msg = QtCore.Signal(bool, str)

    def __init__(self, node, store):
        super().__init__()
        self.node, self.s = node, store
        self.setWindowTitle("FERRO Monitor")
        self.resize(1500, 920)
        self.deg = bool(node.get_parameter("deg").value)
        self.window = float(node.get_parameter("window").value)
        self.paused = False
        self.plots = {}
        self.curves = {}
        self.joint_boxes = {}
        self.sig_boxes = {}
        self.sig_msg.connect(self._show_result)
        self._build()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)

    # ------------------------------------------------------------------ layout
    def _build(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QHBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)

        side = QtWidgets.QVBoxLayout()
        side_w = QtWidgets.QWidget()
        side_w.setLayout(side)
        side_scroll = QtWidgets.QScrollArea()            # jog box + lists can be taller than the window
        side_scroll.setWidget(side_w)
        side_scroll.setWidgetResizable(True)
        side_scroll.setFixedWidth(360)
        side_scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        side_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        root.addWidget(side_scroll)

        # robot buttons
        box = QtWidgets.QGroupBox("Robot (real driver)")
        g = QtWidgets.QGridLayout(box)
        self.b_stop = QtWidgets.QPushButton("STOP")
        self.b_stop.setObjectName("stop")
        self.b_stop.setMinimumHeight(48)
        self.b_stop.clicked.connect(lambda: self._call("stop"))
        g.addWidget(self.b_stop, 0, 0, 1, 2)
        for i, (name, lab) in enumerate([("enable", "Enable all"), ("disable", "Disable all"),
                                         ("fault_reset", "Fault reset"), ("calibrate_zero", "Calibrate 0…")]):
            b = QtWidgets.QPushButton(lab)
            b.clicked.connect(lambda _=False, n=name: self._call(n))
            g.addWidget(b, 1 + i // 2, i % 2)
        self.l_head = QtWidgets.QLabel("driver: -")
        self.l_head.setWordWrap(True)
        g.addWidget(self.l_head, 3, 0, 1, 2)
        side.addWidget(box)

        # jog: - / + per joint, keyboard, joint-array command
        self.status = self.statusBar()
        self.jog = JogPanel(self.node.jog, self.status)
        side.addWidget(self.jog)

        # joints
        self.jbox = QtWidgets.QGroupBox("Joints")
        self.jlay = QtWidgets.QVBoxLayout(self.jbox)
        row = QtWidgets.QHBoxLayout()
        for lab, val in (("all", True), ("none", False)):
            b = QtWidgets.QPushButton(lab)
            b.clicked.connect(lambda _=False, v=val: [c.setChecked(v) for c in self.joint_boxes.values()])
            row.addWidget(b)
        self.jlay.addLayout(row)
        side.addWidget(self.jbox)

        # signals
        sbox = QtWidgets.QGroupBox("Signals")
        sl = QtWidgets.QVBoxLayout(sbox)
        for k, (lab, *_r) in SIGNALS.items():
            c = QtWidgets.QCheckBox(lab)
            c.setChecked(k in list(self.node.get_parameter("signals").value))
            c.toggled.connect(self._rebuild_plots)
            self.sig_boxes[k] = c
            sl.addWidget(c)
        side.addWidget(sbox)

        # view options
        obox = QtWidgets.QGroupBox("View")
        ol = QtWidgets.QFormLayout(obox)
        self.c_deg = QtWidgets.QCheckBox("degrees")
        self.c_deg.setChecked(self.deg)
        self.c_deg.toggled.connect(self._units)
        ol.addRow(self.c_deg)
        self.sp_win = QtWidgets.QDoubleSpinBox()
        self.sp_win.setRange(2, 600)
        self.sp_win.setValue(self.window)
        self.sp_win.setSuffix(" s")
        self.sp_win.valueChanged.connect(lambda v: setattr(self, "window", v))
        ol.addRow("time window", self.sp_win)
        row = QtWidgets.QHBoxLayout()
        self.b_pause = QtWidgets.QPushButton("Pause")
        self.b_pause.setCheckable(True)
        self.b_pause.toggled.connect(lambda v: setattr(self, "paused", v))
        b_clear = QtWidgets.QPushButton("Clear")
        b_clear.clicked.connect(self._clear)
        b_csv = QtWidgets.QPushButton("CSV…")
        b_csv.clicked.connect(self._csv)
        for b in (self.b_pause, b_clear, b_csv):
            row.addWidget(b)
        ol.addRow(row)
        side.addWidget(obox)
        side.addStretch(1)

        # right side: plots + table
        split = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        root.addWidget(split, 1)
        self.glw = pg.GraphicsLayoutWidget()
        split.addWidget(self.glw)
        self.table = QtWidgets.QTableWidget(0, 13)
        self.table.setHorizontalHeaderLabels(
            ["joint", "bus", "state", "fault / alarm", "pos", "vel", "acc", "jerk", "torque N·m",
             "torque %", "current", "V dc", "follow err"])
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        split.addWidget(self.table)
        split.setSizes([680, 240])
        self.status = self.statusBar()
        self._rebuild_plots()

    # ------------------------------------------------------------------ helpers
    def _units(self, v):
        self.deg = v
        self._rebuild_plots()

    def _clear(self):
        with self.s.lock:
            for ser in self.s.data.values():
                ser.t.clear()
                ser.v.clear()

    def _call(self, name):
        if name == "calibrate_zero":
            r = QtWidgets.QMessageBox.question(
                self, "Calibrate zero",
                "Store the CURRENT pose as the calibration pose (default: all joints 0 = arm straight up)?\n"
                "Only do this when the arm really stands in that pose.")
            if r != QtWidgets.QMessageBox.Yes:
                return
        self.status.showMessage("calling %s ..." % name)
        self.node.call(name, lambda ok, msg: self.sig_msg.emit(ok, "%s: %s" % (name, msg)))

    def _show_result(self, ok, msg):
        self.status.showMessage(("OK  " if ok else "FAILED  ") + msg, 15000)

    def _sel_joints(self):
        return [j for j, c in self.joint_boxes.items() if c.isChecked()]

    def _sel_signals(self):
        return [k for k, c in self.sig_boxes.items() if c.isChecked()]

    def _ensure_joint_boxes(self):
        with self.s.lock:
            joints = list(self.s.joints)
        changed = False
        for j in joints:
            if j not in self.joint_boxes:
                c = QtWidgets.QCheckBox(j)
                c.setChecked(not j.startswith("ee_") or len(self.joint_boxes) < 6)
                col = COLORS[len(self.joint_boxes) % len(COLORS)]
                c.setStyleSheet("QCheckBox { color: %s; font-weight: 600; }" % col)
                c.toggled.connect(self._rebuild_plots)
                self.joint_boxes[j] = c
                self.jlay.addWidget(c)
                changed = True
        if changed:
            self._rebuild_plots()

    def _rebuild_plots(self):
        self.glw.clear()
        self.plots, self.curves = {}, {}
        sigs = self._sel_signals()
        first = None
        for r, k in enumerate(sigs):
            lab, ur, ud, ang = SIGNALS[k]
            p = self.glw.addPlot(row=r, col=0)
            p.showGrid(x=True, y=True, alpha=0.25)
            ax = p.getAxis("left")
            ax.enableAutoSIPrefix(False)          # show real values (no "x0.001" scaling)
            ax.setWidth(56)
            p.setTitle("%s  [%s]" % (lab, ud if (ang and self.deg) else ur), size="9pt")
            p.addLegend(offset=(5, 5), labelTextSize="8pt") if r == 0 else None
            if first is None:
                first = p
            else:
                p.setXLink(first)
            if r == len(sigs) - 1:
                p.setLabel("bottom", "time", units="s")
            self.plots[k] = p
            for i, j in enumerate(self.joint_boxes):
                if not self.joint_boxes[j].isChecked():
                    continue
                pen = pg.mkPen(COLORS[i % len(COLORS)], width=1.6)
                if k == "command":
                    pen.setStyle(QtCore.Qt.DashLine)
                self.curves[(j, k)] = p.plot([], [], pen=pen, name=j if r == 0 else None)
            if k == "command":       # overlay actual position for comparison
                for i, j in enumerate(self.joint_boxes):
                    if self.joint_boxes[j].isChecked():
                        self.curves[(j, "position@command")] = p.plot(
                            [], [], pen=pg.mkPen(COLORS[i % len(COLORS)], width=1.0))

    # ------------------------------------------------------------------ refresh
    def refresh(self):
        self._ensure_joint_boxes()
        self.jog.refresh(self.deg)
        now = time.monotonic() - self.s.t0
        if not self.paused:
            t_min = now - self.window
            with self.s.lock:
                for (j, k), curve in self.curves.items():
                    sig = "position" if k == "position@command" else k
                    ser = self.s.data.get((j, sig))
                    if ser is None or not ser.t:
                        curve.setData([], [])
                        continue
                    t = np.fromiter(ser.t, float, len(ser.t))
                    i0 = int(np.searchsorted(t, t_min))
                    v = np.fromiter(ser.v, float, len(ser.v))[i0:]
                    if SIGNALS[sig][3] and self.deg:
                        v = np.degrees(v)
                    curve.setData(t[i0:], v)
            for p in self.plots.values():
                p.setXRange(max(0.0, t_min), max(now, self.window * 0.05), padding=0)
        self._table()

    def _fmt(self, v, ang=False, nd=2):
        if v is None or (isinstance(v, float) and math.isnan(v)):
            return "-"
        if ang and self.deg:
            v = math.degrees(v)
        return "%.*f" % (nd, v)

    def _table(self):
        with self.s.lock:
            joints = list(self.s.joints)
            last = {j: dict(self.s.last.get(j, {})) for j in joints}
            drive = dict(self.s.drive)
            head = dict(self.s.header)
            hz_js, hz_ds = self.s.hz("joint_states"), self.s.hz("drive_states")
        if self.table.rowCount() != len(joints):
            self.table.setRowCount(len(joints))
        for r, j in enumerate(joints):
            L, d = last[j], drive.get(j)
            bus = "%s n%d" % ("CAN1" if d.channel == 0 else "CAN2", d.node_id) if d else "-"
            if d:
                state = ("ENABLED" if d.enabled else d.state) if d.online else "OFFLINE"
                fault = d.error_text if (d.fault or d.error_code) else "ok"
            else:
                state, fault = "sim / no driver", "-"
            vals = [j, bus, state, fault, self._fmt(L.get("position"), True), self._fmt(L.get("velocity"), True),
                    self._fmt(L.get("acceleration"), True, 1), self._fmt(L.get("jerk"), True, 0),
                    self._fmt(L.get("effort")), self._fmt(L.get("torque_percent"), nd=1),
                    self._fmt(L.get("current"), nd=1), self._fmt(L.get("dc_voltage"), nd=1),
                    self._fmt(L.get("following_error"), True, 3)]
            for c, v in enumerate(vals):
                it = self.table.item(r, c)
                if it is None:
                    it = QtWidgets.QTableWidgetItem()
                    it.setTextAlignment(QtCore.Qt.AlignCenter)
                    self.table.setItem(r, c, it)
                it.setText(str(v))
                if c == 2:
                    col = "#81C784" if v == "ENABLED" else "#E57373" if v in ("FAULT", "OFFLINE") else "#cfd8dc"
                    it.setForeground(QtGui.QBrush(QtGui.QColor(col)))
                if c == 3:
                    it.setForeground(QtGui.QBrush(QtGui.QColor("#E57373" if v not in ("ok", "-") else "#cfd8dc")))
        if head:
            self.l_head.setText("%s | %s | CAN loop %.0f Hz\n%s" % (
                "ARMED" if head["armed"] else "disarmed", "calibrated" if head["calibrated"] else "NOT calibrated",
                head["loop_hz"], head["message"]))
            self.l_head.setStyleSheet("color: %s" % ("#81C784" if head["armed"] else "#FFB74D"))
        if not self.status.currentMessage():
            self.status.showMessage("/joint_states %.0f Hz   drive_states %.0f Hz" % (hz_js, hz_ds))

    def _csv(self):
        fn, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export CSV", os.path.expanduser("~/ferro_monitor_%s.csv" % time.strftime("%Y%m%d_%H%M%S")),
            "CSV (*.csv)")
        if not fn:
            return
        with self.s.lock:
            items = [(k, list(zip(s.t, s.v))) for k, s in self.s.data.items()]
        with open(fn, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "joint", "signal", "value_SI"])
            for (j, sig), rows in items:
                for t, v in rows:
                    w.writerow(["%.4f" % t, j, sig, "%.6g" % v])
        self.status.showMessage("saved %s" % fn, 8000)


def dark(app):
    app.setStyle("Fusion")
    pal = QtGui.QPalette()
    for role, col in [(QtGui.QPalette.Window, "#1e2227"), (QtGui.QPalette.WindowText, "#e0e0e0"),
                      (QtGui.QPalette.Base, "#16191d"), (QtGui.QPalette.AlternateBase, "#22262b"),
                      (QtGui.QPalette.Text, "#e0e0e0"), (QtGui.QPalette.Button, "#2a2f35"),
                      (QtGui.QPalette.ButtonText, "#e0e0e0"), (QtGui.QPalette.Highlight, "#4FC3F7"),
                      (QtGui.QPalette.HighlightedText, "#000000")]:
        pal.setColor(role, QtGui.QColor(col))
    app.setPalette(pal)
    app.setStyleSheet("""
        QGroupBox { border: 1px solid #3a4048; border-radius: 6px; margin-top: 10px; padding-top: 6px; }
        QGroupBox::title { subcontrol-origin: margin; left: 8px; color: #9fb3c8; }
        QPushButton { padding: 5px 8px; border-radius: 5px; background: #2f353c; border: 1px solid #444b53; }
        QPushButton:hover { background: #38404a; }
        QPushButton#stop { background: #c62828; color: white; font-size: 18px; font-weight: 700; }
        QPushButton#stop:hover { background: #e53935; }
        QHeaderView::section { background: #2a2f35; color: #b0bec5; border: none; padding: 4px; }
    """)
    pg.setConfigOptions(antialias=True, background="#16191d", foreground="#b0bec5")


def main(args=None):
    rclpy.init(args=args)
    store = Store()
    node = MonitorNode(store)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    running = [True]

    def spin():
        while running[0] and rclpy.ok():
            try:
                ex.spin_once(timeout_sec=0.05)
            except Exception:  # noqa: BLE001 - never kill the GUI because of one callback
                pass
    th = threading.Thread(target=spin, daemon=True)
    th.start()
    app = QtWidgets.QApplication(sys.argv[:1])
    dark(app)
    w = Window(node, store)
    w.show()
    if os.environ.get("FERRO_MONITOR_SCREENSHOT"):          # used by the automated test
        def snap():
            w.grab().save(os.environ["FERRO_MONITOR_SCREENSHOT"])
            app.quit()
        QtCore.QTimer.singleShot(int(float(os.environ.get("FERRO_MONITOR_AFTER", "6")) * 1000), snap)
    rc = app.exec() if hasattr(app, "exec") else app.exec_()
    running[0] = False               # clean exit: stop spinning, then tear down
    th.join(timeout=2.0)
    ex.shutdown(timeout_sec=1.0)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
