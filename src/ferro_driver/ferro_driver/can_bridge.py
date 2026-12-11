#!/usr/bin/env python3
"""
can_bridge - ROS 2 driver for the real FERRO arm (Ferro 14R-12P-CAN, CANalyst-II, CANopen CiA-402).

      ros2_control (topic_based_ros2_control/TopicBasedSystem)
         |  /ferro_hw/joint_commands  (sensor_msgs/JointState, position, rad)
         v
      can_bridge  --- one thread per CAN channel --- SDO Profile-Position streaming --->  drives
         |  /ferro_hw/joint_states   (position rad, velocity rad/s, effort N*m)
         |  /ferro_driver/drive_states (ferro_msgs/DriveStates: status, fault, current, voltage ...)
         v
      joint_state_broadcaster -> /joint_states -> RViz / MoveIt / your nodes

Services (std_srvs/Trigger), all under /ferro_driver/:
  enable          fault-check, PP mode, target=current, enable all joints, sag check, restart
                  arm_controller (so it holds the CURRENT pose), then ARM (accept motion)
  disable         controlled disable of all joints (brakes engage)
  stop            quick stop + disable every node on both channels (raw frames, no SDO wait)
  fault_reset     clear drive faults
  calibrate_zero  store the current encoder counts as the URDF zero pose (arm must be standing
                  in calibration_pose, default = all zeros = arm straight up), saved to
                  ~/.ros/ferro_calibration.yaml

Safety (any trip -> quick stop of ALL joints): drive fault, drive leaves Operation Enabled,
following error, over-speed, position outside soft limits, lost SDO communication,
command jump (stale command after re-enable is rejected, no motion).
"""
import math
import os
import threading
import time
from collections import deque

import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from ferro_msgs.msg import DriveState, DriveStates
from ferro_driver.canopen_io import (CHN, ENC, Bus, CanalystTransport, Sdo, SdoError,
                                     SimTransport, ds402, fault_text)

TWO_PI = 2.0 * math.pi
# round-robin extra objects (one per joint per cycle): key, index, type
EXTRAS = [("err", 0x603F, "u16"), ("tq", 0x6077, "i16"), ("cur", 0x6078, "i16"),
          ("mode", 0x6061, "i8"), ("vdc", 0x6079, "u32"), ("tq", 0x6077, "i16"), ("temp", None, "i16")]


class Trip(Exception):
    pass


class Joint:
    def __init__(self, name, p):
        self.name = name
        self.ch = int(p.get("channel", 0))
        self.node = int(p.get("node", 1))
        self.ratio = float(p.get("ratio", 101.0))
        self.dir = 1 if float(p.get("direction", 1)) >= 0 else -1
        self.zero = int(p.get("zero_offset", 0))
        self.offset = 0.0           # rad, from the joint offsets file: reported angle = encoder angle + offset
        self.flip = 1               # -1 = direction flipped in the joint offsets file
        self.lower = float(p.get("lower", -math.pi))
        self.upper = float(p.get("upper", math.pi))
        self.vmax = float(p.get("max_velocity", 1.0))           # rad/s joint
        self.amax = float(p.get("max_acceleration", 3.0))       # rad/s^2 joint (drive profile)
        self.rated_torque = float(p.get("rated_torque", 100.0))  # N*m at joint for 100 %
        self.cpr = ENC * self.ratio / TWO_PI                     # counts per rad (joint)
        # live data
        self.online = False
        self.fails = 0
        self.sw = None
        self.counts = None
        self.pos = float("nan")
        self.vel = 0.0
        self.t_prev = None
        self.p_prev = None
        self.pos_hist = deque(maxlen=400)
        self.x = {"err": None, "tq": None, "cur": None, "mode": None, "vdc": None, "temp": None}
        self.unsupported = set()
        self.k_extra = 0
        self.n_cycle = 0
        self.hz = 0.0
        # command side
        self.enabled = False
        self.cmd = None             # latest requested position (rad), already clamped
        self.cmd_t = 0.0
        self.cmd_v = 0.0            # estimated command velocity (rad/s)
        self.cmd_vf = 0.0           # low-pass filtered command velocity (smooth streaming)
        self.cmd_hist = deque(maxlen=200)
        self.sent = None            # last position sent to drive (rad)
        self.bit4_high = False
        self.pv_raw = None          # last profile velocity written

    @property
    def key(self):
        return (self.ch, self.node)

    @property
    def label(self):
        return "%s(%s n%d)" % (self.name, CHN[self.ch], self.node)

    def to_counts(self, rad):
        return int(round(self.zero + self.dir * (rad - self.offset) * self.cpr))

    def to_rad(self, counts):
        return self.dir * (counts - self.zero) / self.cpr + self.offset


class CanBridge(Node):
    def __init__(self):
        super().__init__("ferro_driver", allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        gp = self._p
        self.transport_name = gp("transport", "canalyst")
        self.joint_names = list(gp("joints", ["joint_%d" % i for i in range(1, 7)]))
        self.speed_unit = gp("speed_unit", "0.1rpm")
        self.rate_pub = float(gp("publish_rate", 100.0))
        self.fe_limit = float(gp("following_error_limit", 0.35))
        self.overspeed = float(gp("overspeed_factor", 1.3))
        self.jump_limit = float(gp("command_jump_limit", 0.08))
        self.lookahead = float(gp("lookahead", 0.03))
        self.vel_gain = float(gp("velocity_gain", 1.05))
        self.kp = float(gp("position_gain", 4.0))
        self.settle_band = float(gp("settle_band", 0.01))
        self.vmin_frac = float(gp("min_profile_velocity_fraction", 0.05))
        self.cmd_filter = min(1.0, max(0.05, float(gp("command_velocity_filter", 1.0))))   # 1 = no filter
        self.limit_margin = float(gp("limit_margin", 0.02))
        # commands are held this far INSIDE the window, so encoder rounding never reports a position a
        # hair past the limit (MoveIt would then refuse to plan away from it: START_STATE_INVALID)
        self.edge = float(gp("edge_margin", 0.001))
        self.max_fails = int(gp("comm_loss_cycles", 4))
        self.restart = list(gp("controllers_to_restart", ["arm_controller"]))
        self.cm_name = gp("controller_manager", "/controller_manager")
        self.temp_index = int(gp("temperature_index", 0))
        self.current_scale = float(gp("current_scale", 0.1))       # raw -> current units
        self.current_unit = gp("current_unit", "% rated")
        self.calib_file = os.path.expanduser(gp("calibration_file", "~/.ros/ferro_calibration.yaml"))
        self.calib_pose = list(gp("calibration_pose", [0.0] * len(self.joint_names)))
        sim = self.transport_name == "sim"
        self.require_cal = bool(gp("require_calibration", True)) and not sim

        self.joints = []
        for n in self.joint_names:
            p = {k: v.value for k, v in self.get_parameters_by_prefix(n).items()}
            self.joints.append(Joint(n, p))
        self.by_name = {j.name: j for j in self.joints}
        # joint window lock: ferro_description/config/joint_limits.yaml is the master table (same one
        # URDF, MoveIt and ros2_control use); the stricter of it and the lower/upper above wins
        self._apply_limits_file(gp("limits_file", ""))
        self.drive_limits = bool(gp("drive_soft_limits", True))   # also program 0x607D in every drive
        cal_ok = self._load_calibration()
        offs_ok = self._load_offsets(gp("offsets_file", ""))
        self.calibrated = cal_ok or offs_ok or not self.require_cal
        self.armed = False
        self.busy = threading.Lock()
        self.message = "started"
        self.loop_hz = 0.0

        # ---- transport
        chans = sorted({j.ch for j in self.joints})
        if sim:
            layout = {j.key: j.to_counts(0.0) + (j.node * 1777) % 4000 - 2000 for j in self.joints}
            t = SimTransport(layout)
        else:
            br = {ch: int(gp("bitrate_can%d" % (ch + 1), 1000000)) for ch in chans}
            try:
                t = CanalystTransport(br)
            except Exception as e:
                self.get_logger().fatal(
                    "cannot open CANalyst-II: %s\n  WSL: usbipd attach --wsl --busid <id> (PowerShell admin),"
                    " udev rule installed?  Close the drive control panel / USB-CAN Tool. "
                    "Run 'ros2 run ferro_driver can_doctor' to diagnose." % e)
                raise
        self.bus = Bus(t)
        self.get_logger().info("transport=%s  joints: %s" % (
            self.transport_name, ", ".join(j.label for j in self.joints)))
        if not self.calibrated:
            self.get_logger().warn(
                "NOT CALIBRATED: no %s. Motion is blocked. Move the arm to the zero pose (straight up) "
                "with the control panel / brakes, then: ros2 service call /ferro_driver/calibrate_zero "
                "std_srvs/srv/Trigger" % self.calib_file)

        # ---- ROS interfaces
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub_js = self.create_publisher(JointState, gp("state_topic", "/ferro_hw/joint_states"), qos)
        self.pub_ds = self.create_publisher(DriveStates, "~/drive_states", 10)
        self.create_subscription(JointState, gp("command_topic", "/ferro_hw/joint_commands"),
                                 self._on_cmd, qos)
        for name, fn in [("enable", self.srv_enable), ("disable", self.srv_disable), ("stop", self.srv_stop),
                         ("quick_stop", self.srv_stop), ("fault_reset", self.srv_fault_reset),
                         ("calibrate_zero", self.srv_calibrate)]:
            self.create_service(Trigger, "~/" + name, fn)
        self.create_timer(1.0, self._ds_slow)
        # controller_manager client lives on its own node + executor thread, so a blocking
        # service callback here can wait for it without dead-locking the main executor
        # use_global_arguments=False: the launch remap "__node:=ferro_driver" must not rename this helper
        # node too (two /ferro_driver nodes made parameter and service calls hit the wrong one)
        self.cm_node = rclpy.create_node("ferro_driver_cm", use_global_arguments=False)
        self.cm_exec = SingleThreadedExecutor()
        self.cm_exec.add_node(self.cm_node)
        threading.Thread(target=self.cm_exec.spin, daemon=True).start()

        self.run = True
        self._dbg = open(os.environ["FERRO_DEBUG_CSV"], "w") if os.environ.get("FERRO_DEBUG_CSV") else None
        self._ds_count = 0
        self.threads = []
        threading.Thread(target=self._publish_loop, daemon=True).start()
        for j in self.joints:                     # one thread per drive: SDOs to different nodes overlap
            th = threading.Thread(target=self._joint_loop, args=(j,), daemon=True)
            th.start()
            self.threads.append(th)

    # ------------------------------------------------------------------ params / calibration
    def _p(self, name, default):
        if self.has_parameter(name):
            v = self.get_parameter(name).value
            return default if v is None else v
        return default

    def _apply_limits_file(self, path):
        if not path:
            try:
                from ament_index_python.packages import get_package_share_directory
                path = os.path.join(get_package_share_directory("ferro_description"), "config", "joint_limits.yaml")
            except Exception:
                path = ""
        try:
            with open(os.path.expanduser(path)) as f:
                doc = yaml.safe_load(f) or {}
            table = doc.get("joint_limits", {})
            # a session window (ferro_session capture) holds the captured pose too. It is built around the raw
            # reading of THIS arm, so it replaces the lower/upper of ferro_driver.yaml instead of intersecting
            # (before calibration the reading can be far outside the default table, e.g. J3 at -258 deg)
            session = "joint_1" in doc
        except Exception as e:
            self.get_logger().warn("joint limits table not read (%s) - using ferro_driver.yaml lower/upper only" % e)
            return
        for j in self.joints:
            e = table.get(j.name)
            if not e:
                continue
            if session:
                lo, hi = float(e["lower"]), float(e["upper"])
            else:
                lo, hi = max(j.lower, float(e["lower"])), min(j.upper, float(e["upper"]))
            if lo >= hi:
                raise ValueError("%s: empty joint window [%.3f, %.3f] - check %s" % (j.name, lo, hi, path))
            j.lower, j.upper = lo, hi
            if "velocity" in e:
                j.vmax = min(j.vmax, float(e["velocity"]))
            if "planning_velocity" in e:              # session window: over-speed trip on the planned speed
                j.vmax = min(j.vmax, float(e["planning_velocity"]))
        self.get_logger().info("joint window locked from %s%s: %s" % (path, " (session window)" if session else "", "  ".join(
            "%s[%.1f,%.1f]deg@%.1fdeg/s" % (j.name[-2:].replace("_", "J"), math.degrees(j.lower), math.degrees(j.upper),
                                          math.degrees(j.vmax))
            for j in self.joints)))

    def _write_drive_window(self, sdo, j):
        """Program the window (+2x limit_margin) into the drive's own software position limit 0x607D,
        so the drive itself refuses to go further even if the PC side failed. Read back to verify."""
        m = 2.0 * self.limit_margin
        a, b = j.to_counts(j.lower - m), j.to_counts(j.upper + m)
        lo, hi = min(a, b), max(a, b)
        try:
            sdo.write(0x607D, 1, "i32", lo)
            sdo.write(0x607D, 2, "i32", hi)
            ok = sdo.try_read(0x607D, 1, "i32") == lo and sdo.try_read(0x607D, 2, "i32") == hi
        except SdoError:
            ok = False
        if not ok and getattr(j, "drive_window", None) is not False:
            self.get_logger().warn("%s: drive did not accept software position limit 0x607D - window is "
                                   "held by the driver + ros2_control only" % j.label)
        j.drive_window = ok

    def _load_offsets(self, path):
        """Per-joint angle offsets in DEGREES (file: joint_3: 90.0). The driver ADDS the offset to every
        reading and SUBTRACTS it from every command, so RViz, MoveIt, windows and the API all see the same
        angle as the model. Missing joints = 0. Returns True when a file was loaded."""
        path = os.path.expanduser(path or "~/.ros/ferro_joint_offsets.yaml")
        if not os.path.exists(path):
            return False
        try:
            with open(path) as f:
                doc = yaml.safe_load(f) or {}
            dirs = doc.get("directions", {}) or {}
            doc = doc.get("offsets_deg", doc)
            for j in self.joints:
                j.offset = math.radians(float(doc.get(j.name, 0.0) or 0.0))
                # direction flip (-1): reported angle = -(encoder angle + offset), so the zero pose stays zero
                # and +30 deg on the real arm turns the same way as +30 deg in RViz
                flip = -1 if float(dirs.get(j.name, 1) or 1) < 0 else 1
                j.flip = flip
                if flip < 0:
                    j.dir = -j.dir
                    j.offset = -j.offset
        except Exception as e:
            raise ValueError("joint offsets file %s not readable: %s" % (path, e))
        self.offsets_file = path
        self.get_logger().info("joint offsets loaded from %s: %s" % (path, "  ".join(
            "J%s%+.2fdeg%s" % (j.name[-1], j.flip * math.degrees(j.offset), " FLIPPED" if j.flip < 0 else "")
            for j in self.joints)))
        return True

    def _load_calibration(self):
        try:
            with open(self.calib_file) as f:
                data = yaml.safe_load(f) or {}
        except FileNotFoundError:
            return False
        ok = True
        for j in self.joints:
            e = data.get(j.name)
            if e is None or "zero_offset" not in e:
                ok = False
                continue
            j.zero = int(e["zero_offset"])
            if e.get("node") not in (None, j.node) or e.get("channel") not in (None, j.ch):
                self.get_logger().warn("%s: calibration was made for another channel/node" % j.label)
        if ok:
            self.get_logger().info("calibration loaded: %s" % self.calib_file)
        return ok

    # ------------------------------------------------------------------ units
    def raw_speed(self, j, rad_s):
        rpm_motor = abs(rad_s) * 60.0 / TWO_PI * j.ratio
        if self.speed_unit == "0.1rpm":
            return max(1, int(round(rpm_motor * 10)))
        if self.speed_unit == "rpm":
            return max(1, int(round(rpm_motor)))
        return max(1, int(round(abs(rad_s) * j.cpr)))           # counts/s

    # ------------------------------------------------------------------ command input
    def _on_cmd(self, msg):
        now = time.monotonic()
        for name, pos in zip(msg.name, msg.position):
            j = self.by_name.get(name)
            if j is None or not math.isfinite(pos):
                continue
            pos = min(max(pos, j.lower + self.edge), j.upper - self.edge)
            if self.armed and j.cmd is not None and abs(pos - j.cmd) > self.jump_limit:
                self.get_logger().warn(
                    "%s: command jump %.3f rad rejected (stale controller target?). Call /ferro_driver/enable "
                    "again or restart arm_controller." % (j.label, pos - j.cmd), throttle_duration_sec=2.0)
                continue
            # command velocity over a >= 40 ms window (robust to bursty DDS delivery)
            h = j.cmd_hist
            if h and now - h[-1][0] > 0.25:
                h.clear()
            h.append((now, pos))
            while len(h) > 2 and now - h[1][0] >= 0.04:
                h.popleft()
            dt = now - h[0][0]
            j.cmd_v = (pos - h[0][1]) / dt if dt >= 0.02 else 0.0
            j.cmd_vf += self.cmd_filter * (j.cmd_v - j.cmd_vf)     # removes DDS / timing jitter
            j.cmd, j.cmd_t = pos, now

    # ------------------------------------------------------------------ channel loop
    def _joint_loop(self, j):
        n_cycles, t_hz = 0, time.monotonic()
        while self.run and rclpy.ok():
            if self.busy.locked():           # enable / disable / calibrate own the bus
                time.sleep(0.005)
                continue
            try:
                self._cycle_joint(j)
            except Trip as e:
                self.trip(str(e))
            except Exception as e:          # never let the loop die
                self.get_logger().error("%s: %s" % (j.label, e), throttle_duration_sec=1.0)
            n_cycles += 1
            now = time.monotonic()
            if now - t_hz >= 0.5:
                j.hz = n_cycles / (now - t_hz)
                n_cycles, t_hz = 0, now
                self.loop_hz = min(jj.hz for jj in self.joints)
            if not self.armed:
                time.sleep(0.004)

    def _cycle_joint(self, j):
        sdo = Sdo(self.bus, j.ch, j.node, timeout=0.05, retries=1)
        # ---- 1. drop the new-set-point bit that was raised last cycle (drive had a full cycle to latch)
        if j.bit4_high and j.enabled:
            self._w(sdo, j, 0x6040, "u16", 0x002F)
            j.bit4_high = False
        # ---- 2. feedback
        sw = self._r(sdo, j, 0x6041, "u16")
        cnt = self._r(sdo, j, 0x6064, "i32")
        if sw is None or cnt is None:
            j.fails += 1
            if j.fails >= self.max_fails:
                j.online = False
                if self.armed:
                    raise Trip("%s: no answer from drive (CAN communication lost)" % j.label)
            return
        j.fails, j.online, j.sw, j.counts = 0, True, sw, cnt
        now = time.monotonic()
        pos = j.to_rad(cnt)
        h = j.pos_hist                                           # velocity over a >= 40 ms window
        if j.p_prev is None:
            h.clear()
        h.append((now, pos))
        while len(h) > 2 and now - h[1][0] >= 0.04:
            h.popleft()
        dt = now - h[0][0]
        if dt >= 0.02:
            j.vel = (pos - h[0][1]) / dt
        j.pos, j.p_prev, j.t_prev = pos, pos, now
        j.enabled = ds402(sw) == "ENABLED"
        # ---- 3. one extra object every 3rd cycle (round robin) - keeps the command loop fast
        j.n_cycle += 1
        if j.n_cycle % 3 == 0 or not self.armed:
            self._read_extra(sdo, j)
        # ---- 4. safety
        if self.armed:
            if sw & 0x08:
                raise Trip("%s: drive FAULT %s" % (j.label, fault_text(self._r(sdo, j, 0x603F, "u16"))))
            if not j.enabled:
                raise Trip("%s: drive left Operation Enabled (%s)" % (j.label, ds402(sw)))
            if abs(j.vel) > j.vmax * self.overspeed + 0.05:
                raise Trip("%s: over-speed %.2f rad/s (limit %.2f)" % (j.label, j.vel, j.vmax))
            if pos < j.lower - self.limit_margin or pos > j.upper + self.limit_margin:
                raise Trip("%s: position %.3f rad outside soft limits [%.3f, %.3f]"
                           % (j.label, pos, j.lower, j.upper))
            if j.cmd is not None and abs(j.cmd - pos) > self.fe_limit:
                raise Trip("%s: following error %.3f rad > %.3f" % (j.label, j.cmd - pos, self.fe_limit))
            # ---- 5. command streaming (PP, change set immediately)
            self._stream(sdo, j, now)

    def _stream(self, sdo, j, now):
        """Profile-Position streaming that behaves like a velocity loop:
        vdes   = v_cmd + Kp * (cmd - pos)                 (feed-forward + position correction)
        target = cmd + vdes * lookahead + braking distance (so the drive never brakes early)
        6081   = |vdes|                                    (the drive runs at the wanted speed)
        When the command stream stops, vdes -> Kp*error and the target is the exact final command."""
        cmd = j.cmd
        if cmd is None:
            return
        age = now - j.cmd_t
        v = j.cmd_vf if age < 0.08 else 0.0
        e = cmd - j.pos
        vdes = v + self.kp * e
        vdes = max(-j.vmax, min(j.vmax, vdes))
        if v == 0.0 and abs(e) < self.settle_band:
            target, vprof = cmd, max(abs(vdes), j.vmax * self.vmin_frac)
        else:
            la = self.lookahead + (1.0 / j.hz if j.hz > 5 else 0.05)
            brake = vdes * abs(vdes) / (2.0 * j.amax)
            target = cmd + vdes * la + brake if v != 0.0 else cmd
            vprof = max(abs(vdes) * self.vel_gain, j.vmax * self.vmin_frac)
        vprof = min(j.vmax, vprof)
        target = min(max(target, j.lower + self.edge), j.upper - self.edge)
        if j.sent is not None and abs(target - j.sent) < 1e-5 and j.pv_raw == self.raw_speed(j, vprof):
            return
        raw = self.raw_speed(j, vprof)
        if j.pv_raw is None or abs(raw - j.pv_raw) > 0.1 * j.pv_raw:
            self._w(sdo, j, 0x6081, "u32", raw, must=True)
            j.pv_raw = raw
        self._w(sdo, j, 0x607A, "i32", j.to_counts(target), must=True)
        self._w(sdo, j, 0x6040, "u16", 0x003F, must=True)          # new set-point, change immediately
        j.bit4_high = True
        j.sent = target
        if self._dbg:
            self._dbg.write("%.4f,%s,%.5f,%.5f,%.5f,%.4f,%.4f,%.1f\n" % (now, j.name, cmd, target, j.pos, v, j.vel, j.hz))

    def _read_extra(self, sdo, j):
        for _ in range(len(EXTRAS)):
            key, idx, typ = EXTRAS[j.k_extra % len(EXTRAS)]
            j.k_extra += 1
            if key == "temp":
                idx = self.temp_index or None
            if idx is None or idx in j.unsupported:
                continue
            try:
                j.x[key] = sdo.read(idx, 0, typ)
            except SdoError as e:
                if "abort" in str(e):
                    j.unsupported.add(idx)
            return

    def _r(self, sdo, j, idx, typ):
        try:
            return sdo.read(idx, 0, typ)
        except SdoError:
            return None

    def _w(self, sdo, j, idx, typ, val, must=False):
        try:
            sdo.write(idx, 0, typ, val)
            return True
        except SdoError as e:
            if must:
                raise Trip("%s: SDO write %04X failed: %s" % (j.label, idx, e))
            return False

    # ------------------------------------------------------------------ stop / trip
    def raw_stop_all(self):
        for cw in (0x02, 0x00):                                   # quick stop, then disable voltage
            for j in self.joints:
                try:
                    self.bus.send(j.ch, 0x600 + j.node, bytes([0x2B, 0x40, 0x60, 0x00, cw, 0, 0, 0]))
                except Exception:
                    pass
            time.sleep(0.03)

    def trip(self, why):
        was = self.armed
        self.armed = False
        for j in self.joints:
            j.sent, j.bit4_high = None, False
        self.raw_stop_all()
        self.message = "STOP: " + why
        if was:
            self.get_logger().error("SAFETY STOP -> quick stop + disable ALL: %s" % why)

    # ------------------------------------------------------------------ services
    def srv_stop(self, req, res):
        self.trip("stop service")
        res.success, res.message = True, "quick stop + disable sent to all joints"
        return res

    def srv_disable(self, req, res):
        self.armed = False
        with self.busy:
            errs = []
            for j in self.joints:
                sdo = Sdo(self.bus, j.ch, j.node)
                try:
                    sdo.write(0x6040, 0, "u16", 0x06)
                except SdoError as e:
                    errs.append("%s: %s" % (j.label, e))
            time.sleep(0.15)
            for j in self.joints:
                try:
                    Sdo(self.bus, j.ch, j.node).write(0x6040, 0, "u16", 0x00)
                except SdoError:
                    pass
                j.sent, j.bit4_high = None, False
        if errs:
            self.raw_stop_all()
        self.message = "disabled"
        res.success, res.message = not errs, "disabled" + ("; " + "; ".join(errs) if errs else "")
        self.get_logger().info(res.message)
        return res

    def srv_fault_reset(self, req, res):
        if self.armed:
            res.success, res.message = False, "disable first"
            return res
        out = []
        with self.busy:
            for j in self.joints:
                sdo = Sdo(self.bus, j.ch, j.node)
                try:
                    err = sdo.try_read(0x603F, 0, "u16")
                    for cw in (0x00, 0x80):
                        sdo.write(0x6040, 0, "u16", cw)
                    time.sleep(0.2)
                    sdo.write(0x6040, 0, "u16", 0x00)
                    out.append("%s: %s -> %s" % (j.name, fault_text(err), ds402(sdo.try_read(0x6041, 0, "u16"))))
                except SdoError as e:
                    out.append("%s: %s" % (j.name, e))
        self.message = "fault reset"
        res.success, res.message = True, "; ".join(out)
        self.get_logger().info(res.message)
        return res

    def srv_calibrate(self, req, res):
        if self.armed:
            res.success, res.message = False, "disable the arm first"
            return res
        if len(self.calib_pose) != len(self.joints):
            res.success, res.message = False, "calibration_pose must have %d values" % len(self.joints)
            return res
        data = {}
        with self.busy:
            for j, q in zip(self.joints, self.calib_pose):
                c = Sdo(self.bus, j.ch, j.node).try_read(0x6064, 0, "i32")
                if c is None:
                    res.success, res.message = False, "%s: no position reply" % j.label
                    return res
                j.zero = int(round(c - j.dir * (float(q) - j.offset) * j.cpr))   # reading == q incl. offset
                data[j.name] = {"zero_offset": j.zero, "channel": j.ch, "node": j.node,
                                "ratio": j.ratio, "direction": j.dir, "pose_rad": float(q)}
                j.p_prev = None
        os.makedirs(os.path.dirname(self.calib_file), exist_ok=True)
        with open(self.calib_file, "w") as f:
            f.write("# FERRO zero calibration, %s\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
            yaml.safe_dump(data, f, sort_keys=False)
        self.calibrated = True
        self.message = "calibrated"
        res.success, res.message = True, "zero stored for %d joints in %s" % (len(data), self.calib_file)
        self.get_logger().info(res.message)
        return res

    def srv_enable(self, req, res):
        if not self.calibrated:
            res.success, res.message = False, "not calibrated (call ~/calibrate_zero in the zero pose first)"
            return res
        if self.armed:
            res.success, res.message = True, "already enabled"
            return res
        try:
            with self.busy:
                for j in self.joints:
                    self._enable_joint(j)
                self._sag_check(1.0)
        except (Trip, SdoError) as e:
            self.trip("enable failed: %s" % e)
            res.success, res.message = False, "enable failed: %s" % e
            return res
        ok, why = self._restart_controllers()
        if not ok:
            self.trip("controller restart failed: %s" % why)
            res.success, res.message = False, why
            return res
        for j in self.joints:
            j.cmd, j.cmd_v, j.sent = j.pos, 0.0, j.pos
            j.cmd_vf = 0.0
            j.cmd_hist.clear()
        self.armed = True
        self.message = "ENABLED - accepting motion"
        res.success, res.message = True, "all %d joints enabled, holding current pose" % len(self.joints)
        self.get_logger().info(res.message)
        return res

    def _enable_joint(self, j):
        sdo = Sdo(self.bus, j.ch, j.node)
        sw = sdo.read(0x6041, 0, "u16")
        if sw & 0x08:
            raise Trip("%s in FAULT %s - call fault_reset" % (j.label, fault_text(sdo.try_read(0x603F, 0, "u16"))))
        cur = sdo.read(0x6064, 0, "i32")
        q = j.to_rad(cur)
        if q < j.lower - self.limit_margin or q > j.upper + self.limit_margin:
            raise Trip("%s at %.3f rad is outside soft limits - check calibration" % (j.label, q))
        if self.drive_limits:
            self._write_drive_window(sdo, j)
        sdo.write(0x6060, 0, "i8", 1)
        if sdo.read(0x6061, 0, "i8") != 1:
            raise Trip("%s did not accept Profile Position mode" % j.label)
        sdo.write(0x607A, 0, "i32", cur)
        j.pv_raw = self.raw_speed(j, j.vmax * self.vmin_frac)
        sdo.write(0x6081, 0, "u32", j.pv_raw)
        acc = self.raw_speed(j, j.amax)
        sdo.write(0x6083, 0, "u32", acc)
        sdo.write(0x6084, 0, "u32", acc)
        for cw, want in [(0x06, "ready"), (0x07, "switched on"), (0x0F, "ENABLED")]:
            sdo.write(0x6040, 0, "u16", cw)
            end = time.time() + 1.0
            while ds402(sdo.read(0x6041, 0, "u16")) != want:
                if time.time() > end:
                    sdo.write(0x6040, 0, "u16", 0x00)
                    raise Trip("%s did not reach '%s'" % (j.label, want))
                time.sleep(0.01)
        sdo.write(0x6040, 0, "u16", 0x002F)
        j.counts, j.pos, j.enabled, j.bit4_high = cur, q, True, False
        j.p_prev, j.vel = None, 0.0

    def _sag_check(self, seconds):
        start = {j.name: j.counts for j in self.joints}
        end = time.time() + seconds
        while time.time() < end:
            for j in self.joints:
                c = Sdo(self.bus, j.ch, j.node).read(0x6064, 0, "i32")
                if abs(c - start[j.name]) / j.cpr > 0.01:
                    raise Trip("%s sagged %.4f rad after enable (brake / gain?)" % (j.label, (c - start[j.name]) / j.cpr))
            time.sleep(0.05)

    def _restart_controllers(self):
        """Restart the trajectory controller so its hold target = the pose we just enabled at."""
        if not self.restart:
            return True, ""
        try:
            from controller_manager_msgs.srv import SwitchController
        except ImportError:
            return True, ""
        cli = self.cm_node.create_client(SwitchController, self.cm_name + "/switch_controller")
        try:
            if not cli.wait_for_service(timeout_sec=2.0):
                self.get_logger().warn("controller_manager not found - commands will be checked for jumps only")
                return True, ""
            time.sleep(0.15)                      # let /ferro_hw/joint_states carry the enabled pose
            for deact, act in ((self.restart, []), ([], self.restart)):
                r = SwitchController.Request()
                r.deactivate_controllers, r.activate_controllers = deact, act
                r.strictness = SwitchController.Request.BEST_EFFORT
                r.timeout.sec = 3
                fut = cli.call_async(r)
                end = time.time() + 5.0
                while not fut.done() and time.time() < end:
                    time.sleep(0.01)
                if not fut.done() or not fut.result().ok:
                    return False, "switch_controller %s failed" % ("deactivate" if deact else "activate")
            return True, ""
        finally:
            self.cm_node.destroy_client(cli)

    # ------------------------------------------------------------------ publishing
    def _publish_loop(self):
        period = 1.0 / self.rate_pub
        nxt = time.monotonic()
        while self.run and rclpy.ok():
            nxt += period
            try:
                self._publish()
            except Exception as e:
                if rclpy.ok():
                    self.get_logger().error("publish: %s" % e, throttle_duration_sec=2.0)
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 0.5:
                nxt = time.monotonic()

    def _publish(self):
        if any(math.isnan(j.pos) for j in self.joints):
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [j.name for j in self.joints]
        js.position = [j.pos for j in self.joints]
        js.velocity = [j.vel for j in self.joints]
        js.effort = [(j.x["tq"] or 0) / 1000.0 * j.rated_torque * j.dir for j in self.joints]
        self.pub_js.publish(js)
        self._ds_count += 1
        if self._ds_count % max(1, int(self.rate_pub / 50)) == 0:       # drive states at ~50 Hz
            self.pub_ds.publish(self._drive_states(js.header.stamp))

    def _ds_slow(self):
        if any(math.isnan(j.pos) for j in self.joints):
            self.pub_ds.publish(self._drive_states(self.get_clock().now().to_msg()))
            self.get_logger().warn("waiting for drives: " + ", ".join(
                j.label for j in self.joints if math.isnan(j.pos)), throttle_duration_sec=5.0)

    def _drive_states(self, stamp):
        m = DriveStates()
        m.header.stamp = stamp
        m.armed, m.calibrated, m.loop_hz, m.message = self.armed, bool(self.calibrated), float(self.loop_hz), self.message
        nan = float("nan")
        for j in self.joints:
            d = DriveState()
            d.joint, d.channel, d.node_id = j.name, j.ch, j.node
            d.online, d.enabled = j.online, j.enabled
            sw = j.sw or 0
            d.statusword, d.fault, d.target_reached = sw, bool(sw & 0x08), bool(sw & 0x400)
            d.state = ds402(j.sw)
            d.mode = int(j.x["mode"] or 0)
            d.error_code = int(j.x["err"] or 0)
            d.error_text = fault_text(j.x["err"])
            d.position_counts = int(j.counts or 0)
            d.position, d.velocity = float(j.pos), float(j.vel)
            tq = j.x["tq"]
            d.torque_percent = nan if tq is None else tq / 10.0
            d.torque = nan if tq is None else tq / 1000.0 * j.rated_torque * j.dir
            d.current = nan if j.x["cur"] is None else j.x["cur"] * self.current_scale
            d.dc_voltage = nan if j.x["vdc"] is None else j.x["vdc"] / 1000.0
            d.temperature = nan if j.x["temp"] is None else float(j.x["temp"])
            c = j.cmd if self.armed else None
            d.command = nan if c is None else float(c)
            d.following_error = nan if c is None else float(c - j.pos)
            m.drives.append(d)
        return m

    def shutdown(self):
        self.run = False
        if self.armed:
            self.trip("driver shutdown")
        time.sleep(0.05)
        try:
            self.bus.close()
        except Exception:
            pass


def main(args=None):
    import sys
    sys.setswitchinterval(0.0005)        # many I/O threads: hand the GIL over quickly (lower SDO latency)
    rclpy.init(args=args)
    node = CanBridge()
    ex = SingleThreadedExecutor()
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
