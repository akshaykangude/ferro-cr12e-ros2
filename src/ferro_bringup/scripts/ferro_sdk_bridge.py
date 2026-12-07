#!/usr/bin/env python3
"""ferro_sdk_bridge - ROS 2 driver node for the FERRO arm built on the FERRO SDK drive layer.

Drop-in replacement for ferro_driver/can_bridge (same node name 'ferro_driver', same topics and services):
  publishes  /ferro_hw/joint_states      (position, velocity, effort - read by the ros2_control topic hardware)
             /ferro_driver/drive_states  (ferro_msgs/DriveStates: loop rate, current, following error, alarms)
  subscribes /ferro_hw/joint_commands    (position commands from ros2_control / the trajectory controller)
  services   /ferro_driver/{enable, disable, stop, quick_stop, fault_reset, calibrate_zero}   (std_srvs/Trigger)

Why: the SDK driver streams the drives with PDOs (driver mode 'pdo': one SYNC + PDO frames every 10 ms, no SDO
round trips) in its OWN PROCESS. That gives a steady ~100 Hz on every joint even over slow USB links (WSL /
usbipd: 5 ms per SDO round trip -> can_bridge only reaches ~20-30 Hz there, which made the motion jerky).

Start:  ros2 launch ferro_bringup real.launch.py bridge:=sdk           (or program.launch.py bridge:=sdk)
Parameters: ferro_config (ferro_robot.yaml, default: found next to the FERRO SDK), mode (pdo | pp | ip),
            transport (canalyst | sim), publish_rate (Hz), process (true), controllers_to_restart.
"""
import glob
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


def find_sdk():
    try:
        import ferro  # noqa: F401
        return os.path.dirname(os.path.dirname(os.path.abspath(ferro.__file__)))
    except ImportError:
        pass
    home = os.path.expanduser("~")
    cands = [os.environ.get("FERRO_SDK", "")]
    for base in (home, os.path.join(home, "Documents")):
        cands += [os.path.join(base, "FERRO_Product", "02_Python_SDK"),
                  os.path.join(base, "FERRO_Product_v2.0", "FERRO_Product", "02_Python_SDK")]
    cands += sorted(glob.glob("/mnt/c/Users/*/Documents/project/FERRO/FERRO_Test_v3.0/02_Python_SDK"))
    cands += sorted(glob.glob("/mnt/c/Users/*/Documents/project/FERRO/FERRO_Stable_v2.0/02_Python_SDK"))
    for c in cands:
        if c and os.path.isfile(os.path.join(c, "ferro", "__init__.py")):
            sys.path.insert(0, c)
            return c
    raise RuntimeError("FERRO SDK not found - set FERRO_SDK=/path/to/FERRO_Product/02_Python_SDK")


class Bridge(Node):
    def __init__(self):
        super().__init__("ferro_driver")
        gp = lambda n, d: self.declare_parameter(n, d).value   # noqa: E731
        sdk = find_sdk()
        from ferro.config import RobotConfig
        cfg_path = gp("ferro_config", "") or ""
        if not cfg_path:
            for c in (os.path.join(sdk, "..", "01_Windows_App", "config", "ferro_robot.yaml"),
                      os.path.join(sdk, "..", "05_Configuration", "ferro_robot.yaml")):
                if os.path.isfile(c):
                    cfg_path = os.path.abspath(c)
                    break
        cfg = RobotConfig.load(cfg_path) if cfg_path else RobotConfig.default()
        mode = str(gp("mode", "pdo"))
        cfg["driver"]["mode"] = mode
        use_proc = bool(gp("process", True))
        cfg["driver"]["process"] = use_proc
        sim = str(gp("transport", "canalyst")) == "sim"
        self.rate_pub = float(gp("publish_rate", 200.0))
        self.restart = list(gp("controllers_to_restart", ["arm_controller"]))
        self.cm_name = str(gp("controller_manager", "/controller_manager"))
        self.current_scale = float(gp("current_scale", 0.1))
        if use_proc:
            from ferro.drive_proc import ProcDriveController as DC
        else:
            from ferro.drive import DriveController as DC
        from ferro.canopen import ds402, fault_text
        self.ds402, self.fault_text = ds402, fault_text
        self.dc = DC(cfg, simulate=sim, log=self._log)
        self.dc.on_trip = lambda why: self.get_logger().error("SAFETY STOP -> quick stop + disable ALL: %s" % why)
        self.names = [j.name for j in self.dc.joints]
        self.cmd = [None] * len(self.names)
        self.get_logger().info("FERRO SDK bridge: config %s, driver mode %s, %s, %s" % (
            cfg_path or "built-in", mode, "own process" if use_proc else "threads", "SIMULATED drives" if sim else "CANalyst-II"))
        if not self.dc.wait_online(5.0):
            self.get_logger().error("drives not answering: %s" % ", ".join(j.label for j in self.dc.joints if not j.online))
        else:
            self.get_logger().info("%d drives online: %s" % (len(self.names), ", ".join(j.label for j in self.dc.joints)))

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub_js = self.create_publisher(JointState, "/ferro_hw/joint_states", qos)
        try:
            from ferro_msgs.msg import DriveState, DriveStates
            self.DS, self.DSS = DriveState, DriveStates
            self.pub_ds = self.create_publisher(DriveStates, "~/drive_states", 10)
        except ImportError:
            self.pub_ds = None
        self.create_subscription(JointState, "/ferro_hw/joint_commands", self._on_cmd, qos)
        for name, fn in [("enable", self.srv_enable), ("disable", self.srv_disable), ("stop", self.srv_stop),
                         ("quick_stop", self.srv_stop), ("fault_reset", self.srv_fault_reset),
                         ("calibrate_zero", self.srv_calibrate)]:
            self.create_service(Trigger, "~/" + name, fn)
        # controller_manager client on its own node + executor (a blocking service callback can wait for it)
        self.cm_node = rclpy.create_node("ferro_sdk_bridge_cm", use_global_arguments=False)
        self.cm_exec = SingleThreadedExecutor()
        self.cm_exec.add_node(self.cm_node)
        threading.Thread(target=self.cm_exec.spin, daemon=True).start()
        self.run = True
        threading.Thread(target=self._publish_loop, daemon=True).start()

    def _log(self, text, level="info"):
        lg = self.get_logger()
        (lg.error if level == "error" else lg.warn if level == "warning" else lg.info)(str(text))

    # ------------------------------------------------------------------ commands
    def _on_cmd(self, m):
        if not self.dc.armed:
            return
        try:
            q = [m.position[m.name.index(n)] for n in self.names]
        except (ValueError, IndexError):
            return
        self.cmd = q
        self.dc.command(q, None)

    # ------------------------------------------------------------------ publishing
    def _publish_loop(self):
        period = 1.0 / self.rate_pub
        nxt = time.monotonic()
        k = 0
        while self.run and rclpy.ok():
            nxt += period
            try:
                self._publish(k)
            except Exception as e:  # noqa: BLE001
                if rclpy.ok():
                    self.get_logger().error("publish: %s" % e, throttle_duration_sec=2.0)
            k += 1
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 0.5:
                nxt = time.monotonic()

    def _publish(self, k):
        js_ = self.dc.joints
        pos = [j.pos for j in js_]
        if any(p != p for p in pos):
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.names)
        js.position = [float(p) for p in pos]
        js.velocity = [float(j.vel) for j in js_]
        eff = []
        for j in js_:
            tq = j.x["tq"]
            eff.append(0.0 if tq is None else tq / 1000.0 * j.rated_torque * j.dir)
        js.effort = eff
        self.pub_js.publish(js)
        if self.pub_ds is not None and k % max(1, int(self.rate_pub / 50)) == 0:
            self.pub_ds.publish(self._drive_states(js.header.stamp))

    def _drive_states(self, stamp):
        nan = float("nan")
        m = self.DSS()
        m.header.stamp = stamp
        m.armed, m.calibrated, m.loop_hz = bool(self.dc.armed), True, float(self.dc.loop_hz)
        m.message = str(self.dc.message)
        for i, j in enumerate(self.dc.joints):
            d = self.DS()
            x = j.x
            sw = j.sw or 0
            d.joint, d.channel, d.node_id = j.name, int(j.ch), int(j.node)
            d.online, d.enabled = bool(j.online), bool(j.enabled)
            d.statusword, d.fault, d.target_reached = int(sw), bool(sw & 0x08), bool(sw & 0x400)
            d.state = self.ds402(j.sw)
            d.mode = int(x["mode"] or 0)
            d.error_code = int(x["err"] or 0)
            d.error_text = self.fault_text(x["err"])
            d.position_counts = int(j.counts or 0)
            d.position, d.velocity = float(j.pos), float(j.vel)
            tq = x["tq"]
            d.torque_percent = nan if tq is None else tq / 10.0
            d.torque = nan if tq is None else tq / 1000.0 * j.rated_torque * j.dir
            d.current = nan if x["cur"] is None else x["cur"] * self.current_scale
            d.dc_voltage = nan if x["vdc"] is None else x["vdc"] / 1000.0
            d.temperature = nan
            c = self.cmd[i] if self.dc.armed else None
            d.command = nan if c is None else float(c)
            d.following_error = nan if c is None else float(c - j.pos)
            m.drives.append(d)
        return m

    # ------------------------------------------------------------------ services
    def _restart_controllers(self):
        """restart the trajectory controller so its hold target = the pose we just enabled at"""
        if not self.restart:
            return True, ""
        try:
            from controller_manager_msgs.srv import SwitchController
        except ImportError:
            return True, ""
        cli = self.cm_node.create_client(SwitchController, self.cm_name + "/switch_controller")
        try:
            if not cli.wait_for_service(timeout_sec=2.0):
                return True, ""
            time.sleep(0.15)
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
                    return False, "switch_controller failed"
            return True, ""
        finally:
            self.cm_node.destroy_client(cli)

    def srv_enable(self, req, res):
        ok, msg = self.dc.enable()
        if ok:
            self.cmd = [j.pos for j in self.dc.joints]
            ok2, m2 = self._restart_controllers()
            if not ok2:
                msg += " (" + m2 + ")"
        self._log(msg, "info" if ok else "error")
        res.success, res.message = bool(ok), str(msg)
        return res

    def srv_disable(self, req, res):
        ok, msg = self.dc.disable()
        self._log(msg)
        res.success, res.message = bool(ok), str(msg)
        return res

    def srv_stop(self, req, res):
        self.dc.trip("stop service")
        res.success, res.message = True, "quick stop + disabled"
        return res

    def srv_fault_reset(self, req, res):
        ok, msg = self.dc.fault_reset()
        res.success, res.message = bool(ok), str(msg)
        return res

    def srv_calibrate(self, req, res):
        ok, msg = self.dc.calibrate_zero()
        res.success, res.message = bool(ok), str(msg)
        return res

    def shutdown(self):
        self.run = False
        try:
            if self.dc.armed:
                self.dc.trip("ROS shutdown")
            self.dc.close()
        except Exception:  # noqa: BLE001
            pass


def main():
    rclpy.init()
    node = Bridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, Exception):  # noqa: BLE001
        pass
    finally:
        node.shutdown()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
