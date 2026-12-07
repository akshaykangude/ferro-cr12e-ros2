"""
ferro_session - careful first motion on a real arm whose limits / stopping points are not known yet.

  1) capture   read the pose of the (DISABLED) arm and write a session window:
               every joint may move only  captured pose +- <deg>  at <= <vel-deg> deg/s
                 ros2 run ferro_driver ferro_session capture --deg 20 --vel-deg 5
               -> ~/.ros/ferro_session_limits.yaml   (then relaunch real.launch.py with limits_file:=...)

  2) step      interactive joint-by-joint moves; NOTHING moves until you type  y
                 ros2 run ferro_driver ferro_session step --max-step 5
               commands:  s = status   e = enable drives   d = disable drives
                          2 +5  = move joint 2 by +5 deg (asks for confirmation)   q = quit
               Ctrl+C while moving = quick stop + disable all drives.
"""
import argparse
import math
import os
import sys
import time

import yaml

DEFAULT_FILE = os.path.expanduser("~/.ros/ferro_session_limits.yaml")
JOINTS = ["joint_%d" % i for i in range(1, 7)]


def _master():
    from ament_index_python.packages import get_package_share_directory
    p = os.path.join(get_package_share_directory("ferro_description"), "config", "joint_limits.yaml")
    with open(p) as f:
        return yaml.safe_load(f)["joint_limits"]


# ------------------------------------------------------------------------------------------ capture
def capture(args):
    import rclpy
    from rclpy.node import Node
    from ferro_msgs.msg import DriveStates

    rclpy.init()
    node = Node("ferro_session_capture")
    msgs = []
    node.create_subscription(DriveStates, "/ferro_driver/drive_states", lambda m: msgs.append(m), 50)
    print("reading /ferro_driver/drive_states for %.1f s (arm must stand still) ..." % args.seconds)
    end = time.time() + args.seconds + 5.0
    t_first = None
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if msgs and t_first is None:
            t_first = time.time()
        if t_first and time.time() - t_first >= args.seconds:
            break
    node.destroy_node()
    rclpy.shutdown()
    if not msgs:
        print("NO DATA: is the driver running?  ros2 launch ferro_bringup real.launch.py monitor:=true")
        return 2

    last = msgs[-1]
    by = {d.joint: d for d in last.drives}
    problems = []
    for j in JOINTS:
        d = by.get(j)
        if d is None or not d.online:
            problems.append("%s: no answer from the drive (check wiring / node id)" % j)
        elif d.fault:
            problems.append("%s: drive FAULT %s %s" % (j, d.error_code, d.error_text))
    if problems:
        print("CANNOT CAPTURE:\n  " + "\n  ".join(problems))
        return 2

    pos = {j: [] for j in JOINTS}
    for m in msgs:
        for d in m.drives:
            if d.joint in pos and d.online:
                pos[d.joint].append(d.position)
    moving = {j: max(v) - min(v) for j, v in pos.items() if v}
    if any(x > math.radians(0.5) for x in moving.values()):
        print("ARM IS MOVING (spread %s deg) - wait until it stands still" %
              {j: round(math.degrees(x), 2) for j, x in moving.items()})
        return 2
    q = {j: sum(v) / len(v) for j, v in pos.items()}

    master = _master()
    w, v = math.radians(args.deg), math.radians(args.vel_deg)
    # "calibrated" only counts when a zero-calibration file really exists (a session launch with
    # require_calibration:=false also reports calibrated=true)
    cal = bool(last.calibrated) and os.path.exists(os.path.expanduser(args.calibration_file)) \
        and not args.ignore_calibration
    table = {}
    zero = {}
    for j in JOINTS:
        lo, hi = q[j] - w, q[j] + w
        if args.toward_zero:
            # nearest encoder-equivalent zero (multiple of 360 deg): e.g. -238.6 deg -> -360 deg, NOT 0 deg
            # (driving J3 the long way round to 0 would bend the elbow into the upper arm)
            z = round(q[j] / (2 * math.pi)) * 2 * math.pi
            zero[j] = z
            m = math.radians(args.margin)
            lo, hi = min(lo, z - m), max(hi, z + m)
        if cal:                                   # calibrated: never wider than the master window
            lo, hi = max(lo, master[j]["lower"]), min(hi, master[j]["upper"])
        e = master[j]
        vp = min(v, e["velocity"])
        # planning_velocity: MoveIt / ferro_session step plan with it, and the driver trips on ACTUAL speed
        #   > 1.3 x planning_velocity + 0.05 rad/s.
        # velocity: command clamp in ros2_control (3x: catches wild commands, but does not trim the tiny
        #   step where a new plan starts from the measured pose instead of the last command)
        table[j] = {"lower": round(lo, 5), "upper": round(hi, 5), "velocity": round(min(3.0 * vp, e["velocity"]), 5),
                    "planning_velocity": round(vp, 5),
                    "effort": e["effort"], "damping": e["damping"], "friction": e["friction"]}

    out = os.path.expanduser(args.file)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        f.write("# FERRO session window - captured %s\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
        f.write("# every joint: captured pose +- %.1f deg, planned at <= %.1f deg/s, driver trips above ~%.0f deg/s\n"
                % (args.deg, args.vel_deg, 1.3 * args.vel_deg + math.degrees(0.05)))
        f.write("# zero calibration: %s%s\n" % ("yes" if cal else "NO",
                "" if cal else " -> angles are raw encoder angles; RViz may not match the real pose"))
        f.write("# RE-CAPTURE after calibrate_zero or after moving the arm by other means.\n")
        if zero:
            f.write("# toward-zero window: path from the captured pose to the nearest zero (+-%.1f deg margin)\n"
                    % args.margin)
            f.write("# zero_targets_deg: %s\n" % {j: round(math.degrees(z), 1) for j, z in zero.items()})
        f.write("# captured pose (start values for ros2_control):\n")
        for j in JOINTS:
            f.write("%s: %.6f\n" % (j, q[j]))
        yaml.safe_dump({"joint_limits": table}, f, default_flow_style=None, sort_keys=False)

    print("\n%-8s %10s %10s %10s %9s %10s" % ("joint", "now [deg]", "min [deg]", "max [deg]", "v [deg/s]",
                                             "zero [deg]" if zero else ""))
    for j in JOINTS:
        t = table[j]
        print("%-8s %10.2f %10.2f %10.2f %9.1f %10s" % (j, math.degrees(q[j]), math.degrees(t["lower"]),
                                                       math.degrees(t["upper"]), math.degrees(t["planning_velocity"]),
                                                       ("%.1f" % math.degrees(zero[j])) if zero else ""))
    print("\nwritten: %s" % out)
    if not cal:
        print("NOTE: driver not calibrated - the window is relative to the raw encoder reading (safe), but the")
        print("      RViz model shows encoder angles, so MoveIt's floor/self-collision check is NOT reliable.")
    print("\nNext: stop the running launch (Ctrl+C) and start the session:")
    print("  ros2 launch ferro_bringup real.launch.py monitor:=true jog:=false limits_file:=%s%s"
          % (out, "" if cal else " require_calibration:=false"))
    return 0


# ------------------------------------------------------------------------------------------ step
class Stepper:
    def __init__(self, args):
        from ferro_sdk import Ferro
        self.a = args
        print("connecting ...")
        self.r = Ferro(connect_timeout=20.0)
        self.names = self.r.group_joints()
        self.lim = self.r.joint_limits()
        end = time.time() + 5.0                      # first drive_states for the status table
        while self.r.drive_states() is None and time.time() < end:
            time.sleep(0.05)

    def ds(self):
        m = self.r.drive_states()
        return {d.joint: d for d in m.drives} if m else {}

    def status(self):
        q = self.r.joints()
        d = self.ds()
        m = self.r.drive_states()
        print("\n  armed: %s   calibrated: %s   %s" % (
            m.armed if m else "?", m.calibrated if m else "?", (m.message if m else "no drive_states")))
        print("  %-3s %9s %9s %9s %8s %8s %7s  %s" % ("J", "now[deg]", "min", "max", "room-", "room+", "torque%", "drive"))
        for i, n in enumerate(self.names):
            lo, hi = self.lim[n]["lower"], self.lim[n]["upper"]
            dd = d.get(n)
            print("  %-3d %9.2f %9.2f %9.2f %8.2f %8.2f %7s  %s" % (
                i + 1, math.degrees(q[i]), math.degrees(lo), math.degrees(hi),
                math.degrees(q[i] - lo), math.degrees(hi - q[i]),
                ("%.1f" % dd.torque_percent) if dd else "-",
                ("FAULT %s" % dd.error_text if dd and dd.fault else (dd.state if dd else "?"))))
        print()

    def window_ok(self):
        wide = [n for n in self.names if self.lim[n]["upper"] - self.lim[n]["lower"] > math.radians(2 * self.a.max_window + 1)]
        if wide and not self.a.no_window_check:
            print("REFUSING: no session window loaded (%s allow more than +-%g deg)." % (", ".join(wide), self.a.max_window))
            print("  1) ros2 run ferro_driver ferro_session capture")
            print("  2) relaunch real.launch.py with limits_file:=%s" % DEFAULT_FILE)
            return False
        return True

    @staticmethod
    def ask(prompt):
        try:
            return input(prompt).strip().lower()
        except EOFError:
            return "q"

    def enable(self):
        if self.r.ready:
            print("  already enabled")
            return
        print("  ENABLE releases the brakes and the drives hold the current pose.")
        if self.ask("  type y to ENABLE all drives: ") != "y":
            print("  cancelled")
            return
        res = self.r.enable()
        print("  enable: %s" % res.message)

    def disable(self):
        res = self.r.disable()
        print("  disable: %s" % res.message)

    def move(self, i, delta_deg):
        n = self.names[i]
        if abs(delta_deg) > self.a.max_step:
            print("  refused: step %.1f deg > --max-step %.1f deg" % (delta_deg, self.a.max_step))
            return
        if not self.r.ready:
            print("  drives are not enabled (type e)")
            return
        q0 = self.r.joints()
        tgt = list(q0)
        tgt[i] += math.radians(delta_deg)
        lo, hi = self.lim[n]["lower"], self.lim[n]["upper"]
        guard = math.radians(0.5)
        if not (lo + guard <= tgt[i] <= hi - guard):
            print("  refused: target %.2f deg is outside the window [%.2f, %.2f] (0.5 deg guard)"
                  % (math.degrees(tgt[i]), math.degrees(lo), math.degrees(hi)))
            return
        vlim = min(self.lim[n]["velocity"], math.radians(self.a.vel_deg))
        d = abs(tgt[i] - q0[i])
        T = max(1.0, 1.5 * d / (0.8 * vlim))            # cubic segment: peak = 1.5 * mean speed
        coll = "not checked"
        try:
            ok, pairs = self.r.check_state(tgt)
            coll = "free" if ok else "COLLISION in model: %s" % ", ".join("%s/%s" % p for p in pairs)
        except Exception as e:  # noqa: BLE001
            coll = "not checked (%s)" % e
        print("  J%d: %.2f -> %.2f deg (%+.2f), peak %.1f deg/s, %.1f s.  model check: %s"
              % (i + 1, math.degrees(q0[i]), math.degrees(tgt[i]), delta_deg, math.degrees(1.5 * d / T), T, coll))
        if self.ask("  type y to MOVE: ") != "y":
            print("  cancelled")
            return
        m = self.r.execute_joint_trajectory([tgt], [T], velocities=[[0.0] * len(tgt)], wait=False)
        try:
            res = m.result(timeout=T + 10.0)
        except KeyboardInterrupt:
            self.r.estop()
            print("\n  QUICK STOP - drives disabled")
            return
        q1 = self.r.joints()
        dd = self.ds().get(n)
        print("  %s: J%d now %.2f deg (error to target %.3f deg)%s" % (
            "done" if res else "FAILED: %s" % (res.message if res else "timeout"),
            i + 1, math.degrees(q1[i]), math.degrees(q1[i] - tgt[i]),
            ("   torque %.1f %%" % dd.torque_percent) if dd else ""))

    def loop(self):
        print(__doc__.split("2) step")[1])
        self.status()
        if not self.window_ok():
            return 2
        while True:
            c = self.ask("ferro> ")
            try:
                if c in ("q", "quit", "exit"):
                    break
                if c in ("s", ""):
                    self.status()
                elif c == "e":
                    self.enable()
                elif c == "d":
                    self.disable()
                elif c in ("h", "help", "?"):
                    print(__doc__.split("2) step")[1])
                else:
                    p = c.replace("j", "").split()
                    if len(p) != 2:
                        print("  ?  (example: 2 +5   = joint 2 by +5 deg)")
                        continue
                    i = int(p[0]) - 1
                    if not 0 <= i < len(self.names):
                        print("  joint must be 1..%d" % len(self.names))
                        continue
                    self.move(i, float(p[1]))
            except KeyboardInterrupt:
                self.r.estop()
                print("\n  QUICK STOP - drives disabled")
            except ValueError as e:
                print("  %s" % e)
        if self.r.is_real and self.r.ready and self.ask("disable drives before leaving? [Y/n]: ") != "n":
            self.disable()
        self.r.shutdown()
        return 0


def main(argv=None):
    ap = argparse.ArgumentParser(prog="ferro_session", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture", help="read the current pose and write the session window")
    c.add_argument("--deg", type=float, default=20.0, help="window half-width per joint [deg]")
    c.add_argument("--vel-deg", type=float, default=5.0, help="max joint speed [deg/s]")
    c.add_argument("--seconds", type=float, default=1.0, help="averaging time")
    c.add_argument("--file", default=DEFAULT_FILE)
    c.add_argument("--ignore-calibration", action="store_true", help="never clip to the master table")
    c.add_argument("--calibration-file", default="~/.ros/ferro_calibration.yaml")
    c.add_argument("--toward-zero", action="store_true",
                   help="widen each window to also cover the path to the nearest zero (multiple of 360 deg)")
    c.add_argument("--margin", type=float, default=5.0, help="extra degrees beyond the zero target")
    s = sub.add_parser("step", help="interactive joint-by-joint moves with confirmation")
    s.add_argument("--max-step", type=float, default=5.0, help="largest single move [deg]")
    s.add_argument("--vel-deg", type=float, default=5.0, help="max joint speed for the moves [deg/s]")
    s.add_argument("--max-window", type=float, default=30.0,
                   help="refuse to run if any joint window is wider than +- this [deg]")
    s.add_argument("--no-window-check", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "capture":
        sys.exit(capture(a))
    sys.exit(Stepper(a).loop())


if __name__ == "__main__":
    main()
