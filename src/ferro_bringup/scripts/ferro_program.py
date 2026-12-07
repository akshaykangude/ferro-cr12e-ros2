#!/usr/bin/env python3
"""ferro_program - run a FERRO Studio program (.json) from the terminal through ROS 2 (RViz shows the arm).

The motion is planned with the FERRO SDK (the same synchronised PTP / LIN / FREE laws, limits, collision and
singularity checks as FERRO Studio) and executed by ros2_control (/arm_controller/follow_joint_trajectory),
so the arm moves exactly as in FERRO Studio.

  1) start the robot (RViz opens):
       ros2 launch ferro_bringup program.launch.py program:=~/Test.json transport:=sim    # simulated drives
       ros2 launch ferro_bringup program.launch.py program:=~/Test.json                   # REAL ARM
     or, with the robot already running (real.launch.py / mock), from a second terminal:
       ros2 run ferro_bringup ferro_program.py ~/Test.json --loops 3

  options:
    --loops N          cycles (default 1; 0 = forever, Ctrl+C stops)
    --start K          first step of the first cycle (0-based)
    --speed-cap F      max speed fraction (default: motion.real_speed_cap of the config = 0.25, like FERRO Studio
                       on the real arm). 1.0 = the program speeds unchanged
    --record DIR       save a recording (FERRO Studio format, open it in FERRO Studio: Graphs > Open rec)
    --dry-run          plan and check every step, move nothing
    --no-enable        do not call /ferro_driver/enable (e.g. mock hardware)
    --keep-enabled     stay enabled at the end (default: disable)
    --config FILE      ferro_robot.yaml (default: found next to the FERRO SDK)

Ctrl+C stops the motion at once (goal cancelled -> controlled stop) and disables the drives.
Step types: ptp / free / lin with "joints_deg" or "pose" [x y z (m), roll pitch yaw (deg)], and wait.
"""
import argparse
import glob
import json
import math
import os
import sys
import threading
import time


# ------------------------------------------------------------------ FERRO SDK (planning)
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
    sys.exit("FERRO SDK not found. Copy the FERRO_Product folder to your home folder, or set\n"
             "  export FERRO_SDK=/path/to/FERRO_Product/02_Python_SDK\n"
             "or install it:  pip install -e /path/to/FERRO_Product/02_Python_SDK")


def find_config(sdk, given):
    if given:
        return os.path.expanduser(given)
    for c in (os.path.join(sdk, "..", "01_Windows_App", "config", "ferro_robot.yaml"),
              os.path.join(sdk, "..", "05_Configuration", "ferro_robot.yaml")):
        if os.path.isfile(c):
            return os.path.abspath(c)
    return None


def main():
    ap = argparse.ArgumentParser(description="run a FERRO Studio program through ROS 2")
    ap.add_argument("program")
    ap.add_argument("--loops", type=int, default=1)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--speed-cap", type=float, default=None)
    ap.add_argument("--record", default="")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--no-enable", action="store_true")
    ap.add_argument("--keep-enabled", action="store_true")
    ap.add_argument("--config", default="")
    a, _ros = ap.parse_known_args()

    sdk = find_sdk()
    import numpy as np
    from ferro import Robot
    cfg = find_config(sdk, a.config)
    planner = Robot(cfg, mode="sim", log=lambda *x: None)       # planning only - no hardware
    cap = a.speed_cap if a.speed_cap is not None else float(planner.cfg["motion"]["real_speed_cap"])
    prog_path = os.path.expanduser(a.program)
    with open(prog_path) as f:
        d = json.load(f)
    steps = d["steps"] if isinstance(d, dict) else d
    print("program %s: %d steps, loops %s, speed cap %.0f %%, config %s" % (
        os.path.basename(prog_path), len(steps), a.loops or "forever", cap * 100, cfg or "built-in"), flush=True)

    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node("ferro_program")
    names = ["joint_%d" % i for i in range(1, 7)]
    lock = threading.Lock()
    S = {"t": [], "q": [], "qd": [], "qc": [], "tq": []}
    last_cmd = [None]
    T0 = [None]

    def on_js(m):
        if not all(n in m.name for n in names):
            return
        idx = [m.name.index(n) for n in names]
        now = time.monotonic()
        with lock:
            if T0[0] is None:
                T0[0] = now
            S["t"].append(now - T0[0])
            S["q"].append([m.position[i] for i in idx])
            S["qd"].append([m.velocity[i] if len(m.velocity) > i else float("nan") for i in idx])
            S["tq"].append([m.effort[i] if len(m.effort) > i else float("nan") for i in idx])
            S["qc"].append(list(last_cmd[0]) if last_cmd[0] is not None else [float("nan")] * 6)
            if not a.record and len(S["t"]) > 10:          # keep memory flat when not recording
                for k in S:
                    del S[k][:-10]

    def on_cmd(m):
        if all(n in m.name for n in names):
            last_cmd[0] = [m.position[m.name.index(n)] for n in names]

    node.create_subscription(JointState, "/joint_states", on_js, 200)
    node.create_subscription(JointState, "/ferro_hw/joint_commands", on_cmd, 200)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    def call(srv, timeout=15.0):
        c = node.create_client(Trigger, srv)
        if not c.wait_for_service(timeout_sec=timeout):
            return False, "service %s not available" % srv
        f = c.call_async(Trigger.Request())
        end = time.time() + timeout
        while not f.done() and time.time() < end:
            time.sleep(0.02)
        return (f.result().success, f.result().message) if f.done() else (False, "no answer from " + srv)

    def current_q():
        with lock:
            return np.array(S["q"][-1]) if S["q"] else None

    print("waiting for /joint_states ...", flush=True)
    end = time.time() + 30
    while current_q() is None and time.time() < end:
        time.sleep(0.05)
    if current_q() is None:
        sys.exit("no /joint_states - is the robot launched?  (ros2 launch ferro_bringup program.launch.py ...)")

    ac = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
    if not a.dry_run:
        if not ac.wait_for_server(timeout_sec=30):
            sys.exit("/arm_controller/follow_joint_trajectory not available")
        if not a.no_enable:
            ok, msg = call("/ferro_driver/enable")
            print("enable:", msg, flush=True)
            if not ok:
                sys.exit("could not enable the drives: " + msg)
            time.sleep(1.0)

    goal = [None]

    def plan(st, q0):
        typ = st.get("type", "ptp")
        sp = min(float(st.get("speed", planner.speed)), cap)
        pr = st.get("profile")
        if "joints_deg" in st:
            if typ == "free":
                return planner.plan_free(st["joints_deg"], deg=True, speed=sp, profile=pr, start=q0)
            return planner.plan_joints(st["joints_deg"], deg=True, speed=sp, profile=pr, start=q0)
        p = st["pose"]
        return planner.plan_pose(p[:3], p[3:6], deg=True, linear_move=(typ == "lin"), speed=sp, profile=pr,
                                 start=q0)

    def execute(tr):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = names
        k = max(1, int(round(0.02 / max(1e-3, tr.t[1] - tr.t[0])))) if len(tr.t) > 1 else 1
        idx = list(range(0, len(tr.t), k))
        if idx[-1] != len(tr.t) - 1:
            idx.append(len(tr.t) - 1)
        for i in idx:
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in tr.q[i]]
            p.velocities = [float(v) for v in tr.qd[i]] if i != idx[-1] else [0.0] * 6
            t = float(tr.t[i])
            p.time_from_start.sec, p.time_from_start.nanosec = int(t), int((t - int(t)) * 1e9)
            g.trajectory.points.append(p)
        fut = ac.send_goal_async(g)
        while not fut.done():
            time.sleep(0.005)
        h = fut.result()
        if not h.accepted:
            raise RuntimeError("trajectory rejected by the controller")
        goal[0] = h
        rf = h.get_result_async()
        while not rf.done():
            time.sleep(0.005)
        goal[0] = None
        code = rf.result().result.error_code
        if code != 0:
            raise RuntimeError("controller stopped the motion (error code %d: %s)"
                               % (code, rf.result().result.error_string or "path / goal tolerance"))

    events, cycles = [], []
    loop, err = 0, None
    t_all = time.monotonic()
    try:
        while not a.loops or loop < a.loops:
            tc = time.monotonic()
            q_plan = current_q()
            for k, st in enumerate(steps):
                if loop == 0 and k < a.start:
                    continue
                with lock:
                    events.append({"t": round(S["t"][-1], 4) if S["t"] else 0.0, "loop": loop, "step": k})
                typ = st.get("type", "ptp")
                if typ == "wait":
                    print("  [%d.%d] wait %.1f s" % (loop + 1, k + 1, float(st.get("wait_s", 1.0))), flush=True)
                    if not a.dry_run:
                        time.sleep(float(st.get("wait_s", 1.0)))
                    continue
                if typ == "tool":                    # end-effector action (FERRO Studio): no ROS I/O yet -> skipped
                    print("  [%d.%d] tool action %s - skipped in ROS 2" % (loop + 1, k + 1, st.get("action")), flush=True)
                    continue
                q0 = q_plan if a.dry_run else current_q()
                tr = plan(st, q0)
                tgt = st.get("joints_deg") or st.get("pose")
                print("  [%d.%d] %s %s  %.2f s" % (loop + 1, k + 1, typ, [round(v, 2) for v in tgt], tr.duration),
                      flush=True)
                if a.dry_run:
                    q_plan = tr.q[-1]
                else:
                    execute(tr)
                if st.get("wait_s") and typ != "wait" and not a.dry_run:
                    time.sleep(float(st["wait_s"]))
            ct = time.monotonic() - tc
            with lock:
                cycles.append({"loop": loop, "t": round(S["t"][-1], 4) if S["t"] else 0.0, "cycle_time_s": round(ct, 4)})
            print("cycle %d done  %.2f s" % (loop + 1, ct), flush=True)
            loop += 1
    except KeyboardInterrupt:
        err = "stopped by Ctrl+C"
        print("\nCtrl+C - stopping", flush=True)
        if goal[0] is not None:
            goal[0].cancel_goal_async()
            time.sleep(0.5)
    except Exception as e:  # noqa: BLE001
        err = str(e)
        print("STOPPED:", e, flush=True)
        if goal[0] is not None:
            goal[0].cancel_goal_async()
    if not a.dry_run and not a.no_enable and not a.keep_enabled:
        print("disable:", call("/ferro_driver/disable")[1], flush=True)
    print("%d cycle(s), %.1f s%s" % (loop, time.monotonic() - t_all, (" - " + err) if err else ""), flush=True)

    if a.record and S["t"]:
        with lock:
            t = np.array(S["t"])
            q, qd, qc = (np.degrees(np.array(S[k], float)) for k in ("q", "qd", "qc"))
            tq = np.array(S["tq"], float)
        tcp = np.array([planner.kin.fk(np.radians(x))[:3, 3] * 1000 for x in q])

        def L(x, nd):
            x = np.round(np.asarray(x, float), nd)
            return [[None if v != v else float(v) for v in row] for row in x.tolist()] if x.ndim == 2 else x.tolist()
        out = os.path.expanduser(a.record)
        os.makedirs(out, exist_ok=True)
        path = os.path.join(out, "ros2_rec_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        with open(path, "w") as f:
            json.dump({"format": "ferro-recording-1", "robot": "FERRO", "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                       "mode": "ros2", "note": "ros2 run ferro_program %s%s" % (os.path.basename(prog_path),
                                                                              (" - " + err) if err else ""),
                       "rate_hz": 100, "joints": ["J%d" % i for i in range(1, 7)], "n_samples": int(len(t)),
                       "duration_s": round(float(t[-1]), 4), "program": steps, "events": events, "cycles": cycles,
                       "diag": [], "profile": [], "t": L(t, 4), "q_deg": L(q, 4), "qd_dps": L(qd, 3),
                       "q_cmd_deg": L(qc, 4), "torque_Nm": L(tq, 3), "tcp_mm": L(tcp, 2)}, f, separators=(",", ":"))
        print("recording saved:", path, flush=True)
    rclpy.shutdown()
    return 1 if err and err != "stopped by Ctrl+C" else 0


if __name__ == "__main__":
    sys.exit(main())
