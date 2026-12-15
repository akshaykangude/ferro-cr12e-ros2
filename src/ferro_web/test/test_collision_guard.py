"""
Collision guard of ferro_web without ROS: a fake robot link (joint-linear moves, gravity + inertia torque,
noise, the tool / part load from the same URDF kinematics) runs taught programs.

  python3 test/test_collision_guard.py          (from src/ferro_web)
"""
import math
import os
import shutil
import sys
import tempfile
import threading
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ferro_web import collguard                               # noqa: E402
from ferro_web.core import Core                               # noqa: E402
from ferro_web.urdf_model import UrdfModel                    # noqa: E402

URDF = """<robot name="t"><link name="base"/>
""" + "".join('<link name="l%d"/><joint name="joint_%d" type="revolute"><parent link="%s"/><child link="l%d"/>'
              '<origin xyz="%s" rpy="0 0 0"/><axis xyz="%s"/></joint>' % (
                  i, i, "base" if i == 1 else "l%d" % (i - 1), i, o, a)
              for i, o, a in [(1, "0 0 0.2", "0 0 1"), (2, "0 0 0.15", "0 1 0"), (3, "0 0 0.55", "0 1 0"),
                              (4, "0 0 0.45", "0 0 1"), (5, "0 0 0.1", "0 1 0"), (6, "0 0 0.1", "0 0 1")]) + \
    "</robot>"


class FakeLink:
    def __init__(self):
        self.model = UrdfModel(URDF, lambda n: None)
        self.q = np.radians([0, -10, 60, 0, 30, 0]).astype(float)
        self.qd = np.zeros(6)
        self.acc = np.zeros(6)
        self.stop = threading.Event()
        self.core = None
        self.push = None                 # (joint, N*m, t_from, t_to) wall clock
        self.rng = np.random.default_rng(1)
        self.lock = threading.Lock()

    def tau(self):
        q = self.q
        g = np.array([0.0, 38 * math.sin(q[1]) + 14 * math.sin(q[1] + q[2]), 14 * math.sin(q[1] + q[2]),
                      0.0, 2.5 * math.sin(q[1] + q[2] + q[4]), 0.0])
        inert = np.array([3, 9, 4, 0.4, 0.5, 0.2]) * self.acc
        m, *com = self.core.load() if self.core else [0, 0, 0, 0]
        pl = self.core.coll._payload_torque(q, m, com) if m > 0 else np.zeros(6)
        t = g + inert + pl + self.rng.normal(0, [0.6, 1.0, 0.8, 0.15, 0.15, 0.1])
        if self.push and self.push[2] <= time.time() <= self.push[3]:
            t[self.push[0]] += self.push[1]
        return t

    def snapshot(self):
        with self.lock:
            return {"names": ["joint_%d" % i for i in range(1, 7)], "position": self.q.tolist(),
                    "velocity": self.qd.tolist(), "effort": self.tau().tolist(), "stamp": time.time(),
                    "mode": "mock", "ready": True, "moving": False, "message": "", "drives": [], "warnings": [],
                    "links": {"api": {"ok": True}, "driver": {"ok": False}, "joint_states": {"ok": True}}}

    def trigger(self, name):
        if name in ("stop", "estop"):
            self.stop.set()
        return True, name

    def gripper(self, action):
        return True, action

    def move_joints(self, rad, speed, relative, planner, accel=0.0, profile=None):
        """quintic joint-linear move, 10 ms steps; peak speed ~ speed x 90 deg/s"""
        self.stop.clear()
        self.last_profile = profile
        q0 = self.q.copy()
        q1 = q0 + np.asarray(rad) if relative else np.asarray(rad, float)
        d = q1 - q0
        T = max(0.3, 1.875 * float(np.max(np.abs(d))) / (speed * math.radians(90)))
        t, dt = 0.0, 0.01
        while t < T:
            if self.stop.is_set():
                with self.lock:
                    self.qd[:], self.acc[:] = 0, 0
                return False, "stopped"
            t = min(T, t + dt)
            s = t / T
            with self.lock:
                self.q = q0 + d * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
                qd = d * (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / T
                self.acc = (qd - self.qd) / dt
                self.qd = qd
            time.sleep(dt)
        with self.lock:
            self.qd[:], self.acc[:] = 0, 0
        return True, "done"

    def move_named(self, name, speed, accel=0.0, profile=None):
        return self.move_joints(np.zeros(6), speed, False, "ptp")


def wait_run(core, timeout=120):
    t = time.time()
    time.sleep(0.2)
    while core.run["running"] and time.time() - t < timeout:
        time.sleep(0.05)
    return core.run["msg"]


def main():
    d = tempfile.mkdtemp()
    link = FakeLink()
    core = Core(link, d, operator_pin="op", developer_pin="dev", log=lambda *a: None)
    link.core = core
    core.set_tool("pneumatic")
    core.coll.save_settings({"min": [4, 4, 4, 1.5, 1.5, 1.5], "pct": [10] * 6, "auto_s": 1.0})
    P = {"name": "pick", "points": {"A": [0, -10, 60, 0, 30, 0], "B": [40, -35, 85, 10, -20, 30],
                                    "C": [-30, -5, 50, 0, 50, 0]},
         "steps": [{"type": "ptp", "point": "A", "speed": 0.25}, {"type": "ptp", "point": "B", "speed": 0.25},
                   {"type": "grip", "action": "close", "part_kg": 2.0, "wait_s": 0.3},
                   {"type": "ptp", "point": "C", "speed": 0.25},
                   {"type": "grip", "action": "open", "part_kg": 0.0, "wait_s": 0.3},
                   {"type": "ptp", "point": "A", "speed": 0.25}]}
    core.save_program(P)
    prog = core.load_program("pick")
    res = {}

    # roles: developer PIN gives operator rights + the developer flag
    tok, _ = core.login("dev", "developer")
    assert core.role(tok) == "operator" and core.is_dev(tok)
    tok2, _ = core.login("op", "operator")
    assert core.role(tok2) == "operator" and not core.is_dev(tok2)
    assert core.command({"cmd": "run", "program": "pick", "collision": "record"})[0] is False   # not over ROS

    ok, m = core.run_program(prog, collision="monitor")
    assert not ok and "record it first" in m, m
    ok, m = core.run_program(prog, collision="record")
    assert ok, m
    res["record"] = wait_run(core)
    assert "reference recorded" in res["record"], res["record"]
    info = core.coll.info("pick")
    res["loads"] = info["meta"]["loads"]
    assert res["loads"] == [1.0, 3.0], res["loads"]

    ok, m = core.run_program(prog, loops=2, collision="monitor")
    assert ok, m
    res["clean"] = wait_run(core)
    assert "0 collision stop(s)" in res["clean"], (res["clean"], core.coll.events)
    time.sleep(0.5)
    res["learned"] = core.coll.meta.get("runs")

    # a push of 30 N*m on J2 in step 2 (A -> B): stop, auto reset after 1 s, the same step continues
    def push_later():
        while not (core.run["running"] and core.run["step"] == 1 and core.run["loop"] == 1):
            time.sleep(0.01)
        time.sleep(0.4)
        link.push = (1, 30.0, time.time(), time.time() + 0.6)
    threading.Thread(target=push_later, daemon=True).start()
    q_hit = []
    ok, m = core.run_program(prog, collision="monitor")
    t0 = time.time()
    while core.run["running"]:
        if core.coll.held and not q_hit:
            q_hit.append((time.time(), np.degrees(link.q).round(1), core.coll.event))
        time.sleep(0.01)
    res["push"] = core.run["msg"]
    assert "1 collision stop(s)" in res["push"], (res["push"], core.coll.events)
    assert q_hit and "J2" in q_hit[0][2], q_hit
    assert np.allclose(np.degrees(link.q), [0, -10, 60, 0, 30, 0], atol=0.2)     # program finished at A
    link.push = None

    # heavier part than recorded (2 kg -> 4.5 kg): gravity difference removed, no false stop
    P2 = dict(P)
    P2["steps"] = [dict(s) for s in P["steps"]]
    P2["steps"][2]["part_kg"] = 4.5
    core.save_program(P2)
    ok, m = core.run_program(core.load_program("pick"), collision="monitor")
    assert ok, m
    res["heavier"] = wait_run(core)
    assert "0 collision stop(s)" in res["heavier"], (res["heavier"], core.coll.events)
    # ... and without the correction it would have stopped
    saved = collguard.CollisionGuard._comp
    collguard.CollisionGuard._comp = lambda self, q, a, b: None
    core.coll.save_settings({"reaction": "manual", "learn": False})
    ok, m = core.run_program(core.load_program("pick"), collision="monitor")
    t = time.time()
    while core.run["running"] and not core.coll.held and time.time() - t < 30:
        time.sleep(0.02)
    res["heavier_no_corr"] = core.coll.event
    assert core.coll.held, "expected a stop without the load correction"
    # manual reset: continues the same step
    collguard.CollisionGuard._comp = saved
    assert core.command({"cmd": "coll_reset"})[0]
    res["after_manual_reset"] = wait_run(core)
    assert "collision stop" in res["after_manual_reset"]

    res["suggest"] = core.coll.suggest()
    c = core.coll.curves("pick", 1)
    res["curve_steps"] = len(c["steps"])
    for k, v in res.items():
        print("%-20s %s" % (k, v))
    shutil.rmtree(d)
    print("PASS: record, clean run + learning, push -> stop + auto reset + same step, heavier part corrected, "
          "manual reset, roles")


if __name__ == "__main__":
    main()
