#!/usr/bin/env python3
"""Self-test of the monitor jog box against a running FERRO launch (mock / Gazebo).  Moves the SIMULATED arm."""
import math, sys, threading, time
import rclpy, rclpy.executors
from ferro_monitor.monitor import MonitorNode, Store
from ferro_monitor.jog_panel import parse_command

rclpy.init()
store = Store()
node = MonitorNode(store)
ex = rclpy.executors.MultiThreadedExecutor()
ex.add_node(node)
threading.Thread(target=ex.spin, daemon=True).start()
jb = node.jog
res = []
done = threading.Event()
jb.on_result = lambda ok, t: (print("  result:", ok, t, flush=True), res.append(ok), done.set())


def wait(cond, sec, what):
    end = time.time() + sec
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.1)
    print("TIMEOUT waiting for", what, flush=True)
    return False


def deg():
    c = jb.current()
    return [round(math.degrees(x), 2) for x in c] if c else None


ok_all = True
wait(lambda: jb.current() is not None and len(jb.limits) == 6, 40, "joint_states + robot_description")
wait(lambda: jb.act.server_is_ready(), 40, "arm controller")
print("start:", deg(), flush=True)


def run(label, fn, expect):
    global ok_all
    done.clear()
    ok, msg = fn()
    print("%s -> %s %s" % (label, ok, msg), flush=True)
    good = ok and done.wait(90) and res[-1]
    time.sleep(0.5)
    now = deg()
    err = max(abs(a - b) for a, b in zip(now, expect))
    good = good and err < 0.5
    print("  now %s  expected %s  -> %s" % (now, expect, "PASS" if good else "FAIL"), flush=True)
    ok_all &= bool(good)


c = deg()
exp = list(c); exp[2] += 5
run("jog J3 +5 (direct)", lambda: jb.direct([math.radians(x) for x in exp], math.radians(10), "J3 +5"), exp)
exp = list(exp); exp[4] -= 10
run("jog J5 -10 (direct)", lambda: jb.direct([math.radians(x) for x in exp], math.radians(10), "J5 -10"), exp)
tgt, _ = parse_command("[0, -20, 60, 0, 60, 0]", deg())
wait(lambda: jb.move is not None and jb.move.service_is_ready(), 30, "/ferro/move_joints (API)")
if jb.move is not None and jb.move.service_is_ready():
    run("command [0,-20,60,0,60,0] (MoveIt planned)",
        lambda: jb.planned([math.radians(x) for x in tgt], 0.5, "array"), tgt)
else:
    run("command [0,-20,60,0,60,0] (direct)", lambda: jb.direct([math.radians(x) for x in tgt], math.radians(10), "array"), tgt)
t2, _ = jb.check([math.radians(x) for x in parse_command("j3=200 j5=380", deg())[0]])
print("guard check j3=200 j5=380 ->", [round(math.degrees(x), 1) for x in t2], flush=True)
tgt, _ = parse_command("now", deg())
run("command now", lambda: jb.direct([math.radians(x) for x in tgt], math.radians(15), "now"), tgt)
tgt, _ = parse_command("zero", deg())
run("command zero", lambda: jb.direct([math.radians(x) for x in tgt], math.radians(15), "zero"), tgt)
print("SELFTEST %s" % ("PASSED" if ok_all else "FAILED"), flush=True)
rclpy.shutdown()
sys.exit(0 if ok_all else 1)
