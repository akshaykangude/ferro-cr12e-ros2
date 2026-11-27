"""Speed / stop behaviour + placeholders for the future safety-standard tests."""
import threading
import time

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from ferro_compliance.framework import check

STEP = 0.35          # rad, size of the test moves (small - safe on the real arm)


class Sampler:
    """Joint velocities by finite difference of /joint_states header stamps (>= 40 ms windows)."""

    def __init__(self, robot, names):
        self.names, self.lock, self.buf, self.active = names, threading.Lock(), [], True
        self.sub = robot.node.create_subscription(JointState, "/joint_states", self._cb, qos_profile_sensor_data)
        self.robot = robot

    def _cb(self, m):
        if not self.active or not all(n in m.name for n in self.names):
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 or time.time()
        idx = [m.name.index(n) for n in self.names]
        with self.lock:
            self.buf.append((t, [m.position[i] for i in idx]))

    def clear(self):
        with self.lock:
            self.buf = []

    def velocities(self):
        with self.lock:
            b = list(self.buf)
        out, j = [], 0
        for i in range(len(b)):
            while j < i and b[i][0] - b[j + 1][0] >= 0.04:
                j += 1
            dt = b[i][0] - b[j][0]
            if dt >= 0.04:
                out.append((b[i][0], [(p1 - p0) / dt for p0, p1 in zip(b[j][1], b[i][1])]))
        return out

    def close(self):
        self.active = False            # see kin.Recorder.close
        with self.lock:
            self.buf = []


@check("motion.velocity_limits", "Full-speed moves stay within each joint's velocity limit", motion=True)
def velocity_limits(ctx):
    ctx.wait_ready()
    r, names = ctx.robot, ctx.arm_joints()
    start = r.joints()
    s = Sampler(r, names)
    peaks = [0.0] * len(names)
    try:
        for i, n in enumerate(names):
            e = ctx.table["joints"][n]
            d = STEP if start[i] + STEP <= e["upper"] else -STEP
            tgt = list(start)
            tgt[i] += d
            s.clear()
            res = r.move_joints(tgt, speed=1.0)
            ctx.require(res, "%s test move failed: %s" % (n, res.message))
            for _, v in s.velocities():
                peaks[i] = max(peaks[i], abs(v[i]))
            back = r.move_joints(start, speed=1.0)
            ctx.require(back, "%s return move failed: %s" % (n, back.message))
    finally:
        s.close()
    for i, n in enumerate(names):
        vmax = ctx.table["joints"][n]["velocity"]
        ctx.data[n] = {"peak_rad_s": peaks[i], "limit_rad_s": vmax, "ratio": peaks[i] / vmax}
        ctx.require(peaks[i] <= vmax * 1.05, "%s peak %.3f rad/s > limit %.3f" % (n, peaks[i], vmax))
        ctx.require(peaks[i] > 0.05 * vmax, "%s did not move (peak %.4f rad/s)" % (n, peaks[i]))


@check("motion.stop_response", "stop() halts a running move quickly and the arm holds position", motion=True)
def stop_response(ctx):
    ctx.wait_ready()
    r, names = ctx.robot, ctx.arm_joints()
    n = ctx.args.joint
    i = names.index(n)
    e = ctx.table["joints"][n]
    start = r.joints()
    tgt = list(start)
    tgt[i] += 1.0 if start[i] + 1.0 <= e["upper"] else -1.0
    s = Sampler(r, names)
    try:
        m = r.move_joints(tgt, speed=0.3, wait=False)
        t_end = time.time() + 10
        while time.time() < t_end and abs(r.joints()[i] - start[i]) < 0.15:     # wait until really moving
            time.sleep(0.01)
        ctx.require(abs(r.joints()[i] - start[i]) >= 0.15, "move did not start")
        t_stop = time.time()
        r.stop()
        # stopped = |v| < 0.01 rad/s on all joints for 0.2 s
        stopped_at = None
        while time.time() - t_stop < 3.0:
            v = s.velocities()
            if v and v[-1][0] > 0:
                recent = [x for x in v if x[0] >= v[-1][0] - 0.2]
                if recent and all(max(abs(a) for a in vv) < 0.01 for _, vv in recent) and \
                        recent[-1][0] - recent[0][0] >= 0.15:
                    stopped_at = time.time() - 0.2
                    break
            time.sleep(0.02)
        m.result(timeout=5.0)
        q_stop = r.joints()[i]
        time.sleep(1.0)
        drift = abs(r.joints()[i] - q_stop)
    finally:
        s.close()
    ctx.data.update({"stop_time_s": None if stopped_at is None else stopped_at - t_stop,
                     "drift_after_1s_rad": drift, "limit_s": ctx.args.stop_time})
    ctx.require(stopped_at is not None, "arm still moving 3 s after stop()")
    ctx.require(stopped_at - t_stop <= ctx.args.stop_time,
                "stop took %.2f s > %.2f s" % (stopped_at - t_stop, ctx.args.stop_time))
    ctx.require(drift < 0.01, "arm drifted %.4f rad after stopping" % drift)
    back = r.move_joints(start, speed=0.3)
    if not back:
        ctx.warn("return move failed: %s" % back.message)
