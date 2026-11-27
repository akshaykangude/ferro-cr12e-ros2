"""URDF forward kinematics + a /joint_states recorder, used to measure Cartesian speeds of every link
frame (TCP, flange, wrist, elbow ...) from the real joint motion - no MoveIt calls, so it is exact
and fast enough to evaluate thousands of samples."""
import math
import threading
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(a, q):
    a = a / (np.linalg.norm(a) or 1.0)
    x, y, z = a
    c, s, C = math.cos(q), math.sin(q), 1 - math.cos(q)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


class Chain:
    def __init__(self, urdf_root):
        self.joints = []          # (name, type, parent, child, T_origin, axis)
        self.mass = {}
        for l in urdf_root.findall("link"):
            m = l.find("inertial/mass")
            self.mass[l.get("name")] = float(m.get("value")) if m is not None else 0.0
        children = set()
        for j in urdf_root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
            ax = j.find("axis")
            axis = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()])
            child = j.find("child").get("link")
            children.add(child)
            self.joints.append((j.get("name"), j.get("type"), j.find("parent").get("link"), child, T, axis))
        self.root = next(n for n in self.mass if n not in children)
        # topological order
        order, known = [], {self.root}
        pending = list(self.joints)
        while pending:
            for jt in list(pending):
                if jt[2] in known:
                    order.append(jt)
                    known.add(jt[3])
                    pending.remove(jt)
        self.joints = order

    def fk(self, q):
        """q: {joint: value} -> {link: 4x4 in root frame}"""
        T = {self.root: np.eye(4)}
        for name, typ, parent, child, To, axis in self.joints:
            M = T[parent] @ To
            v = q.get(name, 0.0)
            if typ in ("revolute", "continuous"):
                R = np.eye(4)
                R[:3, :3] = _axis_angle(axis, v)
                M = M @ R
            elif typ == "prismatic":
                P = np.eye(4)
                P[:3, 3] = axis * v
                M = M @ P
            T[child] = M
        return T

    def downstream(self, joint):
        """links moved by `joint`"""
        start = next(jt[3] for jt in self.joints if jt[0] == joint)
        out, frontier = {start}, [start]
        while frontier:
            p = frontier.pop()
            for jt in self.joints:
                if jt[2] == p and jt[3] not in out:
                    out.add(jt[3])
                    frontier.append(jt[3])
        return out

    def moving_mass(self, first_joint="joint_1"):
        return sum(self.mass.get(l, 0.0) for l in self.downstream(first_joint))


class Recorder:
    """Records every /joint_states message (header stamp, {joint: position})."""

    def __init__(self, robot):
        self.robot, self.lock, self.buf, self.active = robot, threading.Lock(), [], True
        self.sub = robot.node.create_subscription(JointState, "/joint_states", self._cb, qos_profile_sensor_data)

    def _cb(self, m):
        if not self.active:
            return
        t = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) or time.time()
        with self.lock:
            if self.buf and t <= self.buf[-1][0]:
                return
            self.buf.append((t, dict(zip(m.name, m.position))))

    def clear(self):
        with self.lock:
            self.buf = []

    def samples(self):
        with self.lock:
            return list(self.buf)

    def close(self):
        # deactivate only: destroying a subscription while the SDK executor spins is an rclpy race
        # ("cannot use Destroyable"); the node removes it at shutdown
        self.active = False
        with self.lock:
            self.buf = []


def frame_speeds(chain, samples, links, window=0.04, stride=1):
    """Peak Cartesian speed [m/s] of each link origin over the samples (finite difference over >= window s).
    Returns ({link: peak}, {link: [(t, v), ...]})."""
    if len(samples) < 2:
        return {l: 0.0 for l in links}, {l: [] for l in links}
    ts, P = [], {l: [] for l in links}
    for t, q in samples[::stride]:
        T = chain.fk(q)
        ts.append(t)
        for l in links:
            P[l].append(T[l][:3, 3].copy())
    peak, series = {l: 0.0 for l in links}, {l: [] for l in links}
    j = 0
    for i in range(len(ts)):
        while j + 1 < i and ts[i] - ts[j + 1] >= window:
            j += 1
        dt = ts[i] - ts[j]
        if dt < window:
            continue
        for l in links:
            v = float(np.linalg.norm(P[l][i] - P[l][j]) / dt)
            series[l].append((ts[i], v))
            peak[l] = max(peak[l], v)
    return peak, series
