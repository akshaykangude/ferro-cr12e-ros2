"""
ferro_sdk.guard - singularity + joint-range checks for FERRO goals and trajectories (pure numpy, no ROS).

FERRO is a UR-type arm (J2, J3, J4 parallel; J5 perpendicular; J6 parallel to J4 at J5 = 0). Its singularities:
  * elbow     J3 = 0 / +-180 deg  (upper arm and forearm in one line: arm stretched or folded)
  * wrist     J5 = 0 / +-180 deg  (J4 and J6 axes line up; the zero pose is a wrist + elbow singularity)
  * shoulder  wrist point close to the J1 axis (any other loss of dexterity is reported as this)
Measure: smallest singular value of the 6x6 geometric Jacobian at the TCP, linear rows scaled by 1/L
(L = 0.5 m), so 1 mm/s and 2 mrad/s weigh the same. 0 = exactly singular.

Joint-space moves (OMPL / PTP) THROUGH a singularity are harmless: the joints simply move. The danger is a
straight-line (LIN / Cartesian) move near one: the joints must turn very fast for a small TCP motion.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

L_SCALE = 0.5


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_rot(a, t):
    a = np.asarray(a, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


class Guard:
    def __init__(self, urdf, base, tip, joint_names, limits, warn_sigma=0.06, stop_sigma=0.02,
                 margin_deg=0.5):
        """urdf: XML string or ElementTree root. limits: {joint: {lower, upper, velocity}}."""
        root = ET.fromstring(urdf) if isinstance(urdf, str) else urdf
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain, link = [], tip
        while link != base and link in by_child:
            j = by_child[link]
            chain.append(j)
            link = j.find("parent").get("link")
        if link != base:
            raise ValueError("no URDF chain %s -> %s" % (base, tip))
        self.chain = []
        for j in reversed(chain):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            ax = j.find("axis")
            axis = [float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
            self.chain.append((j.get("name"), j.get("type"), T, np.array(axis)))
        self.names = list(joint_names)
        self.limits = limits
        self.warn_sigma, self.stop_sigma = warn_sigma, stop_sigma
        self.margin = math.radians(margin_deg)

    # ------------------------------------------------------------------ kinematics
    def _frames(self, q):
        qd = dict(zip(self.names, q))
        T = np.eye(4)
        axes = []
        for name, typ, To, axis in self.chain:
            T = T @ To
            if typ in ("revolute", "continuous") and name in qd:
                z = T[:3, :3] @ axis
                axes.append((name, T[:3, 3].copy(), z))
                R = np.eye(4)
                R[:3, :3] = _axis_rot(axis, qd[name])
                T = T @ R
        return T, axes

    def fk(self, q):
        return self._frames(q)[0]

    def jacobian(self, q):
        T, axes = self._frames(q)
        p = T[:3, 3]
        cols = {n: np.concatenate([np.cross(z, p - o) / L_SCALE, z]) for n, o, z in axes}
        return np.stack([cols[n] for n in self.names], axis=1)

    def sigma(self, q):
        return float(np.linalg.svd(self.jacobian(q), compute_uv=False)[-1])

    def kind(self, q):
        """Name the singularity(ies) near q."""
        out = []
        s = math.sin(math.radians(12))
        if len(q) >= 5:
            if abs(math.sin(q[2])) < s:
                out.append("elbow (J3 = %.0f deg: arm stretched/folded)" % math.degrees(q[2]))
            if abs(math.sin(q[4])) < s:
                out.append("wrist (J5 = %.0f deg: J4 and J6 aligned)" % math.degrees(q[4]))
        return out or ["shoulder (wrist point close to the J1 axis)"]

    # ------------------------------------------------------------------ range
    def correct_range(self, target):
        """target {joint: rad}. Returns (corrected target, [warnings]). Out-of-range values are first
        replaced by the equivalent angle +-360 deg (same physical pose); if that is also outside, they are
        clamped inside the limit by margin."""
        out, warns = dict(target), []
        for n, v in target.items():
            lim = self.limits.get(n)
            if not lim:
                continue
            lo, hi = lim["lower"], lim["upper"]
            if lo - 1e-6 <= v <= hi + 1e-6:
                continue
            alt = [v + k * 2 * math.pi for k in (-2, -1, 1, 2) if lo <= v + k * 2 * math.pi <= hi]
            if alt:
                nv = min(alt, key=lambda a: abs(a - v))
                warns.append("%s target %.1f deg is out of range [%.1f, %.1f] -> using the same pose at %.1f deg"
                             % (n, math.degrees(v), math.degrees(lo), math.degrees(hi), math.degrees(nv)))
            else:
                nv = min(max(v, lo + self.margin), hi - self.margin)
                warns.append("%s target %.1f deg is out of range [%.1f, %.1f] -> CLAMPED to %.1f deg"
                             % (n, math.degrees(v), math.degrees(lo), math.degrees(hi), math.degrees(nv)))
            out[n] = nv
        return out, warns

    # ------------------------------------------------------------------ checks
    def check_goal(self, q):
        s = self.sigma(q)
        if s < self.warn_sigma:
            return s, ["goal is near a singularity: %s (dexterity %.3f) - straight-line moves from/through "
                       "here are not possible; joint moves are fine" % (", ".join(self.kind(q)), s)]
        return s, []

    def check_path(self, names, points, times=None, cartesian=False, step_deg=2.0):
        """points: list of joint vectors in `names` order. Returns dict:
        ok, out_of_range [..], min_sigma, at (index), kinds, speed_spike, warnings [..]."""
        idx = [names.index(n) for n in self.names if n in names]
        pts = [np.array([p[i] for i in idx], float) for p in points]
        res = {"ok": True, "out_of_range": [], "min_sigma": float("inf"), "at": None, "kinds": [],
               "speed_spike": None, "warnings": []}
        for k, p in enumerate(pts):
            for n, v in zip(self.names, p):
                lim = self.limits.get(n)
                if lim and not (lim["lower"] - 1e-3 <= v <= lim["upper"] + 1e-3):
                    res["out_of_range"].append((k, n, v))
        # singularity: sample between points (max step_deg per joint)
        samples = []
        for k in range(len(pts)):
            if k == 0:
                samples.append((0, pts[0]))
                continue
            d = np.max(np.abs(pts[k] - pts[k - 1]))
            m = max(1, int(math.ceil(math.degrees(d) / step_deg)))
            for i in range(1, m + 1):
                samples.append((k, pts[k - 1] + (pts[k] - pts[k - 1]) * i / m))
        for k, q in samples:
            s = self.sigma(q)
            if s < res["min_sigma"]:
                res["min_sigma"], res["at"], qmin = s, k, q
        if res["at"] is not None and res["min_sigma"] < self.warn_sigma:
            res["kinds"] = self.kind(list(qmin))
        # joint-speed spike (Cartesian paths near singularities)
        if times is not None and len(pts) > 1:
            worst = 0.0
            for k in range(1, len(pts)):
                dt = max(1e-3, times[k] - times[k - 1])
                for n, a, b in zip(self.names, pts[k - 1], pts[k]):
                    vmax = self.limits.get(n, {}).get("velocity", float("inf"))
                    worst = max(worst, abs(b - a) / dt / vmax)
            if worst > 1.05:
                res["speed_spike"] = worst
        w = res["warnings"]
        if res["out_of_range"]:
            k, n, v = res["out_of_range"][0]
            w.append("trajectory leaves the joint range: %s = %.1f deg at point %d" % (n, math.degrees(v), k))
            res["ok"] = False
        if res["min_sigma"] < self.warn_sigma:
            where = "at point %d of %d" % (res["at"], len(pts))
            if cartesian and res["min_sigma"] < self.stop_sigma:
                w.append("straight-line path passes THROUGH a singularity %s: %s (dexterity %.3f)"
                         % (where, ", ".join(res["kinds"]), res["min_sigma"]))
                res["ok"] = False
            elif cartesian:
                w.append("straight-line path passes close to a singularity %s: %s (dexterity %.3f) - joints "
                         "speed up there" % (where, ", ".join(res["kinds"]), res["min_sigma"]))
            else:
                w.append("joint path passes near a singularity %s: %s (dexterity %.3f) - harmless for a joint "
                         "move" % (where, ", ".join(res["kinds"]), res["min_sigma"]))
        if res["speed_spike"]:
            w.append("trajectory needs %.0f %% of a joint's speed limit (singularity effect)" % (100 * res["speed_spike"]))
            if cartesian:
                res["ok"] = False
        return res
