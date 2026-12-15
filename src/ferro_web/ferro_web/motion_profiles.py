"""
(copy of ferro_sdk/motion_profiles.py - ferro_web runs without the SDK)
ferro_sdk.motion_profiles - named, tunable motion profiles for ROS 2 (same curves as the Windows FERRO Studio
Motion profile tab): 7-segment S-curve (jerk-limited), S-shape (sine), trapezoid, quintic, septic, cycloidal.

  * a profile is a dict {"name", "type", "vel", "acc", "dec", "jerk", "jog_acc", "jog_dec", "jog_smooth_ms"}
    or a built-in name "scurve" | "trapezoid" | "quintic"
  * ProfileLib: the shared library file ~/.ferro/motion_profiles.json (ferro_web page, ferro_api, your scripts)
  * retime(): MoveIt plans the collision-free PATH, the profile gives it the TIMING - the planned joint path is
    re-timed along its length with the profile (positions, velocities, accelerations every dt).

ROS-agnostic (numpy only) so it can be tested without a robot.
"""
import json
import math
import os
import time

import numpy as np

class Profile1D:
    """rest-to-rest profile for distance D >= 0 with limits v, a, j. eval(t) -> (s, v, a) in units of D."""

    def __init__(self, kind, D, vmax, amax, jmax):
        self.kind, self.D = kind, max(0.0, float(D))
        vmax, amax, jmax = max(vmax, 1e-9), max(amax, 1e-9), max(jmax, 1e-9)
        if self.D < 1e-12:
            self.T = 0.0
            return
        if kind == "trapezoid":
            ta = vmax / amax
            if amax * ta * ta > self.D:                    # triangular
                ta = math.sqrt(self.D / amax)
                vmax = amax * ta
            tv = (self.D - amax * ta * ta) / vmax
            self.ta, self.tv, self.a, self.v = ta, tv, amax, vmax
            self.T = 2 * ta + tv
        elif kind == "quintic":
            self.T = max(15.0 / 8.0 * self.D / vmax, math.sqrt(10.0 / math.sqrt(3.0) * self.D / amax),
                         (60.0 * self.D / jmax) ** (1.0 / 3.0))
        else:                                               # scurve (double S, Biagiotti-Melchiorri)
            self.kind = "scurve"
            if vmax * jmax >= amax * amax:
                tj, ta = amax / jmax, amax / jmax + vmax / amax
            else:
                tj = math.sqrt(vmax / jmax)
                ta = 2 * tj
            tv = self.D / vmax - ta
            if tv < 0:
                tv = 0.0
                tj = amax / jmax
                delta = amax ** 4 / jmax ** 2 + 4 * amax * self.D
                ta = (amax * amax / jmax + math.sqrt(delta)) / (2 * amax)
                if ta < 2 * tj:
                    tj = (self.D / (2 * jmax)) ** (1.0 / 3.0)
                    ta = 2 * tj
            durs = [tj, ta - 2 * tj, tj, tv, tj, ta - 2 * tj, tj]
            jerks = [1, 0, -1, 0, -1, 0, 1]
            # integrate with unit jerk, then scale so the end position is exactly D
            p = v = a = 0.0
            for d, jk in zip(durs, jerks):
                p, v, a = p + v * d + a * d * d / 2 + jk * d ** 3 / 6, v + a * d + jk * d * d / 2, a + jk * d
            scale = self.D / p if p > 0 else 0.0
            self.segs = []
            p = v = a = 0.0
            t0 = 0.0
            for d, jk in zip(durs, jerks):
                jk *= scale
                self.segs.append((t0, d, p, v, a, jk))
                p, v, a = p + v * d + a * d * d / 2 + jk * d ** 3 / 6, v + a * d + jk * d * d / 2, a + jk * d
                t0 += d
            self.T = t0

    def eval(self, t):
        if self.T <= 0:
            return self.D, 0.0, 0.0
        t = min(max(t, 0.0), self.T)
        if self.kind == "trapezoid":
            ta, tv, a, v, T = self.ta, self.tv, self.a, self.v, self.T
            if t < ta:
                return a * t * t / 2, a * t, a
            if t < ta + tv:
                return a * ta * ta / 2 + v * (t - ta), v, 0.0
            r = T - t
            return self.D - a * r * r / 2, a * r, -a
        if self.kind == "quintic":
            tau = t / self.T
            s = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
            sd = (30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4) / self.T
            sdd = (60 * tau - 180 * tau ** 2 + 120 * tau ** 3) / self.T ** 2
            return self.D * s, self.D * sd, self.D * sdd
        for t0, d, p, v, a, jk in reversed(self.segs):
            if t >= t0:
                x = t - t0
                return p + v * x + a * x * x / 2 + jk * x ** 3 / 6, v + a * x + jk * x * x / 2, a + jk * x
        return 0.0, 0.0, 0.0


# ---------------------------------------------------------------- named, tunable profiles
PROFILES = {}            # name -> profile dict (filled by ProfileLib); built-in names stay Profile1D
SHAPES = {
    "trapezoid": "Trapezoid - constant acceleration (fastest, jerky corners)",
    "scurve7": "7-segment S-curve - jerk-limited, tunable smoothness",
    "sine7": "7-segment sine S-curve - acceleration: smooth sine rise, dwell, sine fall; cruise; deceleration the "
             "same (area acc = area dec, amplitudes may differ); smooth jerk like septic, tunable smoothness",
    "sine": "S-shape (sine) - sine-shaped acceleration, no jerk steps",
    "quintic": "Quintic - 5th-order polynomial (zero velocity + acceleration at the ends)",
    "septic": "Septic - 7th-order polynomial (also zero jerk at the ends, softest)",
    "cycloidal": "Cycloidal - sine-based rest-to-rest (smooth, no cruise phase)",
}
_POLY = {  # peak velocity, acceleration, jerk of the normalised rest-to-rest curve (D = 1, T = 1)
    "quintic": (1.875, 5.7735, 60.0), "septic": (2.1875, 7.5132, 52.5), "cycloidal": (2.0, 2 * math.pi, 4 * math.pi ** 2)}


def resolve_profile(profile):
    """profile dict for a name of the library (or a dict); None for the built-in names"""
    if isinstance(profile, dict):
        return profile
    return PROFILES.get(profile) if isinstance(profile, str) else None


def make_profile(profile, D, vmax, amax, jmax):
    p = resolve_profile(profile)
    return Profile1D(profile, D, vmax, amax, jmax) if p is None else ShapedProfile(p, D, vmax, amax, jmax)


class ShapedProfile:
    """Tunable rest-to-rest profile. vel / acc / dec scale the speed, acceleration and deceleration limits
    (0.05..1); jerk = smoothness of the 7-segment S-curve (0 = trapezoid, 1 = no constant-acceleration phase).
    trapezoid / scurve7 / sine: acceleration ramp - cruise - deceleration ramp (acc and dec may differ).
    quintic / septic / cycloidal: one smooth polynomial / sine curve, no cruise."""

    def __init__(self, p, D, vmax, amax, jmax):
        self.p, self.D = p, max(0.0, float(D))
        self.shape = p.get("type", "scurve7") if p.get("type") in SHAPES else "scurve7"
        self.kind = str(p.get("name") or self.shape)
        cl = lambda x, lo=0.05: min(1.0, max(lo, float(x)))         # noqa: E731
        V = max(vmax, 1e-9) * cl(p.get("vel", 1.0))
        Aa = max(amax, 1e-9) * cl(p.get("acc", 1.0), 0.02)
        Ad = max(amax, 1e-9) * cl(p.get("dec", 1.0), 0.02)
        J = max(jmax, 1e-9)
        self.r = cl(p.get("jerk", 0.5), 0.0)
        if self.D < 1e-12:
            self.T = 0.0
            return
        if self.shape in _POLY:
            cv, ca, cj = _POLY[self.shape]
            A = min(Aa, Ad)
            self.T = max(cv * self.D / V, math.sqrt(ca * self.D / A), (cj * self.D / J) ** (1.0 / 3.0))
            return
        k = {"trapezoid": 1.0, "sine": 2.0 / math.pi}.get(self.shape, 1.0 - self.r / 2.0)  # mean / peak accel
        if self.shape == "trapezoid":
            self.r = 0.0
        ta, td = V / (Aa * k), V / (Ad * k)
        if self.shape in ("scurve7", "sine7"):           # jerk limit: each jerk phase >= a / jmax
            need = (math.pi if self.shape == "sine7" else 2.0) * max(Aa, Ad) / (J * min(ta, td))
            if need > self.r:
                self.r = min(1.0, need)
                k = 1.0 - self.r / 2.0
                ta, td = V / (Aa * k), V / (Ad * k)
        dist = V * (ta + td) / 2.0
        if dist > self.D:                                # short move: no cruise, lower top speed
            f = math.sqrt(self.D / dist)
            V, ta, td = V * f, ta * f, td * f
        self.V, self.ta, self.td = V, ta, td
        self.tc = max(0.0, (self.D - V * (ta + td) / 2.0) / V)
        self.T = ta + self.tc + td

    def _ramp(self, u):
        """normalised ramp: velocity w(u), its integral W(u), its slope w'(u) for u in [0, 1]"""
        u = min(max(u, 0.0), 1.0)
        if self.shape == "sine":
            return (1 - math.cos(math.pi * u)) / 2, (u - math.sin(math.pi * u) / math.pi) / 2, \
                math.pi * math.sin(math.pi * u) / 2
        r = self.r
        if r < 1e-6:
            return u, u * u / 2, 1.0
        a0, rj = 1.0 / (1.0 - r / 2.0), r / 2.0
        sine7 = self.shape == "sine7"                    # acceleration rises / falls as half a sine wave
        if u <= rj:
            if sine7:
                c = math.pi / rj
                return a0 * (u / 2 - math.sin(c * u) / (2 * c)), \
                    a0 * (u * u / 4 + (math.cos(c * u) - 1) / (2 * c * c)), a0 * (1 - math.cos(c * u)) / 2
            return a0 * u * u / (2 * rj), a0 * u ** 3 / (6 * rj), a0 * u / rj
        if u <= 1 - rj:
            w1, W1 = a0 * rj / 2, a0 * rj * rj * ((0.25 - 1 / math.pi ** 2) if sine7 else 1 / 6)
            x = u - rj
            return w1 + a0 * x, W1 + w1 * x + a0 * x * x / 2, a0
        w, W, a = self._ramp(1 - u)
        return 1 - w, u - 0.5 + W, a

    def eval(self, t):
        if self.T <= 0:
            return self.D, 0.0, 0.0
        t = min(max(t, 0.0), self.T)
        if self.shape in _POLY:
            T, x = self.T, t / self.T
            if self.shape == "quintic":
                s, sd, sdd = 10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5, 30 * x ** 2 - 60 * x ** 3 + 30 * x ** 4, \
                    60 * x - 180 * x ** 2 + 120 * x ** 3
            elif self.shape == "septic":
                s = 35 * x ** 4 - 84 * x ** 5 + 70 * x ** 6 - 20 * x ** 7
                sd = 140 * x ** 3 - 420 * x ** 4 + 420 * x ** 5 - 140 * x ** 6
                sdd = 420 * x ** 2 - 1680 * x ** 3 + 2100 * x ** 4 - 840 * x ** 5
            else:
                s, sd = x - math.sin(2 * math.pi * x) / (2 * math.pi), 1 - math.cos(2 * math.pi * x)
                sdd = 2 * math.pi * math.sin(2 * math.pi * x)
            return self.D * s, self.D * sd / T, self.D * sdd / T ** 2
        V, ta, tc, td = self.V, self.ta, self.tc, self.td
        if t < ta:
            w, W, a = self._ramp(t / ta)
            return V * ta * W, V * w, V / ta * a
        s1 = V * ta / 2.0
        if t < ta + tc:
            return s1 + V * (t - ta), V, 0.0
        x = t - ta - tc
        w, W, a = self._ramp(x / td)
        return s1 + V * tc + V * td * (x / td - W), V * (1 - w), -V / td * a



# ---------------------------------------------------------------- library (shared JSON file)
BUILTIN = ("scurve", "trapezoid", "quintic")
KEYS = {"vel": (0.05, 1.0, 1.0), "acc": (0.02, 1.0, 1.0), "dec": (0.02, 1.0, 1.0), "jerk": (0.0, 1.0, 0.5),
        "jog_acc": (0.05, 1.0, 0.5), "jog_dec": (0.05, 1.0, 0.5), "jog_smooth_ms": (0.0, 400.0, 80.0)}
DEFAULTS = [
    {"name": "S-curve 7-segment", "type": "scurve7", "jerk": 0.5, "note": "jerk-limited, good default for most moves"},
    {"name": "Fast trapezoid", "type": "trapezoid", "jog_smooth_ms": 0, "jog_acc": 0.8, "jog_dec": 0.8,
     "note": "shortest time, hard corners - empty arm, short moves"},
    {"name": "S-shape sine", "type": "sine", "acc": 0.8, "dec": 0.8, "jog_smooth_ms": 120,
     "note": "sine-shaped acceleration, no jerk steps"},
    {"name": "Soft quintic", "type": "quintic", "acc": 0.8, "dec": 0.8, "jog_smooth_ms": 150, "jog_acc": 0.4,
     "jog_dec": 0.4, "note": "soft start and stop"},
    {"name": "Ultra smooth septic", "type": "septic", "acc": 0.7, "dec": 0.7, "jog_smooth_ms": 200, "jog_acc": 0.3,
     "jog_dec": 0.3, "note": "zero jerk at both ends - liquids, fragile parts, heavy tool"},
    {"name": "Sine 7-segment", "type": "sine7", "jerk": 0.6, "jog_smooth_ms": 150, "jog_acc": 0.4, "jog_dec": 0.4,
     "note": "acc: sine rise - dwell - sine fall, cruise, dec the same; smooth jerk, keeps a cruise phase"},
    {"name": "Gentle place", "type": "scurve7", "vel": 0.8, "acc": 0.8, "dec": 0.4, "jerk": 0.8,
     "note": "fast start, long soft braking - placing parts"},
]
DEFAULT_PATH = os.path.expanduser("~/.ferro/motion_profiles.json")
# joint limits used for the timing (MoveIt joint_limits.yaml: J1-J3 / J4-J6)
VMAX = [2.0944, 2.0944, 2.0944, 3.1416, 3.1416, 3.1416]
AMAX = [3.0, 3.0, 3.0, 5.0, 5.0, 5.0]
JMAX = [15.0, 15.0, 15.0, 25.0, 25.0, 25.0]


def clean(p):
    """validated copy of a profile dict"""
    out = {"name": str(p.get("name") or "profile").strip()[:40] or "profile",
           "type": p.get("type") if p.get("type") in SHAPES else "scurve7"}
    for k, (lo, hi, dflt) in KEYS.items():
        try:
            v = float(p.get(k, dflt))
        except (TypeError, ValueError):
            v = dflt
        out[k] = round(min(hi, max(lo, v)), 4)
    out["note"] = str(p.get("note", ""))[:200]
    return out


class ProfileLib:
    def __init__(self, path=None):
        self.path = os.path.expanduser(path or DEFAULT_PATH)
        self.items = {}
        self._mtime = None
        self.load()

    def load(self):
        data = None
        try:
            with open(self.path, encoding="utf-8") as f:
                data = json.load(f)
            self._mtime = os.path.getmtime(self.path)
        except (OSError, ValueError):
            pass
        items = (data or {}).get("profiles") if isinstance(data, dict) else None
        self.items = {}
        for p in (items if items else DEFAULTS):
            c = clean(p)
            if c["name"] not in BUILTIN:
                self.items[c["name"]] = c
        added = False
        if items and int((data or {}).get("defaults_v", 1)) < 2:     # profiles added to the defaults later
            for p in DEFAULTS:
                if p["type"] == "sine7" and p["name"] not in self.items:
                    self.items[p["name"]] = clean(p)
                    added = True
        PROFILES.clear()
        PROFILES.update(self.items)
        if not items or added:
            self.save()

    def reload_if_changed(self):
        """another program (web page / Windows copy) changed the file"""
        try:
            if os.path.getmtime(self.path) != self._mtime:
                self.load()
        except OSError:
            pass

    def save(self):
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"format": "ferro_profiles/1", "defaults_v": 2, "saved": time.strftime("%Y-%m-%d %H:%M"),
                           "profiles": list(self.items.values())}, f, indent=1)
            os.replace(tmp, self.path)
            self._mtime = os.path.getmtime(self.path)
        except OSError:
            pass
        PROFILES.clear()
        PROFILES.update(self.items)

    def names(self):
        return list(self.items)

    def get(self, name):
        return self.items.get(name)

    def put(self, p, old_name=None):
        c = clean(p)
        if c["name"] in BUILTIN:
            raise ValueError("'%s' is a built-in name" % c["name"])
        if old_name and old_name != c["name"]:
            self.items.pop(old_name, None)
        self.items[c["name"]] = c
        self.save()
        return c

    def delete(self, name):
        if self.items.pop(name, None) is not None:
            self.save()
            return True
        return False


def parse(profile, lib=None):
    """profile argument -> dict, built-in name or None. Accepts a dict, a JSON string, a library name or a
    built-in name. Unknown names -> None (MoveIt's own timing)."""
    if profile in (None, ""):
        return None
    if isinstance(profile, dict):
        return clean(profile)
    s = str(profile).strip()
    if s.startswith("{"):
        try:
            return clean(json.loads(s))
        except ValueError:
            return None
    if s in BUILTIN:
        return s
    if lib is not None:
        lib.reload_if_changed()
        p = lib.get(s)
        if p is not None:
            return p
    return PROFILES.get(s)


# ---------------------------------------------------------------- timing
def retime(path, profile, speed=0.2, accel=None, vmax=None, amax=None, jmax=None, dt=0.01):
    """Time a joint path (list of joint vectors, rad) with a profile. Returns (t, q, qd, qdd) arrays.
    2 points = joint-linear PTP move (exact per-joint limits); more points = along the path length."""
    P = np.asarray(path, float)
    n = P.shape[1]
    vmax = np.asarray(vmax if vmax is not None else (VMAX + [VMAX[-1]] * n)[:n], float)
    amax = np.asarray(amax if amax is not None else (AMAX + [AMAX[-1]] * n)[:n], float)
    jmax = np.asarray(jmax if jmax is not None else (JMAX + [JMAX[-1]] * n)[:n], float)
    s = min(max(float(speed), 0.001), 1.0)
    a = min(max(float(accel), 0.001), 1.0) if accel else s
    v, ac, jk = vmax * s, amax * a, jmax * a
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    keep = np.r_[True, seg > 1e-9]
    P = P[keep]
    if len(P) < 2:
        return np.array([0.0]), P[:1], np.zeros((1, n)), np.zeros((1, n))
    if len(P) == 2:
        d = P[1] - P[0]
        ad = np.abs(d)
        m = ad > 1e-9
        prof = make_profile(profile, 1.0, np.min(v[m] / ad[m]), np.min(ac[m] / ad[m]), np.min(jk[m] / ad[m]))
        N = max(2, int(math.ceil(prof.T / dt)) + 1)
        ts = np.linspace(0, prof.T, N)
        S = np.array([prof.eval(t) for t in ts])
        return ts, P[0] + np.outer(S[:, 0], d), np.outer(S[:, 1], d), np.outer(S[:, 2], d)
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(seg)]
    # direction of each segment: the joint that moves most per unit of path length limits the path speed
    dirs = np.abs(np.diff(P, axis=0)) / seg[:, None]
    worst = np.max(dirs, axis=0)
    worst[worst < 1e-9] = 1e-9
    prof = make_profile(profile, arc[-1], float(np.min(v / worst)), float(np.min(ac / worst)) * 0.6,
                        float(np.min(jk / worst)) * 0.5)
    N = max(2, int(math.ceil(prof.T / dt)) + 1)
    ts = np.linspace(0, prof.T, N)
    S = np.array([prof.eval(t) for t in ts])
    q = np.stack([np.interp(S[:, 0], arc, P[:, i]) for i in range(n)], axis=1)
    qd = np.gradient(q, ts, axis=0)
    qd[0] = qd[-1] = 0.0
    qdd = np.gradient(qd, ts, axis=0)
    return ts, q, qd, qdd


def preview(profile, distance_rad=1.0, joint=0, speed=0.2, accel=None, dt=0.01):
    """for the web page: (t, pos, vel, acc, jerk) of one joint moving distance_rad from rest to rest"""
    p0 = np.zeros(6)
    p1 = p0.copy()
    p1[joint] = distance_rad
    t, q, qd, qdd = retime([p0, p1], profile, speed, accel, dt=dt)
    jerk = np.gradient(qdd[:, joint], t) if len(t) > 2 else np.zeros(len(t))
    return t, q[:, joint], qd[:, joint], qdd[:, joint], jerk
