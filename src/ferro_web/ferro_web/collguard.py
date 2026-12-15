"""
ferro_web.collguard - collision detection for taught programs (same method as the Windows FERRO Studio
Collision tab), independent of ROS so it can be tested without a robot.

How it works
  1. RECORD: the program runs (2 cycles, keep the area clear, with the real tool and - if the program grips -
     the real part). Joint torque is sampled at 50 Hz for every step. A PTP step is indexed by its PROGRESS along
     the joint path (0 ... 1, from the joint angles), so a slower / faster run still lines up; wait / home /
     free steps are indexed by time. The load (tool + part kg of the grip steps) is stored with every step.
  2. MONITOR: every sample is compared with the reference at the same progress. Allowed deviation per joint =
     max(cap % x |reference|, min N*m, noise k x recorded noise). A hit needs `persist` samples outside AND
     either an impulse (area beyond the band) of `impulse` N*m*s or more than 2 x the allowed deviation.
     If the load now differs from the recorded load (other part weight / reference recorded with the tool
     only), its gravity torque difference is removed first (needs the URDF from /robot_description).
  3. STOP: the motion is cancelled (/ferro/stop), the arm holds where it is. Reset = automatic after `auto_s`
     (`max_auto` collisions within `auto_window_s` s = an obstacle -> manual reset) or by the operator; then the SAME step is planned again from where the arm
     stands and the program continues. Collision-free cycles are added to the reference (max 10 runs).
"""
import hashlib
import json
import math
import os
import threading
import time
from collections import deque

import numpy as np

GRID_S = 0.01            # progress grid of a PTP step (1 % of the move)
GRID_T = 0.02            # s, grid of time-indexed steps
DT = 0.02                # s, sample period (50 Hz)
WIN = 3                  # +- grid points of the envelope
MAX_RUNS = 10
GRAV = np.array([0.0, 0.0, -9.81])
NAME_OK = set("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-")

DEFAULTS = {"use": [True] * 6, "pct": [20.0, 25.0, 20.0, 10.0, 10.0, 10.0],
            "min": [14.0, 22.0, 18.0, 2.0, 2.0, 2.0],            # the values that work on the real arm (Windows)
            "nsig": 4.0, "persist": 2, "reaction": "auto", "auto_s": 3.0, "max_auto": 3, "auto_window_s": 60.0,
            "filt_n": 3, "impulse": 0.3, "learn": True, "blank_s": 0.6}


def program_hash(steps):
    keep = [{k: s.get(k) for k in ("type", "joints_deg", "speed", "s", "action")} for s in steps]
    return hashlib.md5(json.dumps(keep, sort_keys=True).encode()).hexdigest()[:10]


def _smooth(a, w):
    a = np.asarray(a, float)
    if len(a) < w or w < 2:
        return a
    w = w // 2 * 2 + 1
    k = np.ones(w) / w
    p = np.pad(a, ((w // 2, w // 2), (0, 0)), mode="edge")
    return np.stack([np.convolve(p[:, j], k, mode="valid") for j in range(a.shape[1])], 1)


def _causal(a, n):
    a = np.asarray(a, float)
    if n <= 1 or len(a) < 2:
        return a
    c = np.cumsum(np.pad(a, ((n - 1, 0), (0, 0)), mode="edge"), axis=0)
    c = np.vstack([np.zeros((1, a.shape[1])), c])
    return (c[n:] - c[:-n]) / n


def _noise(a):
    a = np.asarray(a, float)
    if len(a) < 5:
        return np.zeros_like(a)
    r = a - _smooth(a, min(21, len(a) // 2 * 2 - 1))
    return np.sqrt(_smooth(r ** 2, min(51, len(a) // 2 * 2 - 1)))


def _env(a, f):
    w = np.lib.stride_tricks.sliding_window_view(np.pad(a, ((WIN, WIN), (0, 0)), mode="edge"), 2 * WIN + 1, axis=0)
    return f(w, axis=-1)


class CollisionGuard:
    def __init__(self, core, data_dir, log=print):
        self.core = core
        self.dir = os.path.join(os.path.expanduser(data_dir), "collision")
        os.makedirs(self.dir, exist_ok=True)
        self.log = log
        self.settings = dict(DEFAULTS)
        try:
            with open(os.path.join(self.dir, "settings.json")) as f:
                self.settings.update(json.load(f))
        except (OSError, ValueError):
            pass
        self.program = ""             # program of the loaded reference
        self.runs, self.meta = [], {}
        self.grid, self.band = {}, {}  # key -> (x, mean, std) / (lo, hi, lim)
        self.mode = "off"             # off | record | monitor   (of the running program)
        self.held = False
        self.need_manual = False
        self.event = None
        self.events = deque(maxlen=200)
        self.auto_times = deque(maxlen=20)
        self.hit_times = deque(maxlen=50)
        self.trips = 0
        self.trip_t = 0.0
        self.learned = 0
        self.dev = [0.0] * 6
        self.lim = [None] * 6
        self.load_comp = [0.0] * 6
        self.live = deque(maxlen=1500)          # (key, x, tau[6]) last 30 s for the page
        self._lock = threading.Lock()
        self._th = None
        self._stop = threading.Event()
        self._resume = threading.Event()
        self._k, self._cyc, self._step = -1, 0, None
        self._q0 = None
        self._rec, self._lrec = None, None
        self._cycle_hit = False

    # ------------------------------------------------------------------ reference files
    def _path(self, name):
        if not name or not set(name) <= NAME_OK:
            raise ValueError("bad program name")
        return os.path.join(self.dir, name + ".coll.json")

    def has_ref(self, name):
        try:
            return os.path.isfile(self._path(name))
        except ValueError:
            return False

    def load(self, name):
        if name == self.program and self.grid:
            return True
        self.runs, self.meta, self.grid, self.band, self.program = [], {}, {}, {}, name
        try:
            with open(self._path(name)) as f:
                d = json.load(f)
        except (OSError, ValueError):
            return False
        self.meta = d.get("meta", {})
        self.runs = [{k: {kk: np.asarray(vv, float) if kk in ("x", "tau") else vv for kk, vv in v.items()}
                      for k, v in run.items()} for run in d.get("runs", [])]
        self._rebuild()
        return True

    def _save(self):
        runs = [{k: {kk: (vv.round(4).tolist() if isinstance(vv, np.ndarray) else vv) for kk, vv in v.items()}
                 for k, v in run.items()} for run in self.runs]
        p = self._path(self.program)
        with open(p + ".tmp", "w") as f:
            json.dump({"format": "ferro_coll/1", "meta": self.meta, "runs": runs}, f)
        os.replace(p + ".tmp", p)

    def clear(self, name):
        p = self._path(name)
        if os.path.isfile(p):
            os.replace(p, p + ".deleted")
        if name == self.program:
            self.runs, self.meta, self.grid, self.band = [], {}, {}, {}
        return True, "reference of %s deleted" % name

    def save_settings(self, new):
        s = dict(self.settings)
        for k in ("use", "pct", "min"):
            if k in new:
                v = list(new[k])[:6]
                s[k] = [bool(x) for x in v] if k == "use" else [max(0.0, float(x)) for x in v]
        for k, lo, hi in (("nsig", 1, 10), ("persist", 1, 10), ("auto_s", 0.5, 60), ("max_auto", 1, 20), ("auto_window_s", 2, 600),
                          ("filt_n", 1, 10), ("impulse", 0, 5), ("blank_s", 0, 3)):
            if k in new:
                s[k] = max(lo, min(hi, float(new[k])))
        s["persist"], s["max_auto"], s["filt_n"] = int(s["persist"]), int(s["max_auto"]), int(s["filt_n"])
        if new.get("reaction") in ("auto", "manual"):
            s["reaction"] = new["reaction"]
        if "learn" in new:
            s["learn"] = bool(new["learn"])
        refilter = s["filt_n"] != self.settings["filt_n"]
        self.settings = s
        with open(os.path.join(self.dir, "settings.json"), "w") as f:
            json.dump(s, f, indent=1)
        if refilter:
            self._rebuild()
        else:
            self._bands()
        return True, "collision settings saved"

    # ------------------------------------------------------------------ reference -> tolerance bands
    def _rebuild(self):
        fn = int(self.settings["filt_n"])
        grid = {}
        keys = sorted({k for run in self.runs for k in run})
        for key in keys:
            ser = [run[key] for run in self.runs if key in run and len(run[key]["x"]) > 3]
            if not ser:
                continue
            by_s = ser[0].get("mode") == "s"
            if by_s:
                lo_x = max(0.0, min(float(s["x"].min()) for s in ser))
                hi_x = min(1.0, max(float(s["x"].max()) for s in ser))
                xg = np.arange(round(lo_x, 2), hi_x + GRID_S / 2, GRID_S)
            else:
                xg = np.arange(0.0, max(float(s["x"][-1]) for s in ser) + GRID_T / 2, GRID_T)
            if len(xg) < 2:
                continue
            stack, noise = [], []
            for s in ser:
                f = _causal(s["tau"], fn)
                x = np.maximum.accumulate(s["x"]) if by_s else s["x"]
                x, i = np.unique(x, return_index=True)
                stack.append([np.interp(xg, x, f[i, j]) for j in range(f.shape[1])])
                nz = _noise(f)
                noise.append([np.interp(xg, x, nz[i, j]) for j in range(f.shape[1])])
            stack = np.array(stack)
            spread = stack.std(0).T if len(ser) > 1 else np.zeros((len(xg), stack.shape[1]))
            grid[key] = (xg, _smooth(stack.mean(0).T, 5), np.sqrt(spread ** 2 + np.max(noise, 0).T ** 2), by_s)
        self.grid = grid
        self._bands()

    def _bands(self):
        s = self.settings
        pct, mn = np.asarray(s["pct"], float) / 100.0, np.asarray(s["min"], float)
        band = {}
        for key, (xg, mean, std, _) in list(self.grid.items()):
            n = mean.shape[1]
            lim = np.maximum(np.maximum(pct[:n] * np.abs(mean), mn[:n]), float(s["nsig"]) * _env(std, np.max))
            band[key] = (_env(mean, np.min) - lim, _env(mean, np.max) + lim, lim)
        self.band = band

    def suggest(self, factor=1.5):
        """min N*m per joint from the recorded noise: factor x 99.9th percentile of |filtered - reference|"""
        if not self.runs or not self.grid:
            return None
        fn, dev = int(self.settings["filt_n"]), []
        for run in self.runs:
            for key, r in run.items():
                g = self.grid.get(key)
                if g is None or len(r["x"]) < 10:
                    continue
                f = _causal(r["tau"], fn)
                ref = np.array([np.interp(r["x"], g[0], g[1][:, j]) for j in range(f.shape[1])]).T
                dev.append(np.abs(f - ref))
        if not dev:
            return None
        p = factor * np.percentile(np.vstack(dev), 99.9, axis=0)
        floor = np.array([4.0, 4.0, 4.0, 1.5, 1.5, 1.5])[:len(p)]
        return [round(float(v), 1) for v in np.maximum(p, floor)]

    # ------------------------------------------------------------------ load (tool + part) correction
    def _payload_torque(self, q, m, com):
        """N*m each joint needs to hold m kg at `com` (m, flange frame); None without kinematics"""
        mdl = getattr(self.core.link, "model", None)
        if mdl is None or not hasattr(mdl, "joint_axes") or m <= 0:
            return None if mdl is None or not hasattr(mdl, "joint_axes") else np.zeros(len(q))
        names = ["joint_%d" % (i + 1) for i in range(len(q))]
        axes, F = mdl.joint_axes(dict(zip(names, q)), names)
        p = F[:3, :3] @ np.asarray(com, float) + F[:3, 3]
        return np.array([-(z @ np.cross(p - o, m * GRAV)) for o, z in axes])

    def _comp(self, q, ref_load, now_load):
        if ref_load is None or now_load is None:
            return None
        if abs(ref_load[0] - now_load[0]) < 0.02 and max(abs(a - b) for a, b in zip(ref_load[1:], now_load[1:])) < 1e-3:
            return None
        a, b = self._payload_torque(q, now_load[0], now_load[1:]), self._payload_torque(q, ref_load[0], ref_load[1:])
        return None if a is None or b is None else a - b

    @staticmethod
    def _ref_key(key):
        return key

    # ------------------------------------------------------------------ program hooks (called by Core)
    def prepare(self, name, steps, mode):
        """mode: record | add (one more recorded run) | monitor. Raises ValueError when not possible."""
        h = program_hash(steps)
        if mode == "monitor":
            if not self.load(name):
                raise ValueError("no collision reference for %s - record it first (developer)" % name)
            if self.meta.get("hash") != h:
                raise ValueError("program %s was changed after the reference was recorded - record it again" % name)
        else:
            self.load(name)
            if mode == "record" or self.meta.get("hash") != h:
                self.runs, self.meta = [], {}
        self.program, self.mode, self._hash = name, ("monitor" if mode == "monitor" else "record"), h
        self.held = self.need_manual = False
        self.event, self.trips, self.learned = None, 0, 0
        self._rec = {} if self.mode == "record" else None
        self._lrec = {} if (self.mode == "monitor" and self.settings["learn"]) else None
        self._cycle_hit = False
        self._stop.clear()
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def run_speed(self, asked):
        """monitored runs use the speed scale of the recording: same path timing as the reference"""
        if self.mode == "monitor" and self.meta.get("speed_scale"):
            return float(self.meta["speed_scale"])
        return asked

    def begin_step(self, k, loop, step, q_now):
        with self._lock:
            self._k, self._cyc, self._step = k, (0 if loop <= 1 else 1), step
            key = "%d_%d" % (self._cyc, k)
            ref = (self.runs[0].get(key) if self.runs else None)
            if step.get("type") == "ptp" and ref is not None and "q0" in ref and self.mode == "monitor":
                self._q0 = np.asarray(ref["q0"], float)          # same index as the recording
            else:
                self._q0 = np.asarray(q_now, float) if q_now is not None else None
            self._t0 = time.time()
            self._bad = np.zeros(6, int)
            self._imp = np.zeros(6)
            self._fb = None
            self._blank = max(getattr(self, "_blank", 0.0), time.time() + 0.1)

    def end_cycle(self, loop):
        """end of a cycle: a monitored cycle without a hit becomes one more reference run"""
        if self._lrec is None:
            return
        with self._lock:
            rec, self._lrec = self._lrec, {}
            clean, self._cycle_hit = not self._cycle_hit, False
        if clean and rec:
            threading.Thread(target=self._learn, args=(rec, loop), daemon=True).start()

    def _pack(self, rec):
        return {k: {"mode": v["mode"], "x": np.array(v["x"]), "tau": np.array(v["tau"]), "q0": v.get("q0"),
                    "load": v.get("load"), "load0": v.get("load0"), "x_load": v.get("x_load")}
                for k, v in rec.items() if len(v["x"]) > 3}

    def _learn(self, rec, loop):
        run = self._pack(rec)
        if not run:
            return
        n0 = int(self.meta.get("n_orig", 1))
        runs = list(self.runs) + [run]
        while len(runs) > MAX_RUNS and len(runs) > n0:
            del runs[n0]
        self.runs = runs
        self._rebuild()
        self.learned += 1
        self.meta.update(runs=len(self.runs), learned=len(self.runs) - n0)
        try:
            self._save()
        except OSError:
            pass
        self._ev("clean cycle %d learned - reference now %d run(s)" % (loop, len(self.runs)))

    def finish(self, ok, speed_scale, accel, tool):
        """end of the program run: stop sampling, store a recording"""
        self._stop.set()
        if self._th:
            self._th.join(1.0)
        msg = ""
        if self.mode == "record" and self._rec is not None:
            run = self._pack(self._rec)
            if ok and run:
                self.runs.append(run)
                self.meta = {"hash": self._hash, "program": self.program, "date": time.strftime("%Y-%m-%d %H:%M"),
                             "speed_scale": speed_scale, "accel": accel, "tool": tool, "runs": len(self.runs),
                             "n_orig": len(self.runs),
                             "loads": sorted({round(v["load"][0], 2) for v in run.values() if v.get("load")})}
                self._rebuild()
                self._save()
                msg = "collision reference recorded (%d run%s)" % (len(self.runs), "s" if len(self.runs) > 1 else "")
            else:
                msg = "recording not stored (program did not finish)"
        elif self.mode == "monitor":
            msg = "%d collision stop(s)" % self.trips
        self.mode, self._rec, self._lrec = "off", None, None
        self.held = False
        self._k = -1
        return msg

    # ------------------------------------------------------------------ stop / reset
    def tripped(self):
        return self.held

    def wait_reset(self, stop_event):
        """called by the program worker after a hit: wait for the auto or operator reset"""
        s = self.settings
        while not stop_event.is_set():
            now = time.time()
            if self._resume.wait(0.05):
                self._resume.clear()
                return True
            if s["reaction"] == "auto" and not self.need_manual and now - self.trip_t >= float(s["auto_s"]):
                self.auto_times.append(now)
                self._clear_hold("auto reset after %.0f s" % float(s["auto_s"]))
                return True
        return False

    def reset(self):
        if not self.held:
            return False, "no collision to reset"
        self.need_manual = False
        self._clear_hold("reset by the operator")
        self._resume.set()
        return True, "collision reset - the step continues"

    def _clear_hold(self, why):
        self.held = False
        self.event = None
        self._blank = time.time() + float(self.settings.get("blank_s", 0.6))   # re-start from standstill
        self._ev("resumed (%s)" % why)

    def _ev(self, text, level="info"):
        self.events.append("%s  %s" % (time.strftime("%H:%M:%S"), text))
        self.core.event("COLLISION", None, 0, text, level=level)

    def _trip(self, j, tau, ref, lim, how):
        self._resume.clear()
        self.held = True
        self.trip_t = time.time()
        self.trips += 1
        self._cycle_hit = True
        self.event = ("COLLISION J%d: torque %.1f N*m, reference %.1f N*m, allowed +-%.1f N*m (step %d) - %s"
                      % (j + 1, tau, ref, lim, self._k + 1, how))
        if self.settings["reaction"] != "auto":
            self.need_manual = True
        self.core.link.trigger("stop")                      # cancel the motion: the arm holds where it is
        self._ev(self.event + " - arm stopped and holding", level="error")
        if self.settings["reaction"] == "auto":            # Nth collision within the window: obstacle -> manual
            win = float(self.settings.get("auto_window_s", 60.0))
            self.hit_times.append(self.trip_t)
            while self.hit_times and self.trip_t - self.hit_times[0] > win:
                self.hit_times.popleft()
            if len(self.hit_times) >= int(self.settings["max_auto"]):
                self.need_manual = True
                self._ev("%d collisions in %.0f s - obstacle in the way? manual reset needed"
                         % (len(self.hit_times), win), level="error")

    # ------------------------------------------------------------------ 50 Hz sampling
    def _sample(self):
        s = self.core.link.snapshot()
        q = s.get("position") or []
        names = s.get("names") or []
        dt_ = {d["joint"]: d for d in s.get("drives", [])}
        eff = s.get("effort") or []
        tau = []
        for i, n in enumerate(names[:6]):
            v = dt_.get(n, {}).get("torque")
            if v is None or not math.isfinite(v):
                v = eff[i] if i < len(eff) else float("nan")
            tau.append(v)
        return np.asarray(q[:6], float), np.asarray(tau, float)

    def _loop(self):
        nxt = time.time()
        while not self._stop.is_set():
            nxt += DT
            try:
                self._tick()
            except Exception as e:      # noqa: BLE001 - never kill the guard silently
                self.log("collision guard: %s" % e)
            time.sleep(max(0.0, nxt - time.time()))

    def _tick(self):
        if self._k < 0 or self._step is None:
            return
        q, raw = self._sample()
        if len(q) < 6 or len(raw) < 6 or not np.all(np.isfinite(raw)):
            return
        with self._lock:
            st, key, now = self._step, "%d_%d" % (self._cyc, self._k), time.time()
            load = list(self.core.load())
            if st.get("type") == "ptp" and self._q0 is not None:
                d = np.radians(np.asarray(st["joints_deg"], float)) - self._q0
                dd = float(d @ d)
                by_s = dd > math.radians(0.5) ** 2
            else:
                by_s = False
            x = float(np.clip((q - self._q0) @ d / dd, -0.05, 1.05)) if by_s else now - self._t0
            fn = int(self.settings["filt_n"])
            if load != getattr(self, "_load_last", load):         # part gripped / released: restart the filter
                self._fb = None                                   # on the new load, let the gripper settle
                self._blank = max(self._blank, now + 0.3)
            self._load_last = load
            if self._fb is None or len(self._fb) != fn:
                self._fb = deque([raw] * fn, maxlen=fn)
            self._fb.append(raw)
            tau = np.mean(self._fb, 0)
            if self.held:
                return
            comp, ref0 = None, load
            if self.mode == "monitor":
                r0 = (self.runs[0].get(self._ref_key(key)) or {}) if self.runs else {}
                ref0 = r0.get("load", load)                       # recorded load (before / after a grip)
                if r0.get("x_load") is not None and x < float(r0["x_load"]) and r0.get("load0") is not None:
                    ref0 = r0["load0"]
                comp = self._comp(q, ref0, load)                  # other load now: remove its gravity torque
            rec = self._rec if self._rec is not None else self._lrec
            if rec is not None:                                   # learned cycles are stored as if they had
                lr = ref0 if self._rec is None else load          # carried the recorded load
                r = rec.setdefault(key, {"mode": "s" if by_s else "t", "x": [], "tau": [], "load": lr,
                                         "load0": lr, "q0": self._q0.tolist() if self._q0 is not None else None})
                if lr != r["load"]:
                    r["x_load"] = x                               # where the load changed (grip step)
                r["x"].append(x)
                r["tau"].append((raw - comp if comp is not None else raw).tolist())
                r["load"] = lr
            if self.mode != "monitor":
                self.live.append((key, round(x, 3), [round(v, 2) for v in tau]))
                return
            g, bd = self.grid.get(key), self.band.get(key)
            if g is None or bd is None:
                return
            if comp is not None:
                tau = tau - comp
            self.load_comp = [round(float(v), 2) for v in (comp if comp is not None else np.zeros(6))]
            i = int(min(max(np.searchsorted(g[0], x), 0), len(g[0]) - 1))
            lo, hi, lim = bd[0][i], bd[1][i], bd[2][i]
            dev = np.where(tau > hi, tau - hi, np.where(tau < lo, tau - lo, 0.0))
            self.dev = [round(float(v), 2) for v in (tau - g[1][i])]
            self.lim = [round(float(v), 2) for v in lim]
            self.live.append((key, round(x, 3), [round(float(v), 2) for v in tau]))
            if now < self._blank:
                self._bad[:] = 0
                self._imp[:] = 0
                return
            use = np.array(self.settings["use"], bool)[:6]
            exc = np.abs(dev) * use
            over = exc > 0
            self._bad = np.where(over, self._bad + 1, 0)
            self._imp = np.where(over, self._imp + exc * DT, self._imp * max(0.0, 1.0 - DT / 0.2))
            persist, ilim = int(self.settings["persist"]), float(self.settings["impulse"])
            if ilim > 0:
                hit = np.where((use & (self._bad >= persist) & (exc > lim)) | (self._imp >= ilim))[0]
            else:
                hit = np.where(self._bad >= persist)[0]
            if len(hit):
                j = int(hit[np.argmax(np.abs(dev[hit]) / lim[hit])])
                self._trip(j, float(tau[j]), float(g[1][i, j]), float(lim[j]),
                           "%.1f N*m beyond the limit, impulse %.2f N*m*s" % (exc[j], self._imp[j]))
                self._bad[:] = 0
                self._imp[:] = 0

    # ------------------------------------------------------------------ for the page
    def info(self, name=None):
        name = name or self.program
        if name:
            self.load(name)
        m = self.meta if name == self.program else {}
        rem = None
        if self.held and not self.need_manual and self.settings["reaction"] == "auto":
            rem = round(max(0.0, float(self.settings["auto_s"]) - (time.time() - self.trip_t)), 1)
        return {"program": name, "has_ref": bool(self.grid) and name == self.program, "meta": m,
                "mode": self.mode, "held": self.held, "need_manual": self.need_manual, "event": self.event,
                "auto_in": rem, "trips": self.trips, "learned": self.learned, "dev": self.dev, "lim": self.lim,
                "load_comp": self.load_comp, "settings": self.settings, "events": list(self.events)[-30:][::-1]}

    def curves(self, name, j):
        """reference + band of joint j over the program (concatenated steps), and the live samples"""
        self.load(name)
        out, x0 = [], 0.0
        def order(k):
            c, s = k.split("_")
            return int(c), int(s)
        for key in sorted(self.grid, key=order):
            xg, mean, _, by_s = self.grid[key]
            lo, hi, _ = self.band[key]
            span = 1.0 if by_s else float(xg[-1])
            out.append({"key": key, "x0": round(x0, 3), "by_s": by_s, "x": xg.round(3).tolist(),
                        "ref": mean[:, j].round(2).tolist(), "lo": lo[:, j].round(2).tolist(),
                        "hi": hi[:, j].round(2).tolist()})
            x0 += span + 0.1
        offs = {c["key"]: (c["x0"], c["by_s"]) for c in out}
        live = [(round(offs[k][0] + (x if offs[k][1] else x), 3), t[j]) for k, x, t in list(self.live) if k in offs]
        return {"steps": out, "live": live[-1500:]}
