"""
Tiny compliance-test framework for FERRO.

A test is a function registered with @check. It gets a Ctx and returns nothing (PASS),
or calls ctx.fail(...) / ctx.skip(...) / ctx.warn(...). Measurements go in ctx.data[...] and
end up in the report. Example (put it in any checks_*.py module of this package):

    from ferro_compliance.framework import check

    @check("motion.my_test", "What it proves", motion=True, standard="ISO 10218-1 5.x")
    def my_test(ctx):
        r = ctx.robot.move_joints([0, 0, 0, 0, 0, 0], speed=0.2)
        ctx.require(r.success, "move failed: %s" % r.message)
        ctx.data["duration_s"] = r.duration
"""
import fnmatch
import math
import os
import time
import traceback

import yaml

REGISTRY = []           # list of Check, in registration order


class Check:
    def __init__(self, cid, title, fn, motion=False, real_motion=False, standard="", planned=False):
        self.id, self.title, self.fn = cid, title, fn
        self.motion = motion                # moves the arm -> needs --motion
        self.real_motion = real_motion      # moves the REAL arm far -> needs --real-motion too
        self.standard = standard            # clause it supports (free text)
        self.planned = planned              # placeholder for a future test


def check(cid, title, motion=False, real_motion=False, standard="", planned=False):
    def deco(fn):
        REGISTRY.append(Check(cid, title, fn, motion, real_motion, standard, planned))
        return fn
    return deco


class Skip(Exception):
    pass


class Fail(Exception):
    pass


class Ctx:
    def __init__(self, robot, args):
        self.robot = robot
        self.args = args
        self.data = {}
        self.warnings = []
        lf = getattr(args, "limits_file", None)
        self.table = load_master_table(os.path.expanduser(lf) if lf else None)
        self._pcache = {}
        self._pclients = {}

    # --- verdict helpers
    def fail(self, msg):
        raise Fail(msg)

    def skip(self, msg):
        raise Skip(msg)

    def require(self, cond, msg):
        if not cond:
            raise Fail(msg)

    def warn(self, msg):
        self.warnings.append(msg)

    # --- environment
    @property
    def mode(self):
        if self.robot.is_real:
            tr = self.params("/ferro_driver", ["transport"]).get("transport")
            return "real-stack/sim-drives" if tr == "sim" else "real-arm"
        return "simulation"

    def params(self, node, names, timeout=5.0):
        """Read parameters of another node -> {name: value} (missing ones left out)."""
        from rcl_interfaces.srv import GetParameters
        from rclpy.parameter import parameter_value_to_python
        key = (node, tuple(names))
        if key in self._pcache:
            return self._pcache[key]
        srv = node.rstrip("/") + "/get_parameters"
        if srv not in self._pclients:                  # one client per node, kept (discovery is slow)
            self._pclients[srv] = self.robot.node.create_client(GetParameters, srv)
        cli = self._pclients[srv]
        out = {}
        for _attempt in range(2):                      # the stack can be busy: retry once
            if not cli.wait_for_service(timeout_sec=timeout):
                continue
            fut = cli.call_async(GetParameters.Request(names=list(names)))
            end = time.time() + timeout
            while not fut.done() and time.time() < end:
                time.sleep(0.01)
            if fut.done() and fut.result() is not None:
                for n, v in zip(names, fut.result().values):
                    if v.type != 0:
                        out[n] = parameter_value_to_python(v)
                break
        self._pcache[key] = out
        return out

    def arm_joints(self):
        return self.robot.group_joints()

    def wait_ready(self):
        if not self.robot.ready:
            self.skip("arm not enabled (real arm: call enable first)")


def load_master_table(path=None):
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("ferro_description"), "config", "joint_limits.yaml")
    with open(path) as f:
        doc = yaml.safe_load(f) or {}
    return {"path": path, "joints": doc.get("joint_limits", {}), "session": "joint_1" in doc}


def select(patterns):
    if not patterns:
        return list(REGISTRY)
    out = []
    for c in REGISTRY:
        if any(fnmatch.fnmatch(c.id, p) for p in patterns):
            out.append(c)
    return out


def run_checks(ctx, checks, log=print):
    results = []
    for c in checks:
        ctx.data, ctx.warnings = {}, []
        t0 = time.time()
        if c.planned:
            status, msg = "PLANNED", "not implemented yet"
        elif c.motion and not ctx.args.motion:
            status, msg = "SKIP", "moves the arm - run with --motion"
        elif c.real_motion and ctx.robot.is_real and not ctx.args.real_motion:
            status, msg = "SKIP", "large motion on the real arm - run with --real-motion"
        else:
            try:
                c.fn(ctx)
                status, msg = ("WARN" if ctx.warnings else "PASS"), "; ".join(ctx.warnings)
            except Skip as e:
                status, msg = "SKIP", str(e)
            except Fail as e:
                status, msg = "FAIL", str(e)
            except Exception as e:  # noqa: BLE001
                status, msg = "ERROR", "%s: %s" % (type(e).__name__, e)
                ctx.data["traceback"] = traceback.format_exc(limit=4)
        res = {"id": c.id, "title": c.title, "standard": c.standard, "status": status, "message": msg,
               "seconds": round(time.time() - t0, 2), "data": _clean(ctx.data)}
        results.append(res)
        log("  %-7s %-34s %s" % (status, c.id, msg[:110]))
    return results


def _clean(d):
    if isinstance(d, dict):
        return {k: _clean(v) for k, v in d.items()}
    if isinstance(d, (list, tuple)):
        return [_clean(v) for v in d]
    if isinstance(d, float):
        return None if not math.isfinite(d) else round(d, 5)
    return d
