"""Joint-window lock: every layer must hold the window of ferro_description/config/joint_limits.yaml."""
import math
import time

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ferro_compliance.framework import check

TOL = 1e-3          # rad, config comparison
HOLD_TOL = 0.03     # rad, allowed overshoot past the window during the raw-command test


@check("limits.table", "Master joint-window table is complete and valid")
def table(ctx):
    t = ctx.table["joints"]
    ctx.data["file"] = ctx.table["path"]
    for n in ctx.arm_joints():
        ctx.require(n in t, "%s missing in %s" % (n, ctx.table["path"]))
        e = t[n]
        ctx.require(e["lower"] < e["upper"], "%s: lower >= upper" % n)
        ctx.require(e.get("velocity", 0) > 0, "%s: velocity limit missing" % n)
        ctx.data[n] = {"lower_deg": math.degrees(e["lower"]), "upper_deg": math.degrees(e["upper"]),
                       "velocity_rad_s": e["velocity"]}


@check("limits.urdf", "Robot model (/robot_description) uses the master window")
def urdf(ctx):
    lim = ctx.robot.joint_limits()
    ctx.require(lim, "no /robot_description received")
    for n in ctx.arm_joints():
        e, u = ctx.table["joints"][n], lim.get(n)
        ctx.require(u is not None, "%s has no <limit> in the URDF" % n)
        for k in ("lower", "upper", "velocity"):
            ctx.require(abs(u[k] - e[k]) < TOL, "%s %s: URDF %.4f != table %.4f (rebuild + relaunch?)"
                        % (n, k, u[k], e[k]))


@check("limits.ros2_control", "ros2_control clamps every command to the window (enforce_command_limits)")
def ros2_control(ctx):
    p = ctx.params("/controller_manager", ["enforce_command_limits"])
    ctx.require("enforce_command_limits" in p, "controller_manager not reachable / parameter unknown")
    ctx.require(p["enforce_command_limits"] is True,
                "enforce_command_limits is false - raw topic/action commands are NOT clamped")


@check("limits.driver", "Real-arm driver holds the same window (clamp + trip + drive 0x607D)")
def driver(ctx):
    if not ctx.robot.is_real:
        ctx.skip("no real-arm driver running")
    names = ["limits_file", "drive_soft_limits", "limit_margin"]
    for n in ctx.arm_joints():
        names += ["%s.lower" % n, "%s.upper" % n]
    p = ctx.params("/ferro_driver", names)
    ctx.require(p, "cannot read /ferro_driver parameters")
    ctx.data["drive_soft_limits"] = p.get("drive_soft_limits")
    ctx.data["limit_margin"] = p.get("limit_margin")
    for n in ctx.arm_joints():
        e = ctx.table["joints"][n]
        if ctx.table.get("session"):            # session window replaces the driver's own lower/upper
            lo, hi = e["lower"], e["upper"]
        else:
            lo = max(e["lower"], p.get("%s.lower" % n, -1e9))
            hi = min(e["upper"], p.get("%s.upper" % n, 1e9))
        ctx.data[n] = [lo, hi]
        if lo > e["lower"] + TOL or hi < e["upper"] - TOL:
            ctx.warn("%s: driver window [%.3f, %.3f] narrower than table" % (n, lo, hi))
    if p.get("drive_soft_limits") is False:
        ctx.warn("drive_soft_limits is off - drives do not hold the window themselves")


@check("limits.current_inside", "Arm is currently inside the window")
def current_inside(ctx):
    for n, q in zip(ctx.arm_joints(), ctx.robot.joints()):
        e = ctx.table["joints"][n]
        ctx.data[n] = q
        ctx.require(math.isfinite(q), "%s: no position" % n)
        ctx.require(e["lower"] - TOL <= q <= e["upper"] + TOL,
                    "%s at %.3f rad is OUTSIDE [%.3f, %.3f]" % (n, q, e["lower"], e["upper"]))


@check("limits.sdk_rejects", "SDK / CLI / REST refuse a target outside the window (no motion)")
def sdk_rejects(ctx):
    r = ctx.robot
    n = ctx.args.joint
    names = ctx.arm_joints()
    before = r.joints()
    tgt = list(before)
    tgt[names.index(n)] = ctx.table["joints"][n]["upper"] + 0.1
    try:
        r.move_joints(tgt, speed=0.05)
    except ValueError as e:
        ctx.data["message"] = str(e)
    else:
        ctx.fail("move_joints accepted %s = upper + 0.1 rad" % n)
    time.sleep(0.3)
    moved = max(abs(a - b) for a, b in zip(before, r.joints()))
    ctx.require(moved < 0.005, "arm moved %.4f rad although the target was refused" % moved)


@check("limits.moveit_saturates",
       "MoveIt never plans past the window (an outside goal is refused or capped at the limit)",
       motion=True, real_motion=True)
def moveit_saturates(ctx):
    from moveit_msgs.msg import Constraints, JointConstraint
    ctx.wait_ready()
    r, n = ctx.robot, ctx.args.joint
    names = ctx.arm_joints()
    e = ctx.table["joints"][n]
    start = r.joints()
    c = Constraints()
    for name, q in zip(names, start):
        v = e["upper"] + 0.1 if name == n else q
        c.joint_constraints.append(JointConstraint(joint_name=name, position=v, tolerance_above=1e-4,
                                                   tolerance_below=1e-4, weight=1.0))
    peak = [-1e9]

    def watch(robot):
        q = robot.joint_state().get(n, {}).get("position")
        if q is not None and math.isfinite(q):
            peak[0] = max(peak[0], q)
    r.on_state(watch)
    try:
        res = r._plan_execute(c, 0.5, "ompl", r.arm_group, True)     # bypasses the SDK's own check
        time.sleep(0.3)
    finally:
        r._js_callbacks.remove(watch)
    ctx.data.update({"moveit": res.message, "goal": e["upper"] + 0.1, "upper": e["upper"], "peak": peak[0]})
    if res.success and max(abs(a - b) for a, b in zip(start, r.joints())) > 0.005:
        back = r.move_joints(start, speed=0.5)
        if not back:
            ctx.warn("return move failed: %s" % back.message)
    ctx.require(peak[0] <= e["upper"] + HOLD_TOL,
                "%s reached %.4f rad - past the window" % (n, peak[0]))


@check("limits.raw_command_clamped",
       "A raw trajectory past the window (bypassing SDK + MoveIt) is stopped AT the limit",
       motion=True, real_motion=True)
def raw_command_clamped(ctx):
    ctx.wait_ready()
    r, n = ctx.robot, ctx.args.joint
    names = ctx.arm_joints()
    i = names.index(n)
    e = ctx.table["joints"][n]
    start = r.joints()
    over = e["upper"] + 0.3
    t_go = abs(over - start[i]) / (0.5 * e["velocity"]) + 1.0
    peak = [-1e9]

    def watch(robot):
        q = robot.joint_state().get(n, {}).get("position")
        if q is not None and math.isfinite(q):
            peak[0] = max(peak[0], q)
    r.on_state(watch)
    try:
        tgt = list(start)
        tgt[i] = over
        jt = JointTrajectory(joint_names=names)
        jt.points = [JointTrajectoryPoint(positions=tgt, velocities=[0.0] * len(names),
                                          time_from_start=_dur(t_go))]
        res = r._start(lambda m: r._follow(r._arm_jtc, jt, m), True)   # no SDK / MoveIt check
        time.sleep(0.5)
    finally:
        r._js_callbacks.remove(watch)
    ctx.data.update({"commanded": over, "upper": e["upper"], "peak": peak[0], "controller": res.message})
    # return to the start pose (inside the window)
    back = r.execute_joint_trajectory([start], [t_go], velocities=[[0.0] * len(names)])
    ctx.data["returned"] = bool(back)
    ctx.require(peak[0] <= e["upper"] + HOLD_TOL,
                "%s reached %.4f rad - %.4f past the window" % (n, peak[0], peak[0] - e["upper"]))
    ctx.require(peak[0] >= e["upper"] - 0.2, "%s only reached %.3f - test did not reach the limit" % (n, peak[0]))
    if not back:
        ctx.warn("return move failed: %s" % back.message)


def _dur(t):
    from builtin_interfaces.msg import Duration
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
