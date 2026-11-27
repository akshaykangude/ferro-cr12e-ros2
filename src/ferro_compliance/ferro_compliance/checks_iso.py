"""
Tests based on ISO 10218-1:2011 and ISO/TS 15066:2016.

They give engineering evidence for the risk assessment. They do NOT replace certification:
  * reduced speed: the standard asks for a *safety-rated* speed monitor; here the speed is measured.
  * PFL: Annex A gives the speed limits below; the final check needs a force/pressure gauge on the
    real cell (Annex A.4 / A.5).
  * e-stop: stop category, stopping time and distance are measured per joint (ISO 10218-1 Annex B
    asks for them at max speed / payload / extension - run with --estop-speed 1.0 and the payload on).
"""
import math
import time

from ferro_compliance.framework import check
from ferro_compliance.kin import Chain, Recorder, frame_speeds

# ISO/TS 15066:2016 Table A.2 (max permissible quasi-static force F [N], effective spring constant k [N/mm])
# and Table A.3 (effective mass of the body region m_H [kg]). Transient contact: 2 x F (Annex A.3.4);
# skull/forehead and face: transient contact NOT permitted.
BODY = {
    "skull_forehead":  (130, 150, 4.4, False),
    "face":            (65, 75, 4.4, False),
    "neck":            (150, 50, 1.2, True),
    "back_shoulders":  (210, 35, 40.0, True),
    "chest":           (140, 25, 40.0, True),
    "abdomen":         (110, 10, 40.0, True),
    "pelvis":          (180, 25, 40.0, True),
    "upper_arm_elbow": (150, 30, 3.0, True),
    "lower_arm_wrist": (160, 40, 2.0, True),
    "hand_finger":     (140, 75, 0.6, True),
    "thigh_knee":      (220, 50, 75.0, True),
    "lower_leg":       (130, 60, 75.0, True),
}
TCP_REDUCED = 0.250      # m/s, ISO 10218-1 5.6
SPEED_WINDOW = 0.10      # s, speed = displacement over 100 ms (filters /joint_states timing jitter)


def _first_still(samples, t_from, names, hold=0.15, vmax=0.01):
    """earliest time >= t_from after which every joint stays within vmax rad/s for `hold` seconds"""
    smp = [x for x in samples if x[0] >= t_from]
    for i, (t, q) in enumerate(smp):
        if smp[-1][0] - t < hold:                     # not enough data left to prove it
            return None
        win = []
        for x in smp[i:]:                             # up to the first sample at/after t + hold
            win.append(x)                             # (Gazebo publishes with gaps of 0.1-0.3 s)
            if x[0] >= t + hold:
                break
        span = win[-1][0] - t
        if max(abs(x[1][j] - q[j]) for x in win for j in names) <= vmax * span:
            return t
    return None


def _free_swing(ctx, i, start, options):
    """first joint offset from `options` whose path (5 samples) stays in the window and collision-free"""
    n = ctx.arm_joints()[i]
    e = ctx.table["joints"][n]
    for d in options:
        if not (e["lower"] <= start[i] + d <= e["upper"]):
            continue
        ok = True
        for f in (0.25, 0.5, 0.75, 1.0):
            q = list(start)
            q[i] += d * f
            if not ctx.robot.check_state(q)[0]:
                ok = False
                break
        if ok:
            return d
    return None


def _chain(ctx):
    ctx.require(ctx.robot._urdf is not None, "no /robot_description")
    return Chain(ctx.robot._urdf)


def _moving_links(ch):
    return sorted(l for l in ch.downstream("joint_1"))


def _motion_set(ctx, speed):
    """Representative cell moves: named poses, a base swing, straight-line moves. Records /joint_states
    during all of them and returns to the start pose. -> samples"""
    r = ctx.robot
    ctx.wait_ready()
    start = r.joints()
    poses = r.named_poses()
    done = []
    # defined start pose (not measured): results must not depend on where the previous test left the arm
    if "ready" in poses:
        res = r.move_named("ready", speed=0.2)
        ctx.require(res, "move to ready failed: %s" % res.message)
    rec = Recorder(r)

    def do(label, fn):
        res = fn()
        ctx.require(res, "%s failed: %s" % (label, res.message))
        done.append(label)
    try:
        q = r.joints()
        d = _free_swing(ctx, 0, q, (0.6, -0.6, 0.4, -0.4))
        ctx.require(d is not None, "no collision-free J1 swing from this pose")
        q1 = list(q)
        q1[0] += d
        do("J1 swing", lambda: r.move_joints(q1, speed=speed))
        do("J1 back", lambda: r.move_joints(q, speed=speed))
        do("LIN down 10 cm", lambda: r.move_relative(dz=-0.10, speed=speed))
        do("LIN up 10 cm", lambda: r.move_relative(dz=0.10, speed=speed))
        if "pick_low" in poses and "ready" in poses:
            do("pick_low", lambda: r.move_named("pick_low", speed=speed))
            do("ready", lambda: r.move_named("ready", speed=speed))
        samples = rec.samples()
    finally:
        ctx.data["moves"] = done
        rec.close()
    back = r.move_joints(start, speed=0.2)                 # return (not measured)
    if not back:
        ctx.warn("return to start failed: %s" % back.message)
    return samples


@check("iso10218.reduced_speed_tcp", "Teach / reduced speed: TCP stays <= 250 mm/s",
       motion=True, real_motion=True, standard="ISO 10218-1:2011 5.6")
def reduced_speed_tcp(ctx):
    ch = _chain(ctx)
    tcp = ctx.robot.tcp_frame
    s = ctx.args.teach_speed
    samples = _motion_set(ctx, s)
    peak, _ = frame_speeds(ch, samples, _moving_links(ch), window=SPEED_WINDOW)
    ctx.require(tcp in peak, "TCP frame %s not in the URDF" % tcp)
    v = peak[tcp]
    ctx.data.update({"speed_scaling": s, "peak_tcp_mm_s": v * 1000, "limit_mm_s": TCP_REDUCED * 1000,
                     "peak_any_point_mm_s": max(peak.values()) * 1000,
                     "max_scaling_for_250mm_s": s * TCP_REDUCED / v if v > 0 else None,
                     "per_frame_mm_s": {k: x * 1000 for k, x in peak.items()}})
    ctx.require(v > 0.005, "TCP did not move")
    ctx.require(v <= TCP_REDUCED, "TCP %.0f mm/s at speed %.2f > 250 mm/s - use speed <= %.3f in teach mode"
                % (v * 1000, s, s * TCP_REDUCED / v))


@check("iso15066.pfl_contact_force", "PFL: every point of the arm is slower than the transient-contact "
       "speed limit of the exposed body regions (Annex A pre-check)",
       motion=True, real_motion=True, standard="ISO/TS 15066:2016 Annex A")
def pfl_contact_force(ctx):
    ch = _chain(ctx)
    regions = ctx.args.pfl_regions
    for reg in regions:
        ctx.require(reg in BODY, "unknown body region %s (known: %s)" % (reg, ", ".join(BODY)))
    M = ch.moving_mass("joint_1")
    m_r = M / 2.0 + ctx.args.payload                                   # A.3: m_R = M/2 + m_L
    allowed = {}
    for reg in regions:
        F, k, m_h, transient_ok = BODY[reg]
        if not transient_ok:
            ctx.fail("%s: transient contact is not permitted - it must be excluded by the cell layout" % reg)
        mu = 1.0 / (1.0 / m_h + 1.0 / m_r)                              # A.2 reduced mass
        allowed[reg] = (2.0 * F) / math.sqrt(mu * k * 1000.0)           # A.6 v_rel,max
    worst = min(allowed, key=allowed.get)
    v_lim = allowed[worst]
    s = ctx.args.collab_speed
    samples = _motion_set(ctx, s)
    peak, _ = frame_speeds(ch, samples, _moving_links(ch), window=SPEED_WINDOW)
    fastest = max(peak, key=peak.get)
    v = peak[fastest]
    ctx.data.update({"moving_mass_kg": M, "payload_kg": ctx.args.payload, "effective_robot_mass_kg": m_r,
                     "allowed_speed_m_s": allowed, "limiting_region": worst, "speed_scaling": s,
                     "peak_point": fastest, "peak_speed_m_s": v,
                     "per_frame_m_s": peak,
                     "max_scaling_estimate": s * v_lim / v if v > 0 else None,
                     "note": "speeds of link frames (joint axes, flange, TCP); confirm with a force/pressure "
                             "gauge on the real cell (ISO/TS 15066 A.4/A.5)"})
    ctx.require(v > 0.005, "arm did not move")
    ctx.require(v <= v_lim, "%s moves %.2f m/s > %.2f m/s allowed for %s - use speed <= %.3f in collaborative "
                "operation" % (fastest, v, v_lim, worst, s * v_lim / v))


@check("iso10218.estop_category", "E-stop: stop category, stopping time and distance per joint",
       motion=True, real_motion=True, standard="ISO 10218-1:2011 5.5.2 / Annex B, IEC 60204-1 9.2.2")
def estop_category(ctx):
    r = ctx.robot
    ch = _chain(ctx)
    names = ctx.arm_joints()
    tcp = r.tcp_frame
    per = {}
    for n in ctx.args.estop_joints:
        ctx.require(n in names, "unknown joint %s" % n)
        if r.is_real and not r.ready:
            ctx.require(r.enable(), "re-enable failed")
        ctx.wait_ready()
        i = names.index(n)
        start = r.joints()
        d = _free_swing(ctx, i, start, (1.0, -1.0, 0.7, -0.7))
        if d is None:
            ctx.warn("%s skipped: no collision-free 40 deg swing from this pose" % n)
            continue
        travel = abs(d)
        tgt = list(start)
        tgt[i] += d
        rec = Recorder(r)
        try:
            m = r.move_joints(tgt, speed=ctx.args.estop_speed, wait=False)
            end = time.time() + 15
            while time.time() < end and abs(r.joints()[i] - start[i]) < 0.45 * travel and not m.done():
                time.sleep(0.005)
            if abs(r.joints()[i] - start[i]) < 0.45 * travel:
                res = m.result(timeout=1.0)
                ctx.fail("%s test move did not run: %s" % (n, res.message if res is not None else "timeout"))
            t_trig = rec.samples()[-1][0]          # last state before the e-stop
            t0 = time.time()
            r.estop()
            stopped_t = None
            while time.time() - t0 < 3.0 and stopped_t is None:
                time.sleep(0.05)
                stopped_t = _first_still(rec.samples(), t_trig, names)
            m.result(timeout=5.0)
            smp = rec.samples()
        finally:
            rec.close()
        before = [x for x in smp if x[0] <= t_trig]
        q_trig = before[-1][1]
        v_trig = 0.0
        win = [x for x in before if x[0] >= t_trig - 0.06]
        if len(win) > 1 and win[-1][0] - win[0][0] > 0.02:
            v_trig = abs(win[-1][1][n] - win[0][1][n]) / (win[-1][0] - win[0][0])
        q_stop = smp[-1][1]
        dq = abs(q_stop[n] - q_trig[n])
        p0, p1 = ch.fk(q_trig)[tcp][:3, 3], ch.fk(q_stop)[tcp][:3, 3]
        powered = bool(getattr(r, "_drive", None) and r._drive.armed) if r.is_real else None
        if not r.is_real:
            cat = "n/a (simulation: motion cancelled, no drive power)"
        elif powered:
            cat = "2 (drives still powered) - NOT allowed for an e-stop"
        else:
            cat = "1 (controlled quick stop, then drives disabled)" if dq > 1e-3 else "0 (immediate disable)"
        per[n] = {"speed_at_trigger_rad_s": v_trig, "stop_time_s": None if stopped_t is None else stopped_t - t_trig,
                  "stop_angle_deg": math.degrees(dq), "tcp_stop_distance_mm": float(1000 * ((p1 - p0) ** 2).sum() ** 0.5),
                  "category": cat}
        ctx.data[n] = per[n]
        # back to start (re-enable first on the real arm)
        if r.is_real:
            r.enable()
        back = r.move_joints(start, speed=0.3)
        if not back:
            ctx.warn("%s return move failed: %s" % (n, back.message))
        ctx.require(stopped_t is not None, "%s still moving 3 s after e-stop" % n)
        ctx.require(per[n]["stop_time_s"] <= ctx.args.estop_time,
                    "%s stop time %.2f s > %.2f s" % (n, per[n]["stop_time_s"], ctx.args.estop_time))
        ctx.require(per[n]["stop_angle_deg"] <= ctx.args.estop_distance,
                    "%s stopping angle %.1f deg > %.1f deg" % (n, per[n]["stop_angle_deg"], ctx.args.estop_distance))
        if r.is_real:
            ctx.require(not powered, "%s: drives still enabled after e-stop (category 2)" % n)
