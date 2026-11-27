"""
ferro_compliance - run the FERRO compliance tests against whatever is running (mock, Gazebo, real arm)
and write a report to ~/ferro_reports/.

  ros2 run ferro_compliance ferro_compliance                 # checks that do not move the arm
  ros2 run ferro_compliance ferro_compliance --motion        # + small test moves
  ros2 run ferro_compliance ferro_compliance --motion --real-motion   # + drive a joint into its limit (real arm)
  ros2 run ferro_compliance ferro_compliance --only 'limits.*'
  ros2 run ferro_compliance ferro_compliance --list
  ros2 run ferro_compliance ferro_limits                     # joint-window table + all limit layers
Exit code 0 = no FAIL/ERROR.
"""
import argparse
import datetime
import json
import math
import os
import sys

from ferro_compliance import checks_limits, checks_motion, checks_iso  # noqa: F401,I001  (registers the checks, in this order)
from ferro_compliance.framework import REGISTRY, Ctx, load_master_table, run_checks, select


def _args(argv, limits_only=False):
    ap = argparse.ArgumentParser(prog="ferro_limits" if limits_only else "ferro_compliance",
                                 description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="*", default=[], help="test id patterns, e.g. 'limits.*'")
    ap.add_argument("--motion", action="store_true", help="allow tests that move the arm (small moves)")
    ap.add_argument("--real-motion", action="store_true",
                    help="real arm: also allow driving a joint into its window limit")
    ap.add_argument("--joint", default="joint_6", help="joint used by single-joint tests (default joint_6)")
    ap.add_argument("--stop-time", type=float, default=0.5, help="max seconds for stop_response")
    # ISO 10218-1 / ISO/TS 15066 tests
    ap.add_argument("--teach-speed", type=float, default=0.1, help="speed scaling used in teach mode (reduced speed)")
    ap.add_argument("--collab-speed", type=float, default=0.25, help="speed scaling used in collaborative operation")
    ap.add_argument("--payload", type=float, default=0.0, help="payload in kg (on top of the end effector)")
    ap.add_argument("--pfl-regions", nargs="+", default=["hand_finger", "lower_arm_wrist", "upper_arm_elbow",
                                                          "chest", "abdomen", "back_shoulders"],
                    help="body regions an operator can expose to the arm (ISO/TS 15066 Table A.2)")
    ap.add_argument("--estop-joints", nargs="+", default=["joint_%d" % i for i in range(1, 7)])
    ap.add_argument("--estop-speed", type=float, default=0.5, help="speed scaling while the e-stop is triggered")
    ap.add_argument("--estop-time", type=float, default=0.5, help="max stopping time [s]")
    ap.add_argument("--estop-distance", type=float, default=10.0, help="max stopping angle [deg]")
    ap.add_argument("--limits-file", default="",
                    help="joint window the stack was launched with (e.g. ~/.ros/ferro_session_limits.yaml)")
    ap.add_argument("--report-dir", default=os.path.expanduser("~/ferro_reports"))
    ap.add_argument("--no-report", action="store_true")
    ap.add_argument("--list", action="store_true")
    return ap.parse_args(argv)


def _print_table(path=None, log=print):
    t = load_master_table(path)
    log("Joint window (master table: %s)" % t["path"])
    log("  %-8s %10s %10s %12s" % ("joint", "min [deg]", "max [deg]", "vmax [deg/s]"))
    for n, e in t["joints"].items():
        log("  %-8s %10.1f %10.1f %12.1f" % (n, math.degrees(e["lower"]), math.degrees(e["upper"]),
                                            math.degrees(e.get("velocity", float("nan")))))


def _run(argv, limits_only=False):
    args = _args(argv, limits_only)
    if args.list:
        for c in REGISTRY:
            tag = "planned" if c.planned else ("motion" if c.motion else "static")
            print("  %-34s [%-7s] %s%s" % (c.id, tag, c.title, ("  (%s)" % c.standard) if c.standard else ""))
        return 0
    if limits_only:
        _print_table(os.path.expanduser(args.limits_file) if args.limits_file else None)
        print()
        args.only = args.only or ["limits.table", "limits.urdf", "limits.ros2_control", "limits.driver",
                                  "limits.current_inside"]
        args.no_report = True
    checks = select(args.only)
    if not checks:
        print("no test matches %s" % args.only)
        return 2

    from ferro_sdk import Ferro
    print("connecting to FERRO ...")
    robot = Ferro(connect_timeout=15.0)
    try:
        if not robot.joints() or any(math.isnan(q) for q in robot.joints()):
            print("No FERRO robot is running (no /joint_states). Start mock / Gazebo / real launch first.")
            return 2
        ctx = Ctx(robot, args)
        mode = ctx.mode
        print("target: %s   tests: %d%s\n" % (mode, len(checks), "" if args.motion else "   (static only, add --motion)"))
        results = run_checks(ctx, checks)
    finally:
        robot.shutdown()

    counts = {}
    for r in results:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    print("\n" + "  ".join("%s %d" % kv for kv in sorted(counts.items())))
    if not args.no_report:
        _write_report(args.report_dir, mode, results, counts)
    return 1 if counts.get("FAIL") or counts.get("ERROR") else 0


def _write_report(d, mode, results, counts):
    os.makedirs(d, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(d, "compliance_%s" % stamp)
    meta = {"robot": "FERRO (Honpine CR-12E-C00)", "target": mode, "time": stamp, "summary": counts,
            "joint_window": load_master_table(), "results": results}
    with open(base + ".json", "w") as f:
        json.dump(meta, f, indent=2)
    with open(base + ".md", "w") as f:
        f.write("# FERRO compliance report\n\n- target: **%s**\n- time: %s\n- summary: %s\n\n"
                % (mode, stamp, ", ".join("%s %d" % kv for kv in sorted(counts.items()))))
        f.write("| result | test | standard | details |\n|---|---|---|---|\n")
        for r in results:
            f.write("| %s | %s<br>%s | %s | %s |\n" % (r["status"], r["id"], r["title"], r["standard"] or "",
                                                     (r["message"] or "").replace("|", "/")))
        f.write("\n## Measurements\n\n```json\n%s\n```\n" % json.dumps({r["id"]: r["data"] for r in results}, indent=1))
    print("report: %s.md  (+ .json)" % base)


def main(argv=None):
    sys.exit(_run(sys.argv[1:] if argv is None else argv))


def limits_main(argv=None):
    sys.exit(_run(sys.argv[1:] if argv is None else argv, limits_only=True))


if __name__ == "__main__":
    main()
