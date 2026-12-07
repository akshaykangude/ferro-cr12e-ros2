#!/usr/bin/env python3
"""FERRO: turn the web-page recordings into graphs + a summary, and collect programs / events.

    python3 ~/ferro_humble_ws/run/export_results.py            # -> ~/ferro_humble_ws/results/
    python3 ~/ferro_humble_ws/run/export_results.py --out DIR  # other folder

results/
  README.md                      summary table of every recording (duration, ranges, torque peaks, cycles)
  recordings/<name>.csv          the recording (every sample, 20 Hz)
  recordings/<name>.png          position / velocity / acceleration / torque of J1..J6 over time
  programs/<name>.json           taught programs (recipes)
  events.jsonl, events.csv       fault / warning log
Needs python3-matplotlib (sudo apt install python3-matplotlib).
"""
import argparse
import csv
import json
import os
import shutil
import time

DATA = os.path.expanduser("~/.ferro_web")
COL = ["#0891b2", "#d97706", "#7c3aed", "#16a34a", "#db2777", "#334155"]


def read_rec(path):
    with open(path) as f:
        lines = [l for l in f if not l.startswith("#")]
    rows = list(csv.reader(lines))
    head, body = rows[0], rows[1:]
    idx = {h: i for i, h in enumerate(head)}

    def col(name):
        i = idx.get(name)
        if i is None:
            return None
        out = []
        for r in body:
            try:
                out.append(float(r[i]) if i < len(r) and r[i] != "" else float("nan"))
            except ValueError:
                out.append(float("nan"))
        return out
    return head, col


def stats(v):
    v = [x for x in v if x == x]
    return (min(v), max(v)) if v else (float("nan"), float("nan"))


def plot(name, col, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = col("t")
    groups = [("Position (deg)", "pos"), ("Velocity (deg/s)", "vel"), ("Acceleration (deg/s²)", "acc"),
              ("Torque (N·m)", "torque_Nm")]
    groups = [g for g in groups if col("J1_%s" % g[1]) is not None and any(x == x for x in col("J1_%s" % g[1]))]
    fig, axes = plt.subplots(len(groups), 1, figsize=(14, 3.1 * len(groups)), sharex=True)
    axes = axes if len(groups) > 1 else [axes]
    for ax, (title, key) in zip(axes, groups):
        for j in range(6):
            y = col("J%d_%s" % (j + 1, key))
            if y is not None:
                ax.plot(t, y, color=COL[j], lw=0.9, label="J%d" % (j + 1))
        ax.set_ylabel(title)
        ax.grid(alpha=0.3)
    axes[0].legend(ncol=6, loc="upper right", fontsize=9)
    axes[0].set_title("FERRO recording %s  (%.1f min, %d samples)" % (name, (t[-1] - t[0]) / 60 if t else 0, len(t)))
    axes[-1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)


def cycles(col):
    """Count program cycles: returns to Zero (all joints within 0.5 deg of 0) after being away."""
    pos = [col("J%d_pos" % j) for j in range(1, 7)]
    if any(p is None for p in pos):
        return None
    n, away = 0, False
    for k in range(len(pos[0])):
        at0 = all(abs(p[k]) < 0.5 for p in pos if p[k] == p[k])
        if at0 and away:
            n, away = n + 1, False
        elif not at0 and max(abs(p[k]) for p in pos if p[k] == p[k]) > 5:
            away = True
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.expanduser("~/ferro_humble_ws/results"))
    ap.add_argument("--no-plots", action="store_true")
    a = ap.parse_args()
    out = a.out
    for d in ("recordings", "programs"):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    try:
        import matplotlib  # noqa: F401
        can_plot = not a.no_plots
    except ImportError:
        can_plot = False
        print("!! python3-matplotlib missing - no graphs (sudo apt install python3-matplotlib)")

    lines = ["# FERRO results", "",
             "Exported %s from `~/.ferro_web` by `run/export_results.py`." % time.strftime("%Y-%m-%d %H:%M"), "",
             "## Recordings", "",
             "| Recording | Duration | Samples | Cycles to Zero | Faults | Range J1..J6 (deg) | Peak torque J1..J6 (N·m) | Graph |",
             "|---|---|---|---|---|---|---|---|"]
    recdir = os.path.join(DATA, "recordings")
    recs = sorted(f for f in os.listdir(recdir) if f.endswith(".csv")) if os.path.isdir(recdir) else []
    for f in recs:
        name = f[:-4]
        src = os.path.join(recdir, f)
        dst = os.path.join(out, "recordings", f)
        shutil.copy2(src, dst)
        try:
            head, col = read_rec(src)
            t = col("t") or []
            dur = (t[-1] - t[0]) if len(t) > 1 else 0
            rng = []
            for j in range(1, 7):
                lo, hi = stats(col("J%d_pos" % j) or [])
                rng.append("%.0f…%.0f" % (lo, hi) if lo == lo else "—")
            tq = []
            for j in range(1, 7):
                v = col("J%d_torque_Nm" % j)
                lo, hi = stats(v or [])
                tq.append("%.1f" % max(abs(lo), abs(hi)) if lo == lo else "—")
            faults = sum(1 for x in (col("fault") or []) if x == 1)
            png = ""
            if can_plot and len(t) > 1:
                plot(name, col, os.path.join(out, "recordings", name + ".png"))
                png = "![%s](recordings/%s.png)" % (name, name)
            lines.append("| `%s` | %.1f min | %d | %s | %s | %s | %s | %s |" % (
                name, dur / 60, len(t), cycles(col) if cycles(col) is not None else "—",
                "%d samples" % faults if faults else "none", " / ".join(rng), " / ".join(tq),
                "[png](recordings/%s.png)" % name if png else "—"))
            print("recording %-45s %6.1f min  %s" % (name, dur / 60, "graph saved" if png else ""))
        except Exception as e:      # noqa: BLE001 - one bad file must not stop the export
            lines.append("| `%s` | could not read: %s | | | | | | |" % (name, e))
    if not recs:
        lines.append("| (no recordings yet) | | | | | | | |")

    lines += ["", "## Graphs", ""]
    for f in recs:
        if os.path.isfile(os.path.join(out, "recordings", f[:-4] + ".png")):
            lines += ["### %s" % f[:-4], "", "![%s](recordings/%s.png)" % (f[:-4], f[:-4]), ""]

    pdir = os.path.join(DATA, "programs")
    progs = sorted(f for f in os.listdir(pdir) if f.endswith(".json")) if os.path.isdir(pdir) else []
    lines += ["## Programs", ""] + ["- [`%s`](programs/%s)" % (f[:-5], f) for f in progs] + [""]
    for f in progs:
        shutil.copy2(os.path.join(pdir, f), os.path.join(out, "programs", f))

    ev = os.path.join(DATA, "events.jsonl")
    if os.path.isfile(ev):
        shutil.copy2(ev, os.path.join(out, "events.jsonl"))
        with open(ev) as fi, open(os.path.join(out, "events.csv"), "w", newline="") as fo:
            w = csv.writer(fo)
            w.writerow(["time", "kind", "joint", "code", "level", "text"])
            n = 0
            for line in fi:
                try:
                    e = json.loads(line)
                except ValueError:
                    continue
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(e["t"])), e.get("kind"),
                            e.get("joint") or "", e.get("code") or "", e.get("level"), e.get("text")])
                n += 1
        lines += ["## Events", "", "%d events: [events.csv](events.csv)" % n, ""]
    with open(os.path.join(out, "README.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("results in %s  (%d recordings, %d programs)" % (out, len(recs), len(progs)))


if __name__ == "__main__":
    main()
