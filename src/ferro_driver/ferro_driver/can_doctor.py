#!/usr/bin/env python3
"""
can_doctor (master_doctor.py) - automatic CAN diagnosis of ALL motors on BOTH CANalyst-II channels.
Motors are NEVER enabled (no controlword writes): only reads + NMT state commands.

Default layout:  CAN1 = motors 1..6 (all joints on one bus; two buses: --expect "1:1,2,3;2:4,5,6")

    ros2 run ferro_driver can_doctor
    ros2 run ferro_driver can_doctor --expect "1:1,2,3,4,5,6" --ratios "1:101"
    ros2 run ferro_driver can_doctor --no-reset          (do not send NMT reset-communication)

Per channel it does:
  1. bit-rate search (1M first, others only if the channel is silent)
  2. node discovery: heartbeats (+period / missed beats), NMT reset boot-ups, SDO sweep 1..127
  3. expected vs found motors
  4. per motor: SDO with the default settings; if that fails, iterates send variants
     (time flag, single-shot, DLC 4) x NMT states (start / pre-op / reset) and keeps the best
  5. ACK test (TX error counter + TX buffer) - hardware vs firmware verdict
  6. per motor details: identity, heartbeat time, state, fault, mode, position, speed,
     torque, limits
Then: wiring check between channels, one summary table, verdict per motor, best
settings for the app, and a report file can_master_report_<date>.txt.
"""
import argparse
import datetime
import functools
import os
import subprocess
import sys
import time

# ------------------------------------------------------------------ packages
NEEDED = {"canalystii": "canalystii", "usb": "pyusb"}
if os.name == "nt":
    NEEDED["libusb_package"] = "libusb-package"
missing = []
for mod, pkg in NEEDED.items():
    try:
        __import__(mod)
    except ImportError:
        missing.append(pkg)
if missing:
    sys.exit("missing python packages: %s\n  pip3 install --break-system-packages %s"
             % (" ".join(missing), " ".join(missing)))

import canalystii                       # noqa: E402
from canalystii import protocol         # noqa: E402
import usb.core                         # noqa: E402
import usb.util                         # noqa: E402


def _quiet_del(self):
    try:
        self._dev.reset()
    except Exception:
        pass


canalystii.CanalystDevice.__del__ = _quiet_del

ap = argparse.ArgumentParser()
ap.add_argument("--expect", default="1:1,2,3,4,5,6", help='expected motors, e.g. "1:1,2,3,4,5,6"')
ap.add_argument("--ratios", default="1:101", help='gear ratio per node, e.g. "1:101,2:101,4:81"')
ap.add_argument("--default-ratio", type=int, default=81)
ap.add_argument("--max-node", type=int, default=127)
ap.add_argument("--no-reset", action="store_true", help="skip NMT reset-communication")
a = ap.parse_args()

EXPECT = {}
for part in a.expect.split(";"):
    if ":" in part:
        ch, nodes = part.split(":")
        EXPECT[int(ch) - 1] = [int(x) for x in nodes.split(",") if x.strip()]
RATIOS = {}
for part in a.ratios.split(","):
    if ":" in part:
        n, r = part.split(":")
        RATIOS[int(n)] = int(r)

STAMP = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
REPORT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "can_master_report_%s.txt" % STAMP)
_lines = []


def log(s=""):
    print(s)
    _lines.append(s)


def save_report():
    try:
        with open(REPORT, "w", encoding="utf-8") as f:
            f.write("\n".join(_lines) + "\n")
        print("\nreport saved: %s" % REPORT)
    except Exception as e:
        print("could not save report: %s" % e)


STATE = {0x00: "boot-up", 0x04: "stopped", 0x05: "operational", 0x7F: "pre-op"}
BITRATES = [1000000, 500000, 250000, 125000, 800000]
CHN = {0: "CAN1", 1: "CAN2"}
ALARMS = {3: "over-speed", 4: "overload", 5: "pos. deviation overflow", 6: "following error",
          7: "e-gear setting", 8: "U-phase current", 9: "V-phase current", 12: "over-current",
          13: "over-voltage >55V", 14: "under-voltage <40V", 15: "over-voltage >80V",
          18: "over-temperature", 49: "motor encoder", 50: "output encoder", 54: "encoder config",
          66: "CAN comm", 67: "heartbeat timeout", 68: "SYNC too early", 69: "SYNC timeout",
          132: "IP step too large"}
t0 = time.time()

# ------------------------------------------------------------------ open adapter
BLOCKERS = ("usb_can_tool", "usbcan test", "ftcantool", "canpro", "cantest", "ecantools")


def find_blockers():
    if os.name != "nt":
        return []
    try:
        out = subprocess.check_output(["tasklist", "/FO", "CSV", "/NH"], text=True, errors="ignore")
    except Exception:
        return []
    found = []
    for line in out.splitlines():
        parts = [p.strip('"') for p in line.split('","')]
        if len(parts) < 2:
            continue
        name, pid = parts[0], parts[1]
        low = name.lower()
        if any(b in low for b in BLOCKERS) or (low.startswith("python") and pid != str(os.getpid())):
            found.append((name, pid))
    return found


def open_adapter():
    orig = usb.core.find
    try:
        import libusb_package
        usb.core.find = functools.partial(orig, backend=libusb_package.get_libusb1_backend())
    except Exception:
        pass
    try:
        return canalystii.CanalystDevice(bitrate=1000000)
    finally:
        usb.core.find = orig


dev = None
for attempt in range(3):
    try:
        dev = open_adapter()
        break
    except ValueError as e:
        log("!! CANalyst-II not found (%s). Plug it in / install driver." % e)
        save_report()
        sys.exit(1)
    except usb.core.USBError as e:
        log("!! cannot open CANalyst-II: %s" % e)
        blk = find_blockers()
        if blk:
            log("   programs that may hold the adapter: %s" % ", ".join("%s (PID %s)" % b for b in blk))
            try:
                ans = input("   close them now? [y/N] ").strip().lower()
            except EOFError:
                ans = ""
            if ans in ("y", "yes"):
                failed = [n for n, p in blk if subprocess.call(
                    ["taskkill", "/PID", p, "/F"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) != 0]
                if failed:
                    log("   !! could not close %s (runs as Administrator?). Close it via Task Manager," % ", ".join(failed))
                    log("      or run this from an Administrator PowerShell, then run again.")
                    save_report()
                    sys.exit(1)
                log("   closed. Retrying in 3 s ...")
                time.sleep(3)
                continue
        if os.name != "nt":
            log("   -> Linux/WSL: is the adapter attached (usbipd attach --wsl --busid X-Y) and is the udev")
            log("      rule installed (setup_wsl.sh)? Is ferro real.launch / can_bridge still running?")
        log("   -> close USB-CAN Tool / GUI / other scripts, unplug + replug the CANalyst, run again.")
        save_report()
        sys.exit(1)
if dev is None:
    log("!! could not open the adapter - unplug + replug it and run again.")
    save_report()
    sys.exit(1)


# ------------------------------------------------------------------ helpers
def mk(cid, data, dlc=None, send_type=0, time_flag=0):
    data = list(data)
    m = protocol.Message(can_id=cid, remote=False, extended=False,
                         data_len=len(data) if dlc is None else dlc, data=tuple((data + [0] * 8)[:8]))
    m.send_type, m.time_flag = send_type, time_flag
    return m


def listen(seconds, chans=(0, 1)):
    got = {0: [], 1: []}
    end = time.time() + seconds
    while time.time() < end:
        for ch in chans:
            for m in dev.receive(ch):
                if not m.remote:
                    got[ch].append((time.time() - t0, m.can_id, bytes(m.data[:min(m.data_len, 8)])))
        time.sleep(0.003)
    return got


def counters(ch):
    try:
        s = dev.get_can_status(ch)
        return s.reg_te_counter & 0xFF, s.reg_re_counter & 0xFF
    except Exception:
        return None, None


def drain(ch):
    listen(0.05, (ch,))


def sdo(ch, n, idx=0x1000, sub=0, wait=0.4, **kw):
    drain(ch)
    dev.send(ch, mk(0x600 + n, [0x40, idx & 0xFF, idx >> 8, sub, 0, 0, 0, 0], **kw))
    for f in listen(wait, (ch,))[ch]:
        if f[1] == 0x580 + n and f[2][1:3] == bytes([idx & 0xFF, idx >> 8]):
            return f[2]
    return None


def ds402(sw):
    for mask, val, name in [(0x4F, 0x00, "not ready"), (0x4F, 0x40, "switch on disabled"),
                            (0x6F, 0x21, "ready to switch on"), (0x6F, 0x23, "switched on"),
                            (0x6F, 0x27, "OPERATION ENABLED"), (0x6F, 0x07, "quick stop"),
                            (0x4F, 0x0F, "fault reaction"), (0x4F, 0x08, "FAULT")]:
        if sw & mask == val:
            return name
    return "FAULT" if sw & 0x08 else "?"


def fault_text(v):
    if v == 0:
        return "none"
    low = v & 0xFF
    return "0x%04X A.%02d %s" % (v, low, ALARMS.get(low, ""))


VARIANTS = [("default", {}), ("time_flag 1", {"time_flag": 1}),
            ("single-shot", {"send_type": 1}), ("DLC 4", {"dlc": 4})]
NMT_STEPS = [("after NMT start", 0x01), ("after NMT pre-op", 0x80), ("after NMT reset", 0x82)]
DETAILS = [(0x1000, 0, "device type", "u32"), (0x1017, 0, "heartbeat time [ms]", "u16"),
           (0x1018, 1, "vendor ID", "u32"), (0x1018, 2, "product code", "u32"),
           (0x1018, 3, "revision", "u32"), (0x1018, 4, "serial number", "u32"),
           (0x603F, 0, "error code", "u16"), (0x6041, 0, "statusword", "u16"),
           (0x6061, 0, "mode of operation", "i8"), (0x6064, 0, "position actual [cnt]", "i32"),
           (0x6069, 0, "velocity [0.1 rpm motor]", "i32"), (0x6077, 0, "torque [0.1 %]", "i16"),
           (0x6072, 0, "max torque [0.1 %]", "u16"), (0x607F, 0, "max profile velocity", "u32"),
           (0x6081, 0, "profile velocity", "u32"), (0x6083, 0, "profile acceleration", "u32"),
           (0x6084, 0, "profile deceleration", "u32")]
SIZE = {"u8": 1, "i8": 1, "u16": 2, "i16": 2, "u32": 4, "i32": 4}

# ================================================================== start
log("=" * 78)
log(" MASTER CAN DOCTOR  -  Ferro 14R-12P-CAN  -  %s" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
log(" expected: " + "   ".join("%s = motors %s" % (CHN[c], EXPECT[c]) for c in sorted(EXPECT)))
log("=" * 78)

# ------------------------------------------------------------------ 1. bit-rate per channel
log("\n[1] bit-rate per channel")
BR = {}
traffic = {}
for ch in (0, 1):
    for br in BITRATES:
        try:
            dev.stop(ch)
        except Exception:
            pass
        dev.init(ch, br)
        drain(ch)
        g = listen(1.6, (ch,))[ch]
        log("    %s @ %7d bit/s : %3d frames" % (CHN[ch], br, len(g)))
        if g:
            BR[ch], traffic[ch] = br, g
            break
    if ch not in BR:
        BR[ch], traffic[ch] = None, []
        try:
            dev.stop(ch)
            dev.init(ch, 1000000)
        except Exception:
            pass
        log("    %s : SILENT at every bit-rate" % CHN[ch])

# ------------------------------------------------------------------ 2. wiring between channels
log("\n[2] wiring check between channels")
same = {f[1] for f in traffic[0]} & {f[1] for f in traffic[1]}
if traffic[0] and traffic[1] and len(same) >= max(1, min(len({f[1] for f in traffic[0]}),
                                                         len({f[1] for f in traffic[1]}))):
    WIRED = True
    log("    !! CAN1 and CAN2 see the SAME frames %s -> the channels are wired together." %
        ", ".join("0x%03X" % i for i in sorted(same)))
    log("       The arm uses ONE bus (CAN1); CAN2 should be silent / unconnected. Check the wiring.")
else:
    WIRED = False
    log("    OK: CAN1 and CAN2 are separate buses")

results = {}          # node -> dict
chan_info = {}

# ------------------------------------------------------------------ per channel
for ch in (0, 1):
    exp = EXPECT.get(ch, [])
    log("\n" + "#" * 78)
    log("# %s   (expected motors %s)" % (CHN[ch], exp or "-"))
    log("#" * 78)
    info = {"br": BR[ch], "hb": {}, "boot": [], "sdo": [], "acked": None, "tec": None}
    chan_info[ch] = info
    if BR[ch] is None:
        log("    channel silent - nothing to test.")
        for n in exp:
            results[n] = {"ch": ch, "found": False}
        continue

    # -- heartbeats (longer listen to judge period / missed beats)
    for _ in range(3):                         # flush frames buffered while the other channel was tested
        drain(ch)
    g = listen(3.0, (ch,))[ch]                 # one continuous window -> honest period / gaps
    for (ts, cid, d) in g:
        if 0x701 <= cid <= 0x77F and d:
            info["hb"].setdefault(cid - 0x700, []).append((ts, d[0]))
    log("\n  [a] heartbeats")
    for n, lst in sorted(info["hb"].items()):
        ts = [x[0] for x in lst]
        per = (ts[-1] - ts[0]) / (len(ts) - 1) * 1000 if len(ts) > 1 else 0
        gaps = [ (ts[i + 1] - ts[i]) * 1000 for i in range(len(ts) - 1)]
        worst = max(gaps) if gaps else 0
        miss = sum(1 for gp in gaps if per and gp > 1.8 * per)
        log("      node %-3d %-8s period %4.0f ms, worst gap %4.0f ms, missed %d" % (
            n, STATE.get(lst[-1][1], hex(lst[-1][1])), per, worst, miss))
    if not info["hb"]:
        log("      none")
    other = sorted({f[1] for f in g if not (0x701 <= f[1] <= 0x77F)})
    if other:
        log("      other IDs: %s" % ", ".join("0x%03X" % i for i in other))

    # -- NMT reset boot-ups
    if not a.no_reset:
        drain(ch)
        dev.send(ch, mk(0x000, [0x82, 0x00]))
        gr = listen(2.5, (ch,))[ch]
        info["boot"] = sorted({f[1] - 0x700 for f in gr if 0x701 <= f[1] <= 0x77F and f[2][:1] == b"\x00"})
        log("\n  [b] NMT reset-communication -> boot-up from %s" % (info["boot"] or "nobody"))

    # -- SDO sweep
    found = []
    drain(ch)
    for n in range(1, a.max_node + 1):
        dev.send(ch, mk(0x600 + n, [0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0]))
        if n % 3 == 0:
            found += [f[1] - 0x580 for f in listen(0.02, (ch,))[ch] if 0x581 <= f[1] <= 0x5FF]
    found += [f[1] - 0x580 for f in listen(0.5, (ch,))[ch] if 0x581 <= f[1] <= 0x5FF]
    info["sdo"] = sorted(set(found))
    log("  [c] SDO sweep 1..%d -> answered by %s" % (a.max_node, info["sdo"] or "nobody"))

    nodes = sorted(set(info["hb"]) | set(info["boot"]) | set(info["sdo"]) | set(exp))
    log("\n  [d] expected vs found")
    for n in nodes:
        seen = n in info["hb"] or n in info["boot"] or n in info["sdo"]
        tag = "OK" if (n in exp and seen) else ("MISSING" if n in exp else "UNEXPECTED")
        log("      node %-3d %-10s heartbeat %-3s boot-up %-3s sdo %s" % (
            n, tag, "yes" if n in info["hb"] else "no", "yes" if n in info["boot"] else ("-" if a.no_reset else "no"),
            "yes" if n in info["sdo"] else "no"))

    # -- per motor communication
    log("\n  [e] communication per motor")
    for n in nodes:
        r = {"ch": ch, "found": n in info["hb"] or n in info["boot"] or n in info["sdo"],
             "expected": n in exp, "hb": n in info["hb"], "boot": n in info["boot"], "best": None}
        results[n] = r
        if not r["found"]:
            log("      node %d: not on the bus" % n)
            continue
        if sdo(ch, n):
            r["best"] = ("default", {}, None)
            log("      node %d: OK with default settings" % n)
            continue
        log("      node %d: default FAILED - iterating variants ..." % n)
        for nmt_name, nmt in [("as is", None)] + NMT_STEPS:
            if nmt is not None:
                dev.send(ch, mk(0x000, [nmt, n]))
                time.sleep(1.5 if nmt == 0x82 else 0.3)
            for vname, kw in VARIANTS:
                ok = sdo(ch, n, **kw)
                log("        %-4s %-18s %s" % ("OK" if ok else "--", nmt_name, vname))
                if ok and not r["best"]:
                    r["best"] = (vname, kw, nmt_name)
            if r["best"]:
                break
    dev.send(ch, mk(0x000, [0x80, 0x00]))              # leave all in pre-operational

    # -- ACK test
    tec_b = counters(ch)
    acks = []
    probe = (sorted(info["hb"]) or nodes or [1])[0]
    for _ in range(3):
        dev.send(ch, mk(0x600 + probe, [0x40, 0x41, 0x60, 0x00, 0, 0, 0, 0]))
        try:
            acks.append(dev.flush_tx_buffer(ch, 0.3))
        except Exception:
            acks.append(None)
        time.sleep(0.1)
    tec_a = counters(ch)
    info["tec"] = (tec_b[0], tec_a[0])
    info["rec"] = tec_a[1]
    info["acked"] = not ((tec_a[0] or 0) > (tec_b[0] or 0) or any(x is False for x in acks))
    log("\n  [f] ACK test: TEC %s -> %s, REC %s, TX buffer emptied %s  => frames %s" % (
        tec_b[0], tec_a[0], tec_a[1], ",".join({True: "y", False: "N", None: "?"}[x] for x in acks),
        "ACKed" if info["acked"] else "NOT ACKed"))

    # -- details
    log("\n  [g] motor details")
    for n in nodes:
        r = results[n]
        if not r.get("best"):
            continue
        kw = r["best"][1]
        ratio = RATIOS.get(n, a.default_ratio)
        cpd = 131072 * ratio / 360.0
        log("      ---- node %d  (ratio %d%s) ----" % (n, ratio, "" if n in RATIOS else ", default - set with --ratios"))
        for idx, sub, name, typ in DETAILS:
            resp = sdo(ch, n, idx, sub, **kw)
            if not resp:
                log("        %04X:%02X %-26s no answer" % (idx, sub, name))
                continue
            if resp[0] == 0x80:
                log("        %04X:%02X %-26s not supported (abort 0x%08X)" % (
                    idx, sub, name, int.from_bytes(resp[4:8], "little")))
                continue
            v = int.from_bytes(resp[4:4 + SIZE[typ]], "little", signed=typ.startswith("i"))
            r[idx] = v
            extra = ""
            if idx == 0x6041:
                extra = " -> %s" % ds402(v)
            elif idx == 0x603F:
                extra = " -> %s" % fault_text(v)
            elif idx == 0x6064:
                extra = " -> %.3f deg" % (v / cpd)
            elif idx == 0x6069:
                extra = " -> %.3f deg/s output" % (v / 10.0 * 6.0 / ratio)
            elif idx == 0x6077:
                extra = " -> %.1f %%" % (v / 10.0)
            log("        %04X:%02X %-26s %d (0x%X)%s" % (idx, sub, name, v, v & 0xFFFFFFFF, extra))
        r["deg"] = r.get(0x6064, 0) / cpd if 0x6064 in r else None

# ------------------------------------------------------------------ close
for ch in (0, 1):
    try:
        dev.stop(ch)
    except Exception:
        pass
try:
    usb.util.dispose_resources(dev._dev)
except Exception:
    pass

# ================================================================== summary
log("\n" + "=" * 78)
log(" SUMMARY")
log("=" * 78)
for ch in (0, 1):
    i = chan_info.get(ch, {})
    log(" %s: %s, frames %s" % (CHN[ch], ("%d bit/s" % i["br"]) if i.get("br") else "SILENT",
                                 ("ACKed" if i.get("acked") else "NOT ACKed") if i.get("br") else "-"))
log(" channels wired together: %s" % ("YES (problem!)" if WIRED else "no (correct)"))
log("")
log(" %-5s %-5s %-9s %-4s %-5s %-4s %-20s %-22s %-5s %10s" % (
    "node", "ch", "expected", "HB", "boot", "SDO", "state", "fault", "mode", "pos [deg]"))
log(" " + "-" * 96)
problems = []
for n in sorted(results):
    r = results[n]
    sw = r.get(0x6041)
    flt = r.get(0x603F)
    st = ds402(sw) if sw is not None else "-"
    log(" %-5d %-5s %-9s %-4s %-5s %-4s %-20s %-22s %-5s %10s" % (
        n, CHN[r["ch"]], "yes" if r.get("expected") else "NO",
        "yes" if r.get("hb") else "no", "yes" if r.get("boot") else ("-" if a.no_reset else "no"),
        "yes" if r.get("best") else "no", st, fault_text(flt) if flt is not None else "-",
        r.get(0x6061, "-"), ("%.2f" % r["deg"]) if r.get("deg") is not None else "-"))
    if r.get("expected") and not r.get("found"):
        problems.append("node %d: MISSING on %s (no heartbeat, no answer) - power / cable / node ID" % (n, CHN[r["ch"]]))
    elif r.get("found") and not r.get("best"):
        ack = chan_info[r["ch"]].get("acked")
        problems.append("node %d: talks but does NOT answer SDO - %s" % (
            n, "frames ACKed -> motor firmware/config issue" if ack else "frames NOT ACKed -> motor CAN receive hardware / wiring"))
    elif r.get("best") and r["best"][0] != "default":
        problems.append("node %d: only works with '%s' (%s) - tell Claude" % (n, r["best"][0], r["best"][2]))
    if flt:
        problems.append("node %d: active fault %s" % (n, fault_text(flt)))
    if sw is not None and ds402(sw) in ("FAULT", "fault reaction"):
        problems.append("node %d: drive in FAULT state" % n)
    if not r.get("expected") and r.get("found"):
        problems.append("node %d: found on %s but not expected there (node ID / wiring?)" % (n, CHN[r["ch"]]))
    hbinfo = chan_info.get(r["ch"], {}).get("hb", {}).get(n)
    if hbinfo and len(hbinfo) > 2:
        ts = [x[0] for x in hbinfo]
        per = (ts[-1] - ts[0]) / (len(ts) - 1)
        if any((ts[k + 1] - ts[k]) > 1.8 * per for k in range(len(ts) - 1)):
            problems.append("node %d: missed heartbeats -> intermittent contact? check connectors" % n)
dup = [n for n in results if n in chan_info.get(0, {}).get("hb", {}) and n in chan_info.get(1, {}).get("hb", {})]
for n in dup:
    problems.append("node %d appears on BOTH channels" % n)

log("")
if problems:
    log(" PROBLEMS")
    for p in problems:
        log("   - " + p)
else:
    log(" NO PROBLEMS FOUND - all expected motors communicate with default settings.")
log("")
log(" APP SETTINGS")
for ch in (0, 1):
    ok = [n for n in sorted(results) if results[n]["ch"] == ch and results[n].get("best")]
    if ok:
        log("   %s: Adapter canalyst-usb, Port %s, Bit-rate %d  -> motors %s" % (
            CHN[ch], CHN[ch], chan_info[ch]["br"], ok))
log("   (the app opens one channel at a time - run it once per channel, or ask Claude for dual-channel)")
save_report()
