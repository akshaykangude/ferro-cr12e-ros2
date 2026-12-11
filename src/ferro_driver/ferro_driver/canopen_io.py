"""
canopen_io - CANopen CiA-402 SDO engine for the Ferro 14R-12P-CAN joint drives.

This is the SAME engine that was bench-tested with the earlier jog / control-panel bench tools
on the real arm (CANalyst-II, CAN1 = nodes 1-3, CAN2 = nodes 4-6, 1 Mbit/s), packaged for ROS 2:
  CanalystTransport  CANalyst-II via canalystii + pyusb (both channels)
  SimTransport       simulated drives (no hardware), same protocol
  Bus / Sdo          frame reader thread + expedited SDO client (per node lock, retries)
"""
import functools
import os
import queue
import struct
import threading
import time
from collections import deque

ENC = 131072
CHN = {0: "CAN1", 1: "CAN2"}
ALARMS = {3: "over-speed", 4: "overload", 5: "pos. deviation", 6: "following error", 12: "over-current",
          13: "over-voltage", 14: "under-voltage", 15: "over-voltage", 18: "over-temperature",
          49: "motor encoder", 50: "output encoder", 66: "CAN comm", 67: "heartbeat timeout",
          68: "SYNC too early", 69: "SYNC timeout", 132: "IP step"}


# ---------------------------------------------------------------- simulated drive
class SimDrive:
    def __init__(self, bus, node_id):
        self.bus, self.id = bus, node_id
        self.pos = float(12345 * node_id)
        self.vel = 0.0              # counts/s
        self.cw = 0
        self.state = "SOD"          # switch on disabled
        self.fault = False
        self.od = {
            (0x1000, 0): ("u32", 0x00020192), (0x1001, 0): ("u8", 0),
            (0x1008, 0): ("str", b"APOLLO DRIVE"), (0x1009, 0): ("str", b"HW1.05"),
            (0x100A, 0): ("str", b"SW1.050"), (0x1017, 0): ("u16", 1000),
            (0x1018, 1): ("u32", 0x190), (0x1018, 2): ("u32", 0x1000),
            (0x1018, 3): ("u32", 0x10501), (0x1018, 4): ("u32", 1000 + node_id),
            (0x603F, 0): ("u16", 0), (0x6060, 0): ("i8", 7), (0x607A, 0): ("i32", 0),
            (0x607F, 0): ("u32", 30000), (0x6081, 0): ("u32", 1000), (0x6082, 0): ("u32", 0),
            (0x6083, 0): ("u32", 100000), (0x6084, 0): ("u32", 100000),
            (0x6085, 0): ("u32", 200000), (0x6086, 0): ("i16", 0), (0x605A, 0): ("i16", 2),
            (0x605B, 0): ("i16", 0), (0x6098, 0): ("i8", 35), (0x6502, 0): ("u32", 0x6D),
            (0x6072, 0): ("u16", 3000), (0x607C, 0): ("i32", 0), (0x607E, 0): ("u8", 0),
            (0x2009, 0): ("u16", 81), (0x2000, 0): ("u16", 0), (0x2706, 0): ("u16", 5),
            (0x2707, 0): ("u16", node_id),
        }
        self.target = None
        self.sp_ack = False
        self.reached = True
        self.lock = threading.Lock()

    # --- statusword ---
    def sw(self):
        base = {"NRTSO": 0x00, "SOD": 0x40, "RTSO": 0x21, "SO": 0x23, "OE": 0x27,
                "QSA": 0x07, "FAULT": 0x08}[self.state]
        sw = base | 0x10 | 0x200          # voltage, remote
        if self.state not in ("QSA",):
            sw |= 0x20                     # quick stop not active
        if self.reached:
            sw |= 0x400
        if self.sp_ack:
            sw |= 0x1000
        return sw

    def get(self, idx, sub):
        if (idx, sub) == (0x6041, 0): return ("u16", self.sw())
        if (idx, sub) == (0x6040, 0): return ("u16", self.cw)
        if (idx, sub) in ((0x6064, 0), (0x6063, 0)): return ("i32", int(self.pos))
        if (idx, sub) == (0x606C, 0): return ("i32", int(self.vel / ENC * 600))
        if (idx, sub) == (0x6069, 0): return ("i32", int(self.vel / ENC * 600))
        if (idx, sub) == (0x6077, 0): return ("i16", 35 if self.state == "OE" else 0)
        if (idx, sub) == (0x6061, 0): return self.od[(0x6060, 0)]
        return self.od.get((idx, sub))

    def controlword(self, cw):
        old, self.cw = self.cw, cw
        c = cw & 0x8F
        if self.state == "FAULT":
            if cw & 0x80 and not old & 0x80:
                self.state, self.fault = "SOD", False
                self.od[(0x603F, 0)] = ("u16", 0)
            return
        if c & 0x02 == 0:                              # disable voltage
            self.state = "SOD"
        elif c & 0x04 == 0:                            # quick stop
            if self.state == "OE":
                self.state = "QSA"
                self.target = None
            else:
                self.state = "SOD"
        elif c & 0x0F == 0x06:
            self.state = "RTSO"
        elif c & 0x0F == 0x07 and self.state in ("RTSO", "OE"):
            self.state = "SO"
        elif c & 0x0F == 0x0F and self.state in ("SO", "RTSO"):
            self.state = "OE"
        if self.state != "OE":
            self.vel, self.target, self.reached = 0.0, None, True
        if self.state == "OE" and self.od[(0x6060, 0)][1] == 1:
            if cw & 0x10 and not old & 0x10:
                t = self.od[(0x607A, 0)][1]
                self.target = (self.pos + t) if cw & 0x40 else float(t)
                self.sp_ack, self.reached = True, False
            if not cw & 0x10:
                self.sp_ack = False

    def on_sdo(self, d):
        cs, idx, sub = d[0], d[1] | (d[2] << 8), d[3]
        with self.lock:
            if cs == 0x40:
                e = self.get(idx, sub)
                if e is None:
                    return self.abort(idx, sub, 0x06020000)
                typ, v = e
                if typ == "str":
                    self.seg_src = v
                    return self.tx(bytes([0x41, d[1], d[2], sub]) + struct.pack("<I", len(v)))
                n = {"u8": 1, "i8": 1, "u16": 2, "i16": 2, "u32": 4, "i32": 4}[typ]
                cmd = {1: 0x4F, 2: 0x4B, 4: 0x43}[n]
                raw = int(v).to_bytes(n, "little", signed=typ[0] == "i")
                return self.tx(bytes([cmd, d[1], d[2], sub]) + raw + b"\0" * (4 - n))
            if cs in (0x2F, 0x2B, 0x23):
                n = {0x2F: 1, 0x2B: 2, 0x23: 4}[cs]
                if idx == 0x6040:
                    self.controlword(struct.unpack_from("<H", d, 4)[0])
                else:
                    cur = self.od.get((idx, sub))
                    if cur is None:
                        return self.abort(idx, sub, 0x06020000)
                    v = int.from_bytes(d[4:4 + n], "little", signed=cur[0][0] == "i")
                    self.od[(idx, sub)] = (cur[0], v)
                return self.tx(bytes([0x60, d[1], d[2], sub, 0, 0, 0, 0]))
            if cs & 0xE0 == 0x60:                       # upload segment for strings
                v = getattr(self, "seg_src", b"")
                seg, self.seg_src = v[:7], v[7:]
                n = len(seg)
                return self.tx(bytes([((7 - n) << 1) | (0x01 if not self.seg_src else 0) | (cs & 0x10)]) + seg + b"\0" * (7 - n))
            return self.abort(idx, sub, 0x05040001)

    def abort(self, idx, sub, code):
        self.tx(bytes([0x80, idx & 0xFF, idx >> 8, sub]) + struct.pack("<I", code))

    def tx(self, data):
        raise NotImplementedError

    def step(self, dt):
        with self.lock:
            if self.state != "OE" or self.target is None:
                self.vel = 0.0
                return
            # 0.1 rpm motor -> counts/s
            vmax = self.od[(0x6081, 0)][1] / 600.0 * ENC
            vmax = min(vmax, self.od[(0x607F, 0)][1] / 600.0 * ENC)
            acc = self.od[(0x6083, 0)][1] / 600.0 * ENC
            err = self.target - self.pos
            stop_d = self.vel * self.vel / (2 * acc) if acc else 0
            want = vmax if abs(err) > stop_d else 0.0
            sgn = 1 if err > 0 else -1
            v = abs(self.vel)
            v = min(want, v + acc * dt) if want > v else max(want, v - acc * dt)
            self.vel = sgn * v
            if abs(err) <= max(abs(self.vel) * dt, 20):
                self.pos, self.vel, self.reached = self.target, 0.0, True
                self.target = None
            else:
                self.pos += self.vel * dt


class SimTransport:
    """Simulated CiA-402 drives. layout = {(channel, node): start_counts}."""

    def __init__(self, layout):
        rx = {0: deque(), 1: deque()}

        class Drive(SimDrive):
            def tx(self, data):
                rx[self.ch].append((0x580 + self.id, bytes(data)))

            def controlword(self, cw):
                super().controlword(cw)
                if cw & 0x100 and self.state == "OE":          # halt
                    self.target, self.reached, self.vel = None, True, 0.0

            def get(self, idx, sub):
                if (idx, sub) == (0x6078, 0):                 # current, 0.1 % rated
                    return ("i16", int((80 if self.state == "OE" else 0) + abs(self.vel) / ENC * 60))
                if (idx, sub) == (0x6079, 0):                 # DC link, mV
                    return ("u32", 48200 - (300 if self.state == "OE" else 0))
                return super().get(idx, sub)

        self.rx = rx
        self.drives = {}
        for (ch, n), start in layout.items():
            d = Drive(None, n)
            d.ch = ch
            d.pos = float(start)
            d.od[(0x6060, 0)] = ("i8", 1)
            d.od[(0x6081, 0)] = ("u32", 1000)
            d.od[(0x6083, 0)] = ("u32", 100000)
            d.od[(0x607D, 1)] = ("i32", -2 ** 31)              # software position limit min / max
            d.od[(0x607D, 2)] = ("i32", 2 ** 31 - 1)
            self.drives[(ch, n)] = d
        self.lock = threading.Lock()
        self.run = True
        threading.Thread(target=self._phys, daemon=True).start()

    def _phys(self):
        last, hb = time.monotonic(), 0       # monotonic: a wall-clock step (WSL time sync) must not move the sim joints
        while self.run:
            time.sleep(0.002)
            now = time.monotonic()
            for d in self.drives.values():
                d.step(min(max(now - last, 0.0), 0.05))
            last = now
            if now - hb > 0.3:
                hb = now
                for (ch, n) in self.drives:
                    self.rx[ch].append((0x700 + n, b"\x7f"))

    def send(self, ch, cid, data):
        data = bytes(data) + b"\0" * (8 - len(data))
        if cid == 0 and data[0] == 0x82:
            for (c, n) in self.drives:
                if c == ch and data[1] in (0, n):
                    self.rx[ch].append((0x700 + n, b"\x00"))
            return
        d = self.drives.get((ch, cid - 0x600))
        if d:
            time.sleep(0.0003)                                  # ~ wire + drive latency
            d.on_sdo(data)

    def receive(self, ch):
        out = []
        while self.rx[ch]:
            out.append(self.rx[ch].popleft())
        return out

    def close(self):
        self.run = False


# ---------------------------------------------------------------- CANalyst-II
class CanalystTransport:
    """CANalyst-II via canalystii (WinUSB). Both channels."""

    def __init__(self, bitrates):
        import canalystii
        from canalystii import protocol
        import usb.core

        def quiet_del(self):
            try:
                self._dev.reset()
            except Exception:
                pass
        canalystii.CanalystDevice.__del__ = quiet_del
        self.protocol = protocol
        orig = usb.core.find
        try:
            import libusb_package
            usb.core.find = functools.partial(orig, backend=libusb_package.get_libusb1_backend())
        except Exception:
            pass
        try:
            self.dev = canalystii.CanalystDevice()
        finally:
            usb.core.find = orig
        for ch, br in bitrates.items():
            self.dev.init(ch, br)
        self.lock = threading.Lock()

    def send(self, ch, cid, data):
        data = bytes(data)
        m = self.protocol.Message(can_id=cid, remote=False, extended=False, data_len=len(data),
                                  data=tuple(data + b"\0" * (8 - len(data))))
        with self.lock:
            self.dev.send(ch, m)

    def receive(self, ch):
        with self.lock:
            return [(m.can_id, bytes(m.data[:min(m.data_len, 8)])) for m in self.dev.receive(ch) if not m.remote]

    def close(self):
        import usb.util
        for ch in (0, 1):
            try:
                self.dev.stop(ch)
            except Exception:
                pass
        try:
            usb.util.dispose_resources(self.dev._dev)
        except Exception:
            pass


# ---------------------------------------------------------------- bus + SDO
class SdoError(Exception):
    pass


SIZES = {"u8": 1, "i8": 1, "u16": 2, "i16": 2, "u32": 4, "i32": 4}
WCS = {1: 0x2F, 2: 0x2B, 4: 0x23}


class Bus:
    def __init__(self, transport):
        self.t = transport
        self.q = {}
        self.locks = {}
        self.hb = {}            # (ch,node) -> (state, time)
        self.boot = set()
        self.emcy = []
        self.meta = threading.Lock()
        self.run = True
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        while self.run:
            got = False
            for ch in (0, 1):
                try:
                    frames = self.t.receive(ch)
                except Exception:
                    frames = []
                for cid, data in frames:
                    got = True
                    if 0x581 <= cid <= 0x5FF:
                        self.queue(ch, cid - 0x580).put(data)
                    elif 0x701 <= cid <= 0x77F and data:
                        self.hb[(ch, cid - 0x700)] = (data[0], time.time())
                        if data[0] == 0:
                            self.boot.add((ch, cid - 0x700))
                    elif 0x081 <= cid <= 0x0FF and len(data) >= 2:
                        code = data[0] | data[1] << 8
                        if code:
                            self.emcy.append((ch, cid - 0x80, code, time.time()))
            if not got:
                time.sleep(0.001)

    def queue(self, ch, n):
        with self.meta:
            return self.q.setdefault((ch, n), queue.Queue())

    def lock(self, ch, n):
        with self.meta:
            return self.locks.setdefault((ch, n), threading.RLock())

    def send(self, ch, cid, data):
        self.t.send(ch, cid, data)

    def close(self):
        self.run = False
        time.sleep(0.05)
        self.t.close()


class Sdo:
    def __init__(self, bus, ch, node, timeout=0.25, retries=1):
        self.b, self.ch, self.n, self.timeout, self.retries = bus, ch, node, timeout, retries

    def _xfer(self, req):
        with self.b.lock(self.ch, self.n):
            q = self.b.queue(self.ch, self.n)
            for _ in range(self.retries + 1):
                while not q.empty():
                    q.get_nowait()
                self.b.send(self.ch, 0x600 + self.n, req)
                end = time.time() + self.timeout
                while time.time() < end:
                    try:
                        r = q.get(timeout=max(0.001, end - time.time()))
                    except queue.Empty:
                        break
                    if r[1:4] != req[1:4]:
                        continue
                    if r[0] == 0x80:
                        raise SdoError("abort 0x%08X on %04X" % (struct.unpack_from("<I", r, 4)[0],
                                                                 req[1] | req[2] << 8))
                    return r
            raise SdoError("%s node %d: no reply" % (CHN[self.ch], self.n))

    def read(self, idx, sub=0, typ="i32"):
        r = self._xfer(bytes([0x40, idx & 0xFF, idx >> 8, sub, 0, 0, 0, 0]))
        n = SIZES[typ]
        return int.from_bytes(r[4:4 + n], "little", signed=typ[0] == "i")

    def try_read(self, idx, sub=0, typ="i32"):
        try:
            return self.read(idx, sub, typ)
        except SdoError:
            return None

    def write(self, idx, sub, typ, val):
        n = SIZES[typ]
        data = int(val).to_bytes(n, "little", signed=typ[0] == "i") if typ[0] == "i" else \
            (int(val) & ((1 << 8 * n) - 1)).to_bytes(n, "little")
        r = self._xfer(bytes([WCS[n], idx & 0xFF, idx >> 8, sub]) + data + b"\0" * (4 - n))
        if r[0] != 0x60:
            raise SdoError("bad write reply %s" % r.hex())


def ds402(sw):
    if sw is None:
        return "-"
    for mask, val, name in [(0x4F, 0x00, "not ready"), (0x4F, 0x40, "disabled"),
                            (0x6F, 0x21, "ready"), (0x6F, 0x23, "switched on"),
                            (0x6F, 0x27, "ENABLED"), (0x6F, 0x07, "quick stop"),
                            (0x4F, 0x0F, "fault reaction"), (0x4F, 0x08, "FAULT")]:
        if sw & mask == val:
            return name
    return "FAULT" if sw & 0x08 else "?"


def fault_text(v):
    if v is None:
        return "-"
    if v == 0:
        return "none"
    return "A.%02d %s (0x%04X)" % (v & 0xFF, ALARMS.get(v & 0xFF, ""), v)


