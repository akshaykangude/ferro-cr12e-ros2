"""
ferro_web.server - HTTP server (Python standard library only, nothing to install on the NUC).

  GET  /                      web page (static files from share/ferro_web/web)
  GET  /api/info              name, version, whether control is allowed
  POST /api/login             {"pin": "...", "role": "viewer|operator"} -> {"token", "role"}
  GET  /api/stream?token=..   Server-Sent Events, live state at `rate` Hz
  GET  /api/state             one state sample
  GET  /api/errors?hours=24   error frequency + event log
  GET  /api/programs          list ;  GET /api/program?name=X  -> program
  operator only (header X-Token, and must own control):
  POST /api/take_control
  POST /api/cmd/<enable|disable|fault_reset|stop|estop>
  POST /api/jog               {"joint":0..5, "dir":+1|-1, "step":deg, "speed":0..1}
  POST /api/home | /api/zero  {"speed"}
  POST /api/jog_tcp           {"axis":"x|y|z|rx|ry|rz", "dir":+1|-1, "step":mm|deg, "frame":"base|tool", "linear", "speed"}
  POST /api/goto_pose         {"xyz_mm":[x,y,z], "rpy_deg":[r,p,y], "linear", "speed"}   (base frame)
  GET  /api/model             mesh list (number, colour) ; GET /api/mesh/<n>  STL bytes (3D view)
  POST /api/program/select    {"name"}  program the NUC runs (also from ROS)
  POST /api/goto              {"joints_deg":[...], "speed", "planner":"ptp|free"}
  POST /api/teach             -> {"joints_deg":[...]} current pose (nothing moves)
  POST /api/program/save      program json ;  POST /api/program/delete {"name"}
  POST /api/program/run       {"name", "loops", "start", "single"}
  POST /api/program/stop
  collision detection (collguard.py):
  GET  /api/coll?name=X        reference info, limits, live deviation, events      (any login)
  GET  /api/coll/curve?name=X&j=0   reference + allowed band + live torque of one joint
  POST /api/coll/reset         acknowledge a collision stop - the step continues   (any login, like Stop)
  POST /api/program/run        + "collision": "off|monitor" (any login), "record|add" (developer)
  motion profiles (motion_profiles.py, library ~/.ferro/motion_profiles.json shared with ferro_api / SDK):
  GET  /api/profiles           library + built-in names + active profiles (moves / jog)
  POST /api/profile/preview {"profile": name | dict, "joint": 0, "dist_deg": 60, "speed": 0.2}   (any login)
  POST /api/profile/save {"profile": {...}, "old_name": ""} | /delete {"name"} | /active {"move", "jog"} (operator)
  developer login only:  POST /api/coll/settings {use,pct,min,nsig,persist,reaction,auto_s,max_auto,filt_n,
                         impulse,learn}  |  POST /api/coll/suggest {"name"}  |  POST /api/coll/clear {"name"}
"""
import json
import mimetypes
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

VERSION = "4.1.0"
MAX_STREAMS = 25


def make_handler(core, web_dir, rate, title, model_info=None, mesh_bytes=None):
    streams = {"n": 0}
    lock = threading.Lock()
    web_dir = os.path.abspath(web_dir)

    class H(BaseHTTPRequestHandler):
        server_version = "FERRO-Web/" + VERSION
        sys_version = ""

        def log_message(self, fmt, *a):      # quiet; errors go through core.log
            pass

        # -------------------------------------------------------------- helpers
        def _send(self, code, obj=None, ctype="application/json", body=None):
            if body is None:
                body = json.dumps(obj, allow_nan=False, default=str).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "SAMEORIGIN")
            self.end_headers()
            self.wfile.write(body)

        def _json(self):
            n = int(self.headers.get("Content-Length") or 0)
            if n > 256 * 1024:
                raise ValueError("request too large")
            return json.loads(self.rfile.read(n) or b"{}") if n else {}

        def _tok(self, q=None):
            return self.headers.get("X-Token") or (q or {}).get("token", [""])[0]

        def _static(self, path):
            rel = "index.html" if path in ("/", "") else path.lstrip("/")
            full = os.path.normpath(os.path.join(web_dir, rel))
            if not full.startswith(web_dir + os.sep) or not os.path.isfile(full):
                return self._send(404, {"error": "not found"})
            with open(full, "rb") as f:
                body = f.read()
            self._send(200, ctype=mimetypes.guess_type(full)[0] or "application/octet-stream", body=body)

        # -------------------------------------------------------------- GET
        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            try:
                if not u.path.startswith("/api/"):
                    return self._static(u.path)
                if u.path == "/api/info":
                    return self._send(200, {"name": title, "version": VERSION, "control": core.allow_control,
                                            "viewer_pin": bool(core.viewer_pin), "rate": rate,
                                            "max_speed": core.max_speed, "max_jog": core.max_jog})
                role = core.role(self._tok(q))
                if role is None:
                    return self._send(401, {"error": "login required"})
                if u.path == "/api/state":
                    st = core.state()
                    if role != "operator":
                        for k in ("rec", "eff", "cur", "tcp"):
                            st.pop(k, None)
                    return self._send(200, st)
                if u.path == "/api/errors":
                    return self._send(200, core.errors_summary(int(q.get("hours", ["24"])[0])))
                if u.path == "/api/programs":
                    return self._send(200, {"programs": core.list_programs()})
                if u.path == "/api/program":
                    return self._send(200, core.load_program(q.get("name", [""])[0]))
                if u.path.startswith("/api/rec") and role != "operator":
                    return self._send(403, {"error": "recordings: operator login required"})
                if u.path == "/api/recs":
                    return self._send(200, {"recs": core.rec_list(), "rec": core.state()["rec"]})
                if u.path == "/api/rec":
                    return self._send(200, core.rec_load(q.get("name", [""])[0]))
                if u.path == "/api/rec/csv":
                    with open(core.rec_path(q.get("name", [""])[0]), "rb") as f:
                        data = f.read()
                    self.send_response(200)
                    self.send_header("Content-Type", "text/csv")
                    self.send_header("Content-Disposition", 'attachment; filename="%s.csv"' % q.get("name", [""])[0])
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
                if u.path == "/api/model":
                    return self._send(200, {"meshes": model_info() if model_info else []})
                if u.path.startswith("/api/mesh/"):
                    data = mesh_bytes(int(u.path.rsplit("/", 1)[1])) if mesh_bytes else None
                    if not data:
                        return self._send(404, {"error": "no mesh"})
                    self.send_response(200)
                    self.send_header("Content-Type", "application/octet-stream")
                    self.send_header("Content-Length", str(len(data)))
                    self.send_header("Cache-Control", "private, max-age=86400")
                    self.end_headers()
                    self.wfile.write(data)
                    return
                if u.path == "/api/stream":
                    return self._stream(q)
                if u.path == "/api/profiles":
                    return self._send(200, core.profile_info())
                if u.path == "/api/coll":
                    return self._send(200, core.coll.info(q.get("name", [""])[0] or core.selected))
                if u.path == "/api/coll/curve":
                    return self._send(200, core.coll.curves(q.get("name", [""])[0] or core.selected,
                                                            max(0, min(5, int(q.get("j", ["0"])[0])))))
                return self._send(404, {"error": "unknown endpoint"})
            except (OSError, ValueError) as e:
                return self._send(400, {"error": str(e)})

        def _stream(self, q):
            with lock:
                if streams["n"] >= MAX_STREAMS:
                    return self._send(503, {"error": "too many viewers"})
                streams["n"] += 1
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()
                tok = self._tok(q)
                period = 1.0 / max(1.0, rate)
                while core.role(tok) is not None:
                    st = core.state()
                    st["role"] = core.role(tok)
                    if st["role"] != "operator":
                        for k in ("rec", "eff", "cur", "tcp"):
                            st.pop(k, None)
                    st["has_control"] = core.controller == tok
                    st["dev"] = core.is_dev(tok)
                    self.wfile.write(b"data: " + json.dumps(st, default=str).encode() + b"\n\n")
                    self.wfile.flush()
                    time.sleep(period)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                with lock:
                    streams["n"] -= 1

        # -------------------------------------------------------------- POST
        def do_POST(self):
            u = urlparse(self.path)
            try:
                body = self._json()
                if u.path == "/api/login":
                    tok, msg = core.login(body.get("pin"), body.get("role", "viewer"))
                    if not tok:
                        time.sleep(0.8)          # slow down PIN guessing
                        return self._send(403, {"error": msg})
                    return self._send(200, {"token": tok, "role": core.role(tok), "dev": core.is_dev(tok)})
                tok = self._tok()
                if u.path == "/api/logout":
                    core.tokens.pop(tok, None)
                    return self._send(200, {"ok": True})
                if u.path.startswith("/api/rec/"):
                    if core.role(tok) != "operator":
                        return self._send(403, {"ok": False, "msg": "operator login required"})
                    if u.path == "/api/rec/start":
                        ok, msg = core.rec_start(body.get("name", ""))
                    elif u.path == "/api/rec/stop":
                        ok, msg = core.rec_stop()
                    elif u.path == "/api/rec/delete":
                        ok, msg = core.rec_delete(body.get("name", ""))
                    else:
                        return self._send(404, {"error": "unknown endpoint"})
                    return self._send(200, {"ok": ok, "msg": msg})
                if u.path.startswith("/api/profile/"):         # motion profiles
                    if core.role(tok) is None:
                        return self._send(401, {"ok": False, "msg": "login required"})
                    if u.path == "/api/profile/preview":
                        try:
                            return self._send(200, {"ok": True, **core.profile_preview(
                                body.get("profile") or "scurve", body.get("joint", 0), body.get("dist_deg", 60),
                                body.get("speed", 0.2))})
                        except (TypeError, ValueError) as e:
                            return self._send(400, {"ok": False, "msg": str(e)})
                    if core.role(tok) != "operator":
                        return self._send(403, {"ok": False, "msg": "operator login required"})
                    if u.path == "/api/profile/save":
                        ok, msg = core.profile_save(body.get("profile") or {}, body.get("old_name"))
                    elif u.path == "/api/profile/delete":
                        ok, msg = core.profile_delete(body.get("name", ""))
                    elif u.path == "/api/profile/active":
                        ok, msg = core.set_active_profiles(body.get("move"), body.get("jog"))
                    else:
                        return self._send(404, {"error": "unknown endpoint"})
                    return self._send(200, {"ok": ok, "msg": msg, **core.profile_info()})
                if u.path.startswith("/api/coll/"):
                    if core.role(tok) is None:
                        return self._send(401, {"ok": False, "msg": "login required"})
                    if u.path == "/api/coll/reset":
                        ok, msg = core.coll.reset()
                        return self._send(200, {"ok": ok, "msg": msg})
                    if not core.is_dev(tok):
                        return self._send(403, {"ok": False, "msg": "developer login required"})
                    if core.run["running"]:
                        return self._send(409, {"ok": False, "msg": "program running"})
                    if u.path == "/api/coll/settings":
                        ok, msg = core.coll.save_settings(body)
                        return self._send(200, {"ok": ok, "msg": msg, "settings": core.coll.settings})
                    if u.path == "/api/coll/suggest":
                        core.coll.load(body.get("name") or core.selected)
                        sg = core.coll.suggest()
                        return self._send(200, {"ok": sg is not None, "min": sg,
                                                "msg": "" if sg else "record a reference first"})
                    if u.path == "/api/coll/clear":
                        ok, msg = core.coll.clear(body.get("name") or core.selected)
                        return self._send(200, {"ok": ok, "msg": msg})
                    return self._send(404, {"error": "unknown endpoint"})
                if u.path == "/api/take_control":
                    ok, msg = core.take_control(tok)
                    return self._send(200 if ok else 403, {"ok": ok, "msg": msg})
                # Monitor (viewer) may ALSO: enable/disable, fault reset, stop/e-stop, home/zero,
                # and select / run / stop an EXISTING program. Monitor may NOT jog, teach or edit programs.
                MON_OK = {"/api/cmd/enable", "/api/cmd/disable", "/api/cmd/fault_reset", "/api/cmd/stop",
                          "/api/cmd/estop", "/api/home", "/api/zero",
                          "/api/program/run", "/api/program/stop", "/api/program/select"}
                if u.path in MON_OK:
                    if core.role(tok) is None:
                        return self._send(401, {"ok": False, "msg": "login required"})
                else:
                    ok, msg = core.can_control(tok)
                    if not ok:
                        return self._send(403, {"ok": False, "msg": msg})
                if u.path.startswith("/api/cmd/"):
                    ok, msg = core.trigger(u.path.rsplit("/", 1)[1])
                elif u.path == "/api/jog":
                    ok, msg = core.jog(body.get("joint"), body.get("dir"), body.get("step", 1), body.get("speed", 0.1))
                elif u.path == "/api/jog_tcp":
                    ok, msg = core.jog_tcp(body.get("axis"), body.get("dir", 1), body.get("step", 1),
                                           body.get("speed", 0.1), body.get("frame") == "tool", body.get("linear", True))
                elif u.path == "/api/goto_pose":
                    ok, msg = core.goto_pose(body.get("xyz_mm") or [], body.get("rpy_deg") or [], body.get("speed", 0.1),
                                             body.get("linear", False))
                elif u.path == "/api/tool":
                    ok, msg = core.set_tool(body.get("type") or body.get("tool") or "none")
                elif u.path == "/api/zero":
                    ok, msg = core.zero(body.get("speed", 0.1))
                elif u.path == "/api/program/select":
                    ok, msg = core.select_program(body.get("name", ""))
                elif u.path == "/api/home":
                    ok, msg = core.home(body.get("speed", 0.1))
                elif u.path == "/api/goto":
                    ok, msg = core.goto(body.get("joints_deg") or [], body.get("speed", 0.1), body.get("planner", "ptp"))
                elif u.path == "/api/teach":
                    p = core.teach_point()
                    return self._send(200 if p else 409, {"ok": bool(p), "joints_deg": p,
                                                          "msg": "" if p else "no joint data"})
                elif u.path == "/api/program/save":
                    return self._send(200, {"ok": True, "program": core.save_program(body)})
                elif u.path == "/api/program/delete":
                    core.delete_program(body.get("name", ""))
                    ok, msg = True, "deleted"
                elif u.path == "/api/program/run":
                    col = body.get("collision", "off")
                    if col in ("record", "add") and not core.is_dev(tok):
                        return self._send(403, {"ok": False, "msg": "recording a collision reference: developer login"})
                    ok, msg = core.run_program(core.load_program(body.get("name", "")), body.get("loops", 1),
                                               body.get("start", 0), bool(body.get("single")),
                                               body.get("speed_scale", 1.0), body.get("accel", 0.0), col)
                elif u.path == "/api/program/stop":
                    ok, msg = core.stop_program()
                else:
                    return self._send(404, {"error": "unknown endpoint"})
                return self._send(200, {"ok": bool(ok), "msg": msg})
            except (OSError, ValueError, KeyError, TypeError) as e:
                return self._send(400, {"ok": False, "msg": str(e)})

    return H


def serve(core, web_dir, host="0.0.0.0", port=8090, rate=20.0, title="FERRO", model_info=None, mesh_bytes=None):
    srv = ThreadingHTTPServer((host, port), make_handler(core, web_dir, rate, title, model_info, mesh_bytes))
    srv.daemon_threads = True
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    return srv
