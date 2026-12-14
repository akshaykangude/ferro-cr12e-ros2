#!/usr/bin/env python3
"""
Run a recipe on the FERRO NUC with or without collision detection - plain HTTP, no ROS on this PC.

  python3 web_collision_client.py --nuc http://192.168.1.50:8090 --pin <operator pin> --recipe Recipe_A --collision on
  python3 web_collision_client.py ... --role developer --pin <developer pin> --record      (train the reference)

The reference is recorded once by a developer (2 cycles, area clear, real tool + real part on the GRIP steps).
"""
import argparse
import json
import time
import urllib.request


class FerroWeb:
    def __init__(self, url, pin, role="operator"):
        self.url = url.rstrip("/")
        self.tok = self._req("POST", "/api/login", {"pin": pin, "role": role})["token"]

    def _req(self, method, path, body=None):
        data = json.dumps(body or {}).encode() if method == "POST" else None
        rq = urllib.request.Request(self.url + path, data=data, method=method,
                                    headers={"Content-Type": "application/json", **({"X-Token": self.tok}
                                                                                     if hasattr(self, "tok") else {})})
        with urllib.request.urlopen(rq, timeout=10) as r:
            return json.loads(r.read() or b"{}")

    def state(self):
        return self._req("GET", "/api/state?token=" + self.tok)

    def run(self, recipe, loops=1, collision="monitor"):
        """collision: off | monitor | record | add (record/add: developer login)"""
        return self._req("POST", "/api/program/run", {"name": recipe, "loops": loops, "collision": collision})

    def stop(self):
        return self._req("POST", "/api/program/stop")

    def coll_info(self, recipe):
        return self._req("GET", "/api/coll?name=%s&token=%s" % (recipe, self.tok))

    def coll_reset(self):
        return self._req("POST", "/api/coll/reset")

    def coll_settings(self, **kw):
        """developer: use=[6 bool], pct=[6], min=[6], nsig, persist, impulse, reaction auto|manual, auto_s ..."""
        return self._req("POST", "/api/coll/settings", kw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--nuc", default="http://127.0.0.1:8090")
    ap.add_argument("--pin", required=True)
    ap.add_argument("--role", default="operator", choices=["viewer", "operator", "developer"])
    ap.add_argument("--recipe", required=True)
    ap.add_argument("--loops", type=int, default=1)
    ap.add_argument("--collision", default="on", choices=["on", "off"])
    ap.add_argument("--record", action="store_true", help="developer: record the collision reference")
    a = ap.parse_args()
    w = FerroWeb(a.nuc, a.pin, a.role)
    mode = "record" if a.record else ("monitor" if a.collision == "on" else "off")
    print(w.run(a.recipe, a.loops, mode))
    while True:
        s = w.state()
        c, r = s.get("coll") or {}, s["run"]
        if c.get("held"):
            print("COLLISION:", c.get("event"), "- auto reset in", c.get("auto_in"))
        if not r["running"]:
            print("finished:", r["msg"])
            break
        time.sleep(0.5)
    print(json.dumps(w.coll_info(a.recipe).get("meta"), indent=1))


if __name__ == "__main__":
    main()
