#!/usr/bin/env python3
"""Drive FERRO over the REST API - plain Python standard library, runs on Windows / Linux / anywhere.
   (ferro_api is started by every bringup; port 8080. From Windows, WSL forwards localhost:8080.)
   python rest_client.py [http://localhost:8080]"""
import json
import sys
import urllib.error
import urllib.request

URL = sys.argv[1] if len(sys.argv) > 1 else "http://localhost:8080"
TOKEN = ""                                         # set if ferro_api runs with api_token:=...


def call(method, path, body=None):
    req = urllib.request.Request(URL + path, method=method, data=json.dumps(body).encode() if body is not None else None,
                                 headers={"Content-Type": "application/json",
                                          **({"Authorization": "Bearer " + TOKEN} if TOKEN else {})})
    try:
        with urllib.request.urlopen(req, timeout=120) as r:
            return json.loads(r.read())
    except urllib.error.HTTPError as e:
        return json.loads(e.read() or b"{}")


info = call("GET", "/api/info")
print("mode:", info["mode"], "| poses:", list(info["named_poses"]))
print("enable:", call("POST", "/api/enable"))
print("ready :", call("POST", "/api/move/named", {"name": "ready", "speed": 0.4}))
s = call("GET", "/api/state")
p = s["tcp_pose"]
print("TCP   : x=%.3f y=%.3f z=%.3f" % (p["x"], p["y"], p["z"]))
print("down  :", call("POST", "/api/move/relative", {"dz": -0.08, "linear": True, "speed": 0.2}))
print("up    :", call("POST", "/api/move/relative", {"dz": 0.08, "linear": True, "speed": 0.2}))
print("pose  :", call("POST", "/api/move/pose", {"x": p["x"], "y": p["y"] - 0.15, "z": p["z"],
                                                 "qx": p["qx"], "qy": p["qy"], "qz": p["qz"], "qw": p["qw"]}))
print("ik    :", call("POST", "/api/ik", {k: p[k] for k in ("x", "y", "z", "qx", "qy", "qz", "qw")}))
print("joints:", call("POST", "/api/move/joints", {"positions": [0, 0, 0, 0, 0, 0], "speed": 0.3}))
