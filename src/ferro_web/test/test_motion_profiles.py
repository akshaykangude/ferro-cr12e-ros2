"""Motion profiles in ferro_web / ferro_sdk without ROS: curves, library, re-timing of a planned path, and the
profile name / definition travelling from a program step, jog and Home to the robot link."""
import json
import math
import os
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ferro_web import motion_profiles as mp                  # noqa: E402

os.environ["HOME"] = tempfile.mkdtemp()                      # library in a temp ~/.ferro
mp.DEFAULT_PATH = os.path.join(os.environ["HOME"], ".ferro", "motion_profiles.json")
from ferro_web.core import Core                              # noqa: E402
from test_collision_guard import FakeLink                    # noqa: E402

# 1. every curve: exact end, limits
for shape in mp.SHAPES:
    p = mp.ShapedProfile({"type": shape, "vel": 0.8, "acc": 0.6, "dec": 0.3, "jerk": 0.6}, 1.0, 1.0, 2.0, 40.0)
    S = np.array([p.eval(t) for t in np.linspace(0, p.T, 2001)])
    assert abs(S[-1, 0] - 1) < 1e-9 and S[:, 1].max() <= 0.8 + 1e-9, shape
# 2. re-timing a planned (curved) path keeps the path and respects the joint speed
path = np.c_[np.linspace(0, 1.2, 60), 0.4 * np.sin(np.linspace(0, 3, 60)), np.zeros((60, 4))]
t, q, qd, qdd = mp.retime(path, "scurve", 0.3)
assert np.allclose(q[0], path[0]) and np.allclose(q[-1], path[-1])
assert np.all(np.abs(qd).max(0) <= np.array(mp.VMAX) * 0.3 + 1e-6)
t2, *_ = mp.retime(path, {"type": "septic", "acc": 0.5, "dec": 0.5}, 0.3)
assert t2[-1] > t[-1]
# 3. web core: library, active profiles, program step / jog / Home send the profile to the link
d = tempfile.mkdtemp()
link = FakeLink()
core = Core(link, d, operator_pin="op", log=lambda *a: None)
link.core = core
assert len(core.profile_info()["profiles"]) == 7          # incl. Sine 7-segment
ok, m = core.profile_save({"name": "Pick soft", "type": "quintic", "acc": 0.5})
assert ok, m
assert core.set_active_profiles(move="Pick soft", jog="trapezoid")[0]
pv = core.profile_preview("Pick soft", 1, 45, 0.3)
assert abs(pv["pos"][-1] - 45) < 0.05 and pv["jmax"] is not None
calls = []
orig = link.move_joints
link.move_joints = lambda *a, **k: (calls.append(k.get("profile")), orig(*a, **k))[1]
core.save_program({"name": "pp", "points": {"A": [10, -10, 60, 0, 30, 0], "B": [0, -10, 60, 0, 30, 0]},
                   "steps": [{"type": "ptp", "point": "A", "speed": 0.3, "profile": "Gentle place"},
                             {"type": "ptp", "point": "B", "speed": 0.3}]})
ok, m = core.run_program(core.load_program("pp"))
assert ok, m
while core.run["running"]:
    time.sleep(0.05)
assert json.loads(calls[0])["name"] == "Gentle place" and json.loads(calls[1])["name"] == "Pick soft", calls
core.jog(0, 1, 1, 0.2)
assert calls[-1] == "trapezoid", calls[-1]
print("PASS: %d curves, path re-timing (%.2f s scurve / %.2f s septic), library + active profiles, program step "
      "/ default / jog profiles reach ferro_api" % (len(mp.SHAPES), t[-1], t2[-1]))

# sine 7-segment: smooth jerk (starts at 0, no steps), area under acc = area under dec, amplitudes may differ
import numpy as _np
_p = mp.ShapedProfile({"type": "sine7", "acc": 1.0, "dec": 0.5, "jerk": 0.6}, 1.0, 1.0, 2.0, 40.0)
_t = _np.linspace(0, _p.T, 40001)
_a = _np.array([_p.eval(x)[2] for x in _t])
_dt = _t[1] - _t[0]
_j = _np.gradient(_a, _dt)
assert abs(_a[_a > 0].sum() * _dt + _a[_a < 0].sum() * _dt) < 1e-3 and abs(_a.max() - 2 * -_a.min()) < 1e-6
assert abs(_j[1]) < 0.05 * abs(_j).max() and _np.abs(_np.diff(_j)).max() < 0.01 * abs(_j).max()
print("PASS sine7: smooth jerk, area acc = area dec")
