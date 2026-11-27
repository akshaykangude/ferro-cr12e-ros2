# ferro_compliance

Compliance tests for FERRO. They run against whatever is running: mock, Gazebo, the real stack with
simulated drives, or the real arm. Each run writes a report to `~/ferro_reports/compliance_<time>.md`
and a matching `.json` file.

```bash
ros2 run ferro_compliance ferro_limits                        # joint window + every layer that holds it
ros2 run ferro_compliance ferro_compliance --list             # all tests
ros2 run ferro_compliance ferro_compliance                    # static checks only (arm does not move)
ros2 run ferro_compliance ferro_compliance --motion           # + small test moves (0.35 rad, 1 rad)
ros2 run ferro_compliance ferro_compliance --motion --real-motion   # real arm: also drive joint_6 into its limit
ros2 run ferro_compliance ferro_compliance --only 'limits.*' --joint joint_4
```

The exit code is 0 when no test returns FAIL or ERROR, so the runner can be used in CI.

## Adding a test
1. Create `ferro_compliance/checks_<topic>.py` (or add to an existing file) and import it at the top of `runner.py`.
2. Register a function:

```python
from ferro_compliance.framework import check

@check("iso10218.reduced_speed_tcp", "TCP speed <= 250 mm/s in teach mode",
       motion=True, standard="ISO 10218-1:2011 5.6")
def reduced_speed_tcp(ctx):
    ctx.wait_ready()                       # SKIP if the real arm is not enabled
    r = ctx.robot                          # ferro_sdk.Ferro: moves, joints(), tcp_pose(), ...
    ...
    ctx.data["peak_tcp_mm_s"] = peak       # measurements go into the report
    ctx.require(peak <= 250, "TCP %.0f mm/s" % peak)   # FAIL with a message
```

Helpers on `ctx`:
- `robot`: the SDK object.
- `table`: the master joint window.
- `params(node, names)`: reads another node's parameters.
- `mode`: one of `simulation`, `real-stack/sim-drives` or `real-arm`.
- `warn()`, `skip()`, `fail()` and `require()`: set the test's result.

Mark a test with `motion=True` if it moves the arm. Also mark it `real_motion=True` if it makes a large move on the real arm.

## The standard-based tests

| test | standard | what it measures | pass rule | options |
|---|---|---|---|---|
| `iso10218.reduced_speed_tcp` | ISO 10218-1:2011 5.6 | Peak TCP speed during representative cell moves at the teach speed: start from *ready*, swing J1, move 10 cm down and back in a straight line, go to *pick_low* and back to *ready* | TCP ≤ 250 mm/s | `--teach-speed 0.1` |
| `iso15066.pfl_contact_force` | ISO/TS 15066:2016 Annex A | Peak speed of **every** link frame during the same moves, compared with the transient-contact speed limit `v = 2·F / √(μ·k)` of each exposed body region (Tables A.2/A.3). μ uses the robot's effective mass `M/2 + payload` from the URDF | fastest point ≤ the strictest region's limit | `--collab-speed 0.25 --payload 0 --pfl-regions …` |
| `iso10218.estop_category` | ISO 10218-1 5.5.2 / Annex B, IEC 60204-1 | E-stop triggered while each joint swings at speed: stop category, stopping time, stopping angle, TCP stopping distance | stopped ≤ `--estop-time` (0.5 s), angle ≤ `--estop-distance` (10°); real arm: drives must be disabled afterwards (category 0/1) | `--estop-joints … --estop-speed 0.5` |

Every report records the measured values and the **largest speed setting that would still pass**. Joint speed scaling does not cap TCP speed: the same 10 % moves the TCP faster when the arm is stretched out.

These tests are engineering evidence for your risk assessment, not certification:
- the standard requires a *safety-rated* speed monitor for reduced speed;
- PFL must finally be confirmed with a force/pressure gauge on the real cell (ISO/TS 15066 A.4/A.5);
- Annex B asks for stopping data at maximum speed, payload and extension (`--estop-speed 1.0 --payload <kg>`).

The body-region values used are in `checks_iso.py`, in `BODY`.
