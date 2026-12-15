# FERRO Operator Station — data interface

All robot logic runs on the **NUC** (Ubuntu 22.04 + ROS 2 Humble): motion planning, safety checks, programs (recipes) and the event log. The web page and any other client only **read data** and **send short commands**. A program that has been selected keeps running on the NUC even if every browser is closed.

There are two ways in, and they carry the same data:

| Way | Use it from | Needs |
|---|---|---|
| ROS 2 topics `/ferro_web/*` | a ROS 2 node on the NUC, or on a PC in the same ROS network | ROS 2 Humble, `std_msgs`, `sensor_msgs` only |
| HTTP / JSON `http://<NUC-IP>:8090/api/*` | any PC, PLC gateway, MES/SCADA, Excel, Python without ROS | nothing (plain HTTP) |

Units: angles in **degrees** in all JSON, **radians** only in `sensor_msgs/JointState`. Speed is a fraction 0–1 of the maximum and is capped on the NUC (`max_speed`, default 0.25).

## 1. Data you RECEIVE (subscribe)

| Topic | Type | Rate | Content |
|---|---|---|---|
| `/ferro_web/joint_states` | `sensor_msgs/msg/JointState` | 20 Hz | `name` joint_1…joint_6, `position` rad, `velocity` rad/s |
| `/ferro_web/joints_deg` | `std_msgs/msg/Float64MultiArray` | 20 Hz | 18 numbers: `[pos J1..J6 deg, vel J1..J6 deg/s, acc J1..J6 deg/s²]` |
| `/ferro_web/status` | `std_msgs/msg/String` (JSON) | 5 Hz | robot state, drives, program, links (below) |
| `/ferro_web/events` | `std_msgs/msg/String` (JSON) | on event | one message per fault / warning / lost link |
| `/ferro_web/result` | `std_msgs/msg/String` (JSON) | per command | the reply to every command you send |

`/ferro_web/joints_deg` layout, index `i` = joint 0…5:

| Index | Value | Unit |
|---|---|---|
| `i` | position of joint i+1 | deg |
| `6 + i` | velocity of joint i+1 | deg/s |
| `12 + i` | acceleration of joint i+1 | deg/s² |

`/ferro_web/status` example:

```json
{"t": 1796623079.5, "mode": "real", "ready": true, "moving": false, "enabled": true, "fault": false,
 "message": "", "joints": ["J1","J2","J3","J4","J5","J6"], "loop_hz": 100.0, "errors_24h": 3,
 "selected": "Weld_Fixture_A",
 "run": {"running": true, "name": "Weld_Fixture_A", "step": 2, "loop": 1, "loops": 5, "msg": "step 3 / 8"},
 "drives": [{"joint": "joint_1", "online": true, "enabled": true, "fault": false,
             "state": "Operation enabled", "alarm": "", "temp": 34.2}],
 "links": {"api": true, "driver": true, "joint_states": true},
 "last_cmd": {"t": 1796623070.1, "ok": true, "msg": "home: done"}}
```

`/ferro_web/events` example:

```json
{"t": 1796623079.5, "kind": "DRIVE FAULT", "joint": "joint_3", "code": 29952, "text": "A.75 encoder communication", "level": "error"}
```

`kind` is one of `DRIVE FAULT`, `COMM LOST`, `LINK LOST`, `WARNING`, `ROBOT`, `COMMAND`, `SESSION`; `level` is `error`, `warn` or `info`.

### Subscribe from the terminal

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /ferro_web/joints_deg
ros2 topic echo /ferro_web/status --field data
ros2 topic echo /ferro_web/events --field data
```

### Subscribe from Python (rclpy)

```python
import json, rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

class FerroListener(Node):
    def __init__(self):
        super().__init__("ferro_listener")
        self.create_subscription(Float64MultiArray, "/ferro_web/joints_deg", self.on_joints, 10)
        self.create_subscription(String, "/ferro_web/status", self.on_status, 10)
        self.create_subscription(String, "/ferro_web/events", self.on_event, 50)

    def on_joints(self, m):
        pos, vel, acc = m.data[0:6], m.data[6:12], m.data[12:18]
        self.get_logger().info("J1 %.2f deg  %.2f deg/s  %.1f deg/s2" % (pos[0], vel[0], acc[0]))

    def on_status(self, m):
        s = json.loads(m.data)
        self.get_logger().info("enabled=%s fault=%s program=%s" % (s["enabled"], s["fault"], s["run"]["msg"]))

    def on_event(self, m):
        e = json.loads(m.data)
        self.get_logger().warn("%s %s %s" % (e["kind"], e["joint"] or "", e["text"]))

rclpy.init(); rclpy.spin(FerroListener())
```

## 2. Data you SEND (publish commands)

Publish one JSON object on **`/ferro_web/command`** (`std_msgs/msg/String`). Add any `"id"` you like; the reply on `/ferro_web/result` carries the same `id`:

```json
{"id": 17, "cmd": "home", "ok": true, "msg": "done", "data": null}
```

| `cmd` | Other fields | What the NUC does |
|---|---|---|
| `enable` / `disable` | — | power the drives on / off (brakes) |
| `fault_reset` | — | clear drive alarms |
| `stop` | — | stop the motion, hold position (also stops a running program) |
| `estop` | — | quick stop + disable all drives |
| `home` | `speed` | move to the home pose (`home_pose`, default `ready`) |
| `zero` | `speed` | move all joints to 0° (zero position, arm straight up) |
| `goto` | `joints_deg` [6], `speed`, `planner` `ptp`/`free` | move to joint angles |
| `jog` | `joint` 0–5, `dir` ±1, `step` deg (max 10), `speed` | one joint jog step |
| `jog_tcp` | `axis` `x`/`y`/`z`/`rx`/`ry`/`rz`, `dir` ±1, `step` mm (max 50) or deg (max 10), `frame` `base`/`tool`, `linear` true/false, `speed` | one Cartesian jog step of the TCP |
| `goto_pose` | `xyz_mm` [3], `rpy_deg` [3] (base frame), `linear`, `speed` | move the TCP to a pose |
| `set_tool` | `type` (none, pneumatic, electric, vacuum, custom, cutting, drilling, grinding, probe, welding) | select the end effector; shifts the TCP (tip) so the 3D tool, the TCP read-out and absolute TCP moves follow it |
| `teach` | `program`, `point` | store the CURRENT pose as a point of the program (creates the program) |
| `set_point` | `program`, `point`, `joints_deg` [6] | write a point with your own angles |
| `goto_point` | `program`, `point`, `speed` | move to a stored point |
| `save_program` | `program` {recipe object, below} | create / replace a program (recipe) |
| `get_program` | `program` | reply `data` = the program |
| `list_programs` | — | reply `data` = all programs |
| `delete_program` | `program` | delete it |
| `select` | `program` | the program the NUC runs (kept after a reboot) |
| `run` | `program` (optional: selected), `loops` (0 = forever), `start`, `speed_scale` 0.05–1.0, `accel` 0–1.0 (0 = follow speed) | run on the NUC; `speed_scale` scales every step's speed, `accel` sets acceleration separately |
| `step` | `program`, `start` | run one step only |
| `stop_program` | — | stop the running program |

If `program` is left out, the **selected** program is used. Commands are refused while another motion or program is running (`"ok": false, "msg": "busy"`); send `stop` first. Motion commands (`run`, `jog`, `jog_tcp`, `goto`, `goto_pose`, `home`, `zero`) are also refused when the robot is not ready — no live connection, or not enabled (`"ok": false, "msg": "robot not ready - press Enable first ..."`); send `enable` first. In `mock` the robot is always ready.

### Send from the terminal

```bash
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"enable\"}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"zero\",\"speed\":0.1}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"home\",\"speed\":0.2}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"jog_tcp\",\"axis\":\"z\",\"dir\":-1,\"step\":10,\"frame\":\"base\"}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"goto_pose\",\"xyz_mm\":[400,0,600],\"rpy_deg\":[180,0,0],\"linear\":true}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"set_point\",\"program\":\"Recipe_A\",\"point\":\"P1\",\"joints_deg\":[0,-20,45,0,30,0]}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"teach\",\"program\":\"Recipe_A\",\"point\":\"P2\"}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"select\",\"program\":\"Recipe_A\"}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"run\",\"loops\":3,\"speed_scale\":0.5,\"accel\":0.3}"}'
ros2 topic echo /ferro_web/result --field data
```

### Send from Python (rclpy)

```python
import json, rclpy
from rclpy.node import Node
from std_msgs.msg import String

class FerroCommander(Node):
    def __init__(self):
        super().__init__("ferro_commander")
        self.pub = self.create_publisher(String, "/ferro_web/command", 10)
        self.create_subscription(String, "/ferro_web/result", lambda m: print("result:", m.data), 50)
        self.n = 0

    def send(self, **cmd):
        self.n += 1
        cmd["id"] = self.n
        self.pub.publish(String(data=json.dumps(cmd)))

rclpy.init()
node = FerroCommander()
rclpy.spin_once(node, timeout_sec=1.0)                       # let discovery finish
node.send(cmd="enable")
node.send(cmd="set_point", program="Recipe_A", point="P1", joints_deg=[0, -20, 45, 0, 30, 0])
node.send(cmd="set_point", program="Recipe_A", point="P2", joints_deg=[35, -5, 60, 0, 25, 10])
node.send(cmd="save_program", program={
    "name": "Recipe_A",
    "points": {"P1": [0, -20, 45, 0, 30, 0], "P2": [35, -5, 60, 0, 25, 10]},
    "steps": [{"type": "home", "speed": 0.2},
              {"type": "ptp", "point": "P1", "speed": 0.2},
              {"type": "ptp", "point": "P2", "speed": 0.15},
              {"type": "wait", "s": 1.0},
              {"type": "zero", "speed": 0.2}]})
node.send(cmd="select", program="Recipe_A")
node.send(cmd="run", loops=2)
rclpy.spin(node)                                             # prints the replies
```

## 3. Program (recipe) format

Stored on the NUC in `~/.ferro_web/programs/<name>.json`. The name uses letters, digits, `_` and `-`, up to 40 characters.

```json
{"name": "Recipe_A",
 "points": {"P1": [0, -20, 45, 0, 30, 0], "P2": [35, -5, 60, 0, 25, 10]},
 "steps": [{"type": "home", "speed": 0.2},
           {"type": "ptp",  "point": "P1", "speed": 0.2},
           {"type": "free", "point": "P2", "speed": 0.15},
           {"type": "wait", "s": 1.0},
           {"type": "zero", "speed": 0.2}]}
```

| Step `type` | Fields | Motion |
|---|---|---|
| `ptp` | `point`, `speed` | point-to-point joint move |
| `free` | `point`, `speed` | planned path that avoids obstacles in the scene |
| `wait` | `s` | pause, seconds (0–600) |
| `home` | `speed` | home pose |
| `zero` | `speed` | all joints 0° |

Points are 6 joint angles in degrees (J1…J6). Up to 500 steps.

## 4. Same thing over HTTP (no ROS on the client)

```bash
NUC=http://192.168.1.50:8090
TOK=$(curl -s -X POST $NUC/api/login -d '{"role":"operator","pin":"1234"}' | python3 -c "import sys,json;print(json.load(sys.stdin)['token'])")
curl -s "$NUC/api/state?token=$TOK"                                   # one sample (pos / vel / acc in deg)
curl -s -N "$NUC/api/stream?token=$TOK"                               # live, 20 per second (Server-Sent Events)
curl -s -X POST -H "X-Token: $TOK" $NUC/api/zero -d '{"speed":0.1}'
curl -s -X POST -H "X-Token: $TOK" $NUC/api/program/select -d '{"name":"Recipe_A"}'
curl -s -X POST -H "X-Token: $TOK" $NUC/api/program/run -d '{"name":"Recipe_A","loops":2}'
```

| HTTP | ROS equivalent |
|---|---|
| `GET /api/state`, `GET /api/stream` | `/ferro_web/joints_deg` + `/ferro_web/status` |
| `GET /api/errors?hours=24` | history of `/ferro_web/events` + frequency |
| `POST /api/cmd/{enable,disable,fault_reset,stop,estop}` | `{"cmd": "enable"}` … |
| `POST /api/home`, `/api/zero`, `/api/goto`, `/api/jog` | `home`, `zero`, `goto`, `jog` |
| `POST /api/jog_tcp`, `/api/goto_pose` | `jog_tcp`, `goto_pose` |
| `POST /api/teach` | `teach` |
| `GET /api/programs`, `GET /api/program?name=` | `list_programs`, `get_program` |
| `POST /api/program/{save,delete,select,run,stop}` | `save_program`, `delete_program`, `select`, `run`, `stop_program` |
| `POST /api/program/run` + `"collision":"monitor"` | `{"cmd":"run","collision":"monitor"}` (`off` = without) |
| `GET /api/coll?name=` | `{"cmd":"coll_info","program":"Recipe_A"}` |
| `POST /api/coll/reset` | `{"cmd":"coll_reset"}` |
| `GET /api/coll/curve?name=&j=0` | – (reference band + live torque of one joint) |
| `POST /api/coll/{settings,suggest,clear}`, run with `"collision":"record"/"add"` | developer login on the web page only |

Motion profiles: `GET /api/profiles`, `POST /api/profile/{preview,save,delete,active}`; ROS commands
`{"cmd":"profiles"}` and `{"cmd":"profile_active","move":"Soft quintic","jog":"trapezoid"}`; active profiles in
every `/api/state` sample as `"profiles"`. The robot services `/ferro/move_joints`, `/ferro/move_named`,
`/ferro/move_pose` have a `profile` field (name or JSON dict).

Collision state is in every `/api/state` sample and in `/ferro_web/status` as `"coll"`:
`{"mode": "off|record|monitor", "held": false, "event": "...", "need_manual": false, "auto_in": 2.1,
"trips": 0, "dev": [6 x N*m], "lim": [6 x N*m]}`. Python example without ROS:
`ferro_sdk/examples/web_collision_client.py`.

## 5. Network notes

- ROS 2 clients must use the same `ROS_DOMAIN_ID` as the NUC. If the NUC is locked to itself (`ROS_LOCALHOST_ONLY=1` on Humble), only nodes **on the NUC** see the topics; other PCs use HTTP.
- `ros_commands: false` in `ferro_web.yaml` makes `/ferro_web/command` read-only (topics are still published). `allow_control: false` turns all commands off.
- Only the data in this document is published by `ferro_web` (the web page also gets the link meshes and their poses to draw the 3D view, computed on the NUC). Joint origins, axes, limits, the URDF text and the configuration are not part of this interface.
