# ferro_web — FERRO operator web page (NUC) · v3.0.4

**User manual: [docs/WEB_USER_MANUAL.md](docs/WEB_USER_MANUAL.md)** · data interface: [web/INTERFACE.md](web/INTERFACE.md)

Start everything (robot + MoveIt planner + RViz + web page, browser opens by itself):

```bash
bash ~/ferro_humble_ws/run/start_ferro.sh          # real arm   (mock | gz for simulation)
```

A web page served by the NUC next to the robot. Anyone on the plant network opens
**http://&lt;NUC-IP&gt;:8090** in a browser (PC, tablet or phone). Nothing is installed on their device.

| Page | What the user sees / does |
|---|---|
| Overview | **Live 3D robot** (your URDF meshes), robot state, drives enabled, loop rate, errors in 24 h, running program, 6 animated joint dials, live speed chart, latest events |
| Graphs | Live **position, velocity, acceleration** (+ **torque** for the operator) of J1–J6. Window 10/30/60 s / All, pause, CSV. **Recorder** (operator): record on the NUC at 20 Hz, open recordings as graphs, CSV with torque + current |
| Jog | **Joint** jog (hold − / +, 0.5–10°), **TCP** jog X Y Z / Roll Pitch Yaw in base or tool frame (1–50 mm, 1–10°, straight line), **Go to** joint angles or TCP pose; 3D view. Enable, Disable, Fault reset, Home, Zero position, STOP |
| Program | Teach pendant with 3D view: teach points from the current pose, touch-up, Go to point. Steps: MOVE PTP, MOVE FREE (collision-avoiding), WAIT, HOME, ZERO. Save/load, Select on NUC, Run with loops or **∞ Forever**, Step, Stop, live step highlight. Demo programs `Demo_Cycle`, `Demo_Small_J4zero` |
| Errors | Error **frequency**: by type, per hour (24 h), by joint, the event log with filter and CSV |
| API | The data interface (this package's `web/INTERFACE.md`): topics to subscribe, commands to publish, recipe format, HTTP equivalents |
| Overview extras | **Quick move** bar (Enable, Home, Zero, Fault reset, Stop), measured **communication rate** (CAN feedback Hz) |
| Connect | Signal path Browser → NUC → robot API → drives, per-drive online/enabled/alarm/temperature, robot services |

**Two logins:** *Monitor* (watch only; open, or protected by `viewer_pin`) and *Operator* (password `operator_pin`
in `config/ferro_web.yaml`, letters + digits; jog, teach, run, recordings, torque).
Only one operator has control at a time ("Take control" in the top bar). STOP and E-STOP always work for any operator.
`allow_control: false` turns the page into a monitor-only page.

## How it is split (low latency, no heavy browser dependencies)

Everything runs on the NUC: motion planning (MoveIt through `ferro_api`), programs, the event log and the 3D link
poses (forward chain from `/robot_description`, computed in `urdf_model.py`). The browser is a display: it loads the
link meshes once (cached), then receives one small JSON message 20 times a second (joint data + 7 link poses) and
draws them with its own ~150-line WebGL code. No three.js, no CDN, no internet needed. A selected program keeps
running on the NUC if the browser is closed.

## ROS 2 interface (for other nodes / the FMS team)

`ferro_web` also publishes and accepts plain ROS 2 messages (only `std_msgs` / `sensor_msgs`):

| Direction | Topic | Type |
|---|---|---|
| receive | `/ferro_web/joint_states` | `sensor_msgs/JointState` (rad, rad/s) |
| receive | `/ferro_web/joints_deg` | `std_msgs/Float64MultiArray` [pos 6, vel 6, acc 6] deg |
| receive | `/ferro_web/status`, `/ferro_web/events`, `/ferro_web/result` | `std_msgs/String` (JSON) |
| send | `/ferro_web/command` | `std_msgs/String` (JSON): enable, home, zero, goto, jog, teach, set_point, save_program, select, run, stop … |

Full description with examples: `web/INTERFACE.md` (also the **API** tab of the page).

## What is hidden

The browser only ever receives joint position / velocity / acceleration, drive on-line / enabled / fault / alarm
text / temperature, link health, the event log and the taught points/programs. It can only send the whitelisted
commands above. Kinematics, IK/FK, Jacobian, the dynamic/torque model, compliance, limits, offsets, the URDF
and the configuration never leave the NUC. For the 3D view the page gets only the link meshes (by number) and the
pose of each link, already computed on the NUC: no URDF text, joint axes or limits. Compliance is not part of
this package.

Also lock down the NUC so the FMS network cannot reach ROS or the developer REST API:

```bash
# 1) ROS 2 traffic stays inside the NUC (FMS laptops cannot "ros2 topic echo" anything)
echo 'export ROS_LOCALHOST_ONLY=1' >> ~/.bashrc        # Humble (Jazzy: ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
# 2) ferro_api REST (port 8080, has /api/ik etc.) stays on localhost: keep http_host 127.0.0.1 (default)
# 3) firewall: only the web page (and ssh for you) is reachable
sudo ufw default deny incoming && sudo ufw allow 8090/tcp && sudo ufw allow 22/tcp && sudo ufw enable
```

## Test on the Ubuntu PC (with MoveIt, RViz, Gazebo)

```bash
cd ~/ferro_humble_ws
colcon build --symlink-install --packages-select ferro_msgs ferro_web
source install/setup.bash
ros2 launch ferro_web web_robot.launch.py                  # mock hardware + MoveIt + RViz + web page
ros2 launch ferro_web web_robot.launch.py robot:=gz        # Gazebo + MoveIt + RViz + web page
ros2 launch ferro_web web_robot.launch.py robot:=real      # real arm
```

Open http://localhost:8090 → Monitor or Operator (PIN 1234). Jog in the page and watch RViz / Gazebo follow; plan in
RViz and watch the page's 3D view and graphs follow. Check the topics:
`ros2 topic echo /ferro_web/joints_deg` and `ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"zero\"}"}'`.

## Build and run on the NUC (Ubuntu 22.04 + ROS 2 Humble)

No extra packages: the server uses only the Python standard library.

```bash
cd ~/ferro_humble_ws
colcon build --packages-select ferro_msgs ferro_web
source install/setup.bash
# robot first (real or mock), it runs ferro_api:
ros2 launch ferro_bringup real.launch.py        # or mock.launch.py
# second terminal:
ros2 launch ferro_web web.launch.py
```

Change the PIN and options in `config/ferro_web.yaml` (copy it, then `ros2 launch ferro_web web.launch.py config:=/path/my.yaml`).

Start automatically at boot: see `systemd/ferro-web.service` (edit `User=` and the workspace path).

Programs and the event log are kept in `~/.ferro_web/` on the NUC (`programs/*.json`, `events.jsonl`).
Program files use the FERRO step format (`ptp` / `free` with `joints_deg`, `wait`), so they can also be run with
`ros2 run ferro_bringup ferro_program.py`.

## Demo mode

Open `web/index.html` directly (or any server without the API) and the page runs on simulated data with a
"DEMO DATA" banner — useful for showing the FMS team before the NUC is installed.

## REST endpoints (used by the page)

`GET /api/info`, `POST /api/login`, `GET /api/stream` (Server-Sent Events, 20 Hz), `GET /api/state`,
`GET /api/errors`, `GET /api/programs`, `GET /api/program?name=`; operator: `POST /api/take_control`,
`/api/cmd/{enable,disable,fault_reset,stop,estop}`, `/api/jog`, `/api/home`, `/api/goto`, `/api/teach`,
`/api/program/{save,delete,run,stop}`. Every motion is capped at `max_speed` and goes through `ferro_api`
(MoveIt planning, guard, limits) exactly like the other FERRO tools.
