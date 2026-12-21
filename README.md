# FERRO — Web application (UI/UX) workspace · ROS 2 Humble · v4.2.0

> **v4.2.0 (21 December 2026, test line `test/v5.0`, also on `main`):** the FERRO Studio 5.5 features for ROS 2.
> - **CAD obstacles:** `robot.add_mesh("cell", "cell.step", (x, y, z, roll, pitch, yaw))` / `POST /api/scene/mesh` -
>   STEP / IGES (needs `pip install gmsh`), STL, OBJ, PLY or a FERRO Studio `data/cad/*.npz`, simplified for fast checking.
> - **Re-planning:** an object added or moved into the running path (through the SDK / REST) stops the arm, plans a
>   new path to the same target and continues; no way round → keeps trying for `replan_wait_s` (20 s).
> - **Safer detours:** OMPL keeps the best of 5 plans; a path that goes around something is slowed so the TCP stays
>   ≤ `free_tcp_speed` (0.25 m/s).
> - **Singularity help:** an unreachable / singular pose gives the nearest pose that works (tool turned, tilted, or
>   the point moved) - `robot.suggest_pose()`, `POST /api/suggest`, and in the `move_pose` warning.
> - **Web page:** speed % and motion curve for the selected step or **all moves** of a program in one go.
> - Compliance stays in the Windows app only. Tested offline (logic, CAD loading, TCP cap, path check, suggestions);
>   test on the arm / MoveIt before using it in production.

> **v4.1.0 (15 December 2026, release, main = `release/v4.0`):** new motion curve **Sine 7-segment** – acceleration
> rises as half a sine wave, dwells, falls as half a sine wave; deceleration the same; smooth jerk that starts and
> ends at zero (like the septic) while keeping a cruise phase. In the Profiles tab (type "7-segment sine S-curve"),
> per program step, for moves and jog, and in the SDK / REST `profile=`. Every joint follows the same curve.

> **v4.0.1 (15 December 2026):** **motion profiles** like the Windows app (7-segment S-curve, S-shape sine,
> trapezoid, quintic, septic, cycloidal; named + tunable; per program step, for moves and for jog; new **Profiles**
> tab, REST and SDK `profile=`), and **all six joints on ONE CAN bus** (CAN1, nodes 1-6). Rebuild once
> (`colcon build`): the move services got a `profile` field.
>

> **Release v4.0.0 (14 December 2026, tested and verified on the real arm) — collision detection for recipes.** A developer records a reference of a recipe (2 cycles,
> real tool + real part on the new **GRIP** steps); Operator / Monitor run it **with or without** collision
> detection. On a hit the arm stops and holds; after the reset (automatic or the button) the same step continues.
> Another part weight is corrected by its gravity torque. New **Developer** login (`developer_pin` in
> `src/ferro_web/config/ferro_web.yaml`), new **Collision** tab. Details: `src/ferro_web/docs/WEB_USER_MANUAL.md`
> (7.4b, 7.4c). Python client without ROS: `src/ferro_sdk/examples/web_collision_client.py`.
>
> | version | branch |
> |---|---|
> | 4.0.x (collision detection, motion profiles, one CAN bus) | `main`, `release/v4.0` |
> | 5.0.0-dev (next, test line) | `test/v5.0` |
> | 3.0.8 (tool selector, product name) | `release/v3.0.8` |
> | 3.0.6 (Monitor role, TCP jog, global speed / accel) | `release/v3.0.6` |

This is the **web-application / UI-UX** copy of the FERRO ROS 2 Humble workspace. It is a
**reduced package set** focused on two things: **edit the operator web page (front end)** and
**operate the arm** — the real Ferro 14R-12P-CAN over a CANalyst-II, or an RViz + MoveIt simulation (URDF + SRDF).
It also exposes the `/ferro_web/*` topics so you can build your own ROS 2 nodes by subscribing and
publishing. Gazebo, the compliance tests, the Qt monitor and the C++ examples are **not** here.

**Packages in this workspace:**

| Package | Role |
|---|---|
| `ferro_web` | the operator web page + its ROS 2 / HTTP interface (`/ferro_web/*`) |
| `ferro_sdk` | `ferro_api` (`/ferro/state`, `/ferro/move_*`), motion guard, plan watch |
| `ferro_msgs` | message and service definitions |
| `ferro_description` | robot **URDF** (xacro), meshes, `ros2_control` |
| `ferro_moveit_config` | **SRDF**, MoveIt 2 configuration |
| `ferro_driver` | **real arm**: CANalyst-II CANopen CiA-402 driver (`can_bridge`, `can_doctor`) |
| `ferro_bringup` | launch files (mock simulation and real arm) |

The complete stack (plus Gazebo, compliance tests, monitor GUI, C++ examples) is in Akshay's private
**`FERRO_Product`** repository.

---

# Setup

Step-by-step for a fresh PC: **[`GET_STARTED.md`](GET_STARTED.md)**.

### Step 1 — install (once, Ubuntu 22.04)

```bash
git clone https://github.com/akshaykangude/ferro-cr12e-ros2.git
cd ferro-cr12e-ros2
bash setup_coworker.sh
```

`setup_coworker.sh` installs **ROS 2 Humble** (if it isn't already), then all the FERRO dependencies
(MoveIt, ros2_control, RViz, CAN tools), and **builds** the workspace into `~/ferro_humble_ws`. It asks
for your sudo password and takes ~15-30 min the first time.
(Already have ROS 2 Humble? `bash setup_ubuntu_humble.sh` does only the FERRO deps + build.)

### Step 2 — run the real-time demonstration (RViz + web portal)

Open a **new terminal**, then run **one** command:

```bash
bash ~/ferro_humble_ws/run/start_ferro.sh mock      # simulation, no hardware
```
```bash
bash ~/ferro_humble_ws/run/start_ferro.sh real      # real arm (plug in the CANalyst-II first)
```

This opens both the back end and the front end:

- **RViz** — with the MoveIt **MotionPlanning** panel: plan and execute live, using the robot's **URDF +
  SRDF** (named poses `zero` / `ready`).
- **Web portal** — **http://localhost:8090** (opens automatically; from another PC: `http://<this-PC-IP>:8090`).
  Live 3D robot; position / velocity / acceleration / torque graphs; **Joint / TCP (X Y Z · R P Y) /
  Go-to** jog; teach pendant; recorder; program run with a **global speed % and acceleration %**.
  Two logins — **Monitor** (watch + enable/disable + run existing programs) and **Operator** (full
  control). Passwords: `src/ferro_web/config/ferro_web.yaml`.

Move the arm in the web page and watch RViz follow; plan in RViz and watch the web portal follow.

> **mock vs real:** `mock` (the default) is an RViz/MoveIt simulation — no CANalyst-II, no motors,
> Enable is simulated. Launch **`real`** with the adapter plugged in to drive the physical arm. On the
> real arm, Run / Jog / Home / Zero are refused until the robot is enabled and the CAN link is live, so a
> program never silently runs with the adapter unplugged. Check the six drives first (moves nothing):
> `ros2 run ferro_driver can_doctor`.

Press **Ctrl+C** in the terminal to stop everything.

### Step 3 — URDF and SRDF files

| File | Path |
|---|---|
| Robot **URDF** (xacro) | `src/ferro_description/urdf/ferro.urdf.xacro` |
| URDF arm macro — links, joints, meshes | `src/ferro_description/urdf/ferro_macro.xacro` |
| Robot meshes | `src/ferro_description/meshes/visual/`  ·  `src/ferro_description/meshes/collision/` |
| MoveIt **SRDF** (xacro) | `src/ferro_moveit_config/config/ferro.srdf.xacro` |

Edit the URDF to change the robot model, the SRDF to change the MoveIt groups or named poses, then
relaunch Step 2.

---

## Subscribe & publish — integrate your own ROS 2 nodes

The web application publishes its data and accepts commands on plain `std_msgs` / `sensor_msgs` topics,
so any ROS 2 node (or non-ROS client over HTTP) can integrate without touching the web code.

**Subscribe (data out):**

| Topic | Type | Content |
|---|---|---|
| `/ferro_web/joint_states` | `sensor_msgs/msg/JointState` | position (rad), velocity (rad/s) |
| `/ferro_web/joints_deg` | `std_msgs/msg/Float64MultiArray` | `[pos ×6, vel ×6, acc ×6]` in degrees |
| `/ferro_web/status` | `std_msgs/msg/String` (JSON) | robot / drives / program / links |
| `/ferro_web/events` | `std_msgs/msg/String` (JSON) | faults / warnings |
| `/ferro_web/result` | `std_msgs/msg/String` (JSON) | reply to every command |

**Publish (commands in)** — one JSON object on `/ferro_web/command` (`std_msgs/msg/String`):

```bash
ros2 topic echo /ferro_web/joints_deg
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"home\"}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"zero\"}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String \
  '{data: "{\"cmd\":\"goto_pose\",\"xyz_mm\":[400,0,600],\"rpy_deg\":[180,0,0],\"linear\":true}"}'
```

Commands: `enable`, `disable`, `fault_reset`, `stop`, `estop`, `home`, `zero`, `goto`, `jog`, `jog_tcp`,
`goto_pose`, `teach`, `set_point`, `save_program`, `select`, `run`, `step`, `stop_program`.
The MoveIt interface (`/ferro/state`, `/ferro/move_joints`, `/ferro/move_pose`, …) is also available.

Full interface with Python examples: **[`src/ferro_web/web/INTERFACE.md`](src/ferro_web/web/INTERFACE.md)**
(also the **API** tab of the web page).

## Edit the UI and the robot model

| To change | Edit |
|---|---|
| Web page (look & behaviour) | `src/ferro_web/web/index.html` (then reload the page, Ctrl+Shift+R) |
| Robot model (links / joints / meshes) — **URDF** | `src/ferro_description/urdf/ferro.urdf.xacro`, `ferro_macro.xacro` |
| MoveIt semantics / named poses — **SRDF** | `src/ferro_moveit_config/config/ferro.srdf.xacro` |
| Web settings (port, password, speed cap) | `src/ferro_web/config/ferro_web.yaml` |

Edit and relaunch — the web front-end is read fresh on each page load; the URDF/SRDF are reprocessed at launch.

## Documentation

- **Web interface user manual:** [`src/ferro_web/docs/WEB_USER_MANUAL.md`](src/ferro_web/docs/WEB_USER_MANUAL.md)
- **ROS 2 / HTTP data interface:** [`src/ferro_web/web/INTERFACE.md`](src/ferro_web/web/INTERFACE.md)
- **ferro_web package README:** [`src/ferro_web/README.md`](src/ferro_web/README.md)
- **Differences from the Jazzy workspace:** [`HUMBLE_PORT.md`](HUMBLE_PORT.md)
- **Full robot manual (PDF):** [`docs/FERRO_Manual.pdf`](docs/FERRO_Manual.pdf)

## Make a shareable, source-protected release

```bash
bash ~/ferro_humble_ws/run/make_release.sh
# -> FERRO_ROS2_Humble_v<version>_release.zip
```

Node logic ships as compiled bytecode; the URDF, SRDF, web front-end and config stay editable. See the
web user manual, section 13b. (Bytecode is obfuscation, not encryption.)
