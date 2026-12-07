# FERRO — Web application (UI/UX) workspace · ROS 2 Humble · v3.0.5

This is the **web-application / UI-UX** copy of the FERRO ROS 2 Humble workspace. It is a
**reduced package set** focused on two things: **edit the operator web page (front end)** and
**operate the arm** — the real CR-12E over a CANalyst-II, or an RViz + MoveIt simulation (URDF + SRDF).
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

The complete stack (plus Gazebo, compliance tests, monitor GUI, C++ examples) is in
**`03_A_ROS2_Workspace/ferro_humble_ws`**.

---

## 1. Install (once) — Ubuntu 22.04

New to this? Follow **[`GET_STARTED.md`](GET_STARTED.md)** — a step-by-step guide for a fresh PC.

```bash
git clone https://github.com/akshaykangude/ferro-cr12e-ros2.git
cd ferro-cr12e-ros2
bash setup_coworker.sh          # installs ROS 2 Humble (if missing) + deps + builds
```

Already have ROS 2 Humble? `bash setup_ubuntu_humble.sh` just does the FERRO deps + build.

## 2. Run — web page + RViz + MoveIt planner (simulation, URDF/SRDF only)

```bash
bash ~/ferro_humble_ws/run/start_ferro.sh mock
```

- **RViz** opens with the MoveIt **MotionPlanning** panel — plan and execute with the robot's **URDF**
  and **SRDF** (named poses `zero` / `ready`). This is a pure RViz + MoveIt simulation, no Gazebo, no arm.
- The browser opens the **operator web page** at **http://localhost:8090** (live 3D, graphs, jog,
  teach pendant). Operator password: `src/ferro_web/config/ferro_web.yaml`.

**Real arm (CANalyst-II):**

```bash
ros2 run ferro_driver can_doctor                         # read-only check of all six drives first
bash ~/ferro_humble_ws/run/start_ferro.sh real           # real arm + RViz + MoveIt + web page
```

The CANalyst-II needs its USB rule and your calibrated zero in `joint_offsets.yaml` — both are set up by
`setup_ubuntu_humble.sh`. For Gazebo (`gz`), use the full workspace in `03_A_ROS2_Workspace/ferro_humble_ws`.

## 3. Subscribe & publish — integrate your own ROS 2 nodes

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

## 4. Edit the UI and the robot model

| To change | Edit |
|---|---|
| Web page (look & behaviour) | `src/ferro_web/web/index.html` (then reload the page, Ctrl+Shift+R) |
| Robot model (links / joints / meshes) — **URDF** | `src/ferro_description/urdf/ferro.urdf.xacro`, `ferro_macro.xacro` |
| MoveIt semantics / named poses — **SRDF** | `src/ferro_moveit_config/config/ferro.srdf.xacro` |
| Web settings (port, password, speed cap) | `src/ferro_web/config/ferro_web.yaml` |

Edit and relaunch — the web front-end is read fresh on each page load; the URDF/SRDF are reprocessed at launch.

## 5. Documentation

- **Web interface user manual:** [`src/ferro_web/docs/WEB_USER_MANUAL.md`](src/ferro_web/docs/WEB_USER_MANUAL.md)
- **ROS 2 / HTTP data interface:** [`src/ferro_web/web/INTERFACE.md`](src/ferro_web/web/INTERFACE.md)
- **ferro_web package README:** [`src/ferro_web/README.md`](src/ferro_web/README.md)
- **Differences from the Jazzy workspace:** [`HUMBLE_PORT.md`](HUMBLE_PORT.md)
- **Full robot manual (PDF):** [`docs/FERRO_Manual.pdf`](docs/FERRO_Manual.pdf)

## 6. Make a shareable, source-protected release

```bash
bash ~/ferro_humble_ws/run/make_release.sh
# -> FERRO_ROS2_Humble_v<version>_release.zip
```

Node logic ships as compiled bytecode; the URDF, SRDF, web front-end and config stay editable. See the
web user manual, section 13b. (Bytecode is obfuscation, not encryption.)
