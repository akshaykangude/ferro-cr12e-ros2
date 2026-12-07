# FERRO – Honpine CR-12E-C00 for ROS 2 Jazzy

The URDF was built from the Honpine STEP file and checked against the drawing to within 0.01 mm. Each link has a real CAD mesh, and the inertias give 36 kg in total, matching the catalog weight. One robot description drives four back-ends with the same controllers and the same MoveIt config:

| mode | command | what runs |
|---|---|---|
| **look** | `ros2 launch ferro_description display.launch.py ee:=gripper_2f camera:=true` | RViz + joint sliders |
| **mock** | `ros2 launch ferro_bringup mock.launch.py ee:=gripper_2f` | ros2_control mock hardware + MoveIt + RViz (fastest) |
| **Gazebo** | `ros2 launch ferro_gazebo sim.launch.py ee:=gripper_3f camera:=true` | Gazebo Harmonic physics + MoveIt + RViz |
| **real** | `ros2 launch ferro_bringup real.launch.py monitor:=true` | CANalyst-II → CAN1 nodes 1-3, CAN2 nodes 4-6 + MoveIt + RViz + monitor |
| **real, no arm** | `ros2 launch ferro_bringup real.launch.py transport:=sim monitor:=true` | the whole real stack against simulated drives |
| **Isaac Sim** | `ros2 launch ferro_bringup isaac.launch.py` | Isaac Sim physics through `/isaac_joint_states`/`/isaac_joint_commands` |

Common launch arguments are `ee:=none|gripper_2f|gripper_3f|gripper_4f|welding_torch|laser_head`, `camera:=true|false`, `rviz:=false`, `moveit:=false`, `mount_xyz:="0 0 0.8"` and `mount_rpy:="0 0 0"`. Gazebo also takes `headless:=true`.

Every bringup also starts **ferro_api**: the `/ferro/*` services, the `/ferro/state` topic and a REST/JSON server on port 8080. Its arguments are `api:=false`, `api_port:=8080`, `api_host:=0.0.0.0` (opens it to the LAN) and `api_token:=<secret>`. See section 4b.

## 0. Moving the robot safely (read first)

- `display.launch.py` with its **slider window is only a viewer**. It does no collision checking, so the model can pass through itself and the floor. Never use it to command motion.
- **Real motion always goes through MoveIt.** It checks **self-collision** (all link pairs except directly connected ones), **the floor** (added automatically; `floor:=false` turns it off) and any scene objects before anything moves.
- **The jog / teach panel** (`ferro_jog`) opens automatically with mock, Gazebo, real and Isaac (`jog:=false` to skip). You can also run it alone: `ros2 run ferro_sdk ferro_jog`.
  - Joint sliders and spin boxes set a **target**. The target is checked live: green means free, red names the colliding links. A transparent "JogTarget" ghost shows it in RViz, and **Move to target** is disabled while the target collides.
  - **−/+** buttons jog one joint by 1/5/10/30°.
  - **X/Y/Z/Rx/Ry/Rz** buttons jog the TCP in straight lines, in the world or tool frame.
  - It also has named poses, gripper open/close, a speed slider, **Enable / Disable / STOP**, and a live TCP readout.
- **Drag-and-plan in RViz:** in the MoveIt RViz window, drag the orange ball and arrows at the tool. Set *Velocity Scaling*, then press **Plan** (preview) or **Plan & Execute**.
- **Mouse in RViz 3D view:** left-drag rotates, middle-drag (or Shift + left) pans, the wheel zooms. **Mouse in Gazebo:** left-drag pans, right-drag or wheel zooms, Shift + left-drag rotates.
- **Gazebo** aims its camera at the arm about 12 s after start. If the robot is invisible or the window is black in WSL, start it with `software_render:=true`. Links also collide with each other in the physics (`self_collide`).

## MoveIt Setup Assistant (`ferro_moveit_msa`)

A standard Setup Assistant package for the arm plus the 2-finger gripper:

```bash
ros2 launch ferro_moveit_msa setup_assistant.launch.py   # opens it in the MoveIt Setup Assistant
ros2 launch ferro_moveit_msa demo.launch.py              # standard MoveIt demo: RViz + MotionPlanning, mock controllers
```

- In the Setup Assistant, choose **Edit Existing MoveIt Configuration Package** and pick `~/ferro_jazzy_ws/src/ferro_moveit_msa`. You can then change groups, poses, end effectors, the collision matrix, planners and controllers.
- **Generate Package** writes the changes back into that folder. Afterwards run `cd ~/ferro_jazzy_ws && colcon build --packages-select ferro_moveit_msa`.
- The robot model is read from `ferro_description` (`urdf/ferro.urdf.xacro`, args `ee:=gripper_2f ros2_control_mode:=none`), so mesh and kinematic fixes reach both MoveIt packages.
- For a different tool, change `xacro_args` in `.setup_assistant` (for example `ee:=gripper_3f`), then rebuild the groups in the Setup Assistant.
- `ferro_moveit_config` (the one the mock, Gazebo, real and Isaac bringups use) stays as is. Copy any group, pose or collision-matrix change from `config/ferro.srdf` into `ferro_moveit_config/config/ferro.srdf.xacro` if you want it there too.

## 1. Install (WSL2 Ubuntu 24.04)

```bash
bash /mnt/c/Users/<you>/Documents/project/FERRO/ferro_jazzy_ws/setup_wsl.sh
```

The script installs ROS 2 Jazzy desktop, MoveIt 2, Gazebo Harmonic, ros2_control and topic_based_ros2_control. It also installs `canalystii` and `pyqtgraph`, then adds a udev rule for the CANalyst-II. Finally it copies the workspace to `~/ferro_jazzy_ws`, builds it and adds the setup lines to `~/.bashrc`. Open a new terminal afterwards.

After you edit files on the Windows side, run the same command again; it re-syncs and rebuilds.

### CANalyst-II inside WSL (once per plug-in)

The adapter has to be handed from Windows to WSL with **usbipd-win**:

```powershell
winget install usbipd                    # once, then re-open PowerShell as Administrator
usbipd list                              # find "04d8:0053" -> BUSID e.g. 2-3
usbipd bind   --busid 2-3                # once
usbipd attach --wsl --busid 2-3          # every time after plugging in / reboot
```

To check it from Ubuntu, run `lsusb | grep 04d8`, then `ros2 run ferro_driver can_doctor`. The doctor is the read-only check from earlier: it tests both channels and all 6 drives and never enables a drive.

While the adapter is attached to WSL, the Windows apps (honpine_control_panel, USB-CAN Tool) cannot open it. Use `usbipd detach --busid 2-3` to give it back to Windows.

## 1b. Joint window (locked limits)

The range each joint may move is set in **one file**: `ferro_description/config/joint_limits.yaml`. Change `lower`/`upper` (rad) there, then run `colcon build`. Every layer reads that table, so a target outside it is refused or capped at the limit:

| layer | what it does at the limit |
|---|---|
| MoveIt (RViz drag, Plan & Execute) | caps the goal at the limit and plans only inside the window |
| SDK / CLI / REST / jog panel | refuses the target with a message |
| ros2_control (`enforce_command_limits: true`) | clamps **every** command, including raw `/arm_controller` topic and action goals |
| real driver | clamps commands 0.001 rad inside the window, and trips (quick stop) past window + 0.02 rad |
| each drive (0x607D) | the window is written into the drive's own software position limit on **Enable**, so the drive refuses to go further even if the PC fails (the log warns if a drive does not support it) |
| Gazebo | the physical end stop sits 0.05 rad outside the window, like a real arm's mechanical stop |

Check all the layers with the robot running (any mode):
```bash
ros2 run ferro_compliance ferro_limits
```

Compliance tests (`ferro_compliance`; report in `~/ferro_reports/`):
```bash
ros2 run ferro_compliance ferro_compliance                 # static checks, the arm does not move
ros2 run ferro_compliance ferro_compliance --motion        # + small test moves (limits, speed, stop)
ros2 run ferro_compliance ferro_compliance --motion --real-motion   # real arm: also drives joint_6 into its limit
```

Standard-based tests included:
- ISO 10218-1 reduced speed: TCP ≤ 250 mm/s at the teach speed.
- ISO/TS 15066 Annex A PFL speed limits per body region.
- ISO 10218-1 / IEC 60204-1 e-stop: category, stopping time and distance per joint.

Options and limits are in `src/ferro_compliance/README.md`, which also shows how to add a test. They support the risk assessment; they are not a certification.

## 1c. First motion on an arm with unknown limits (session window)

Use this procedure when the arm's real limits and stopping points are not known yet. Every joint may move only within **its captured pose ± 20°**, planned at no more than **5°/s**. Nothing moves until you type `y`.

```bash
ros2 run ferro_driver can_doctor                                   # read-only: do all 6 drives answer?
ros2 launch ferro_bringup real.launch.py monitor:=true jog:=false  # read-only view, do NOT enable
ros2 run ferro_driver ferro_session capture                        # 2nd terminal: pose -> ~/.ros/ferro_session_limits.yaml
# Ctrl+C the launch, then start the session (all layers use the window):
ros2 launch ferro_bringup real.launch.py monitor:=true jog:=false \
     limits_file:=$HOME/.ros/ferro_session_limits.yaml require_calibration:=false
ros2 run ferro_compliance ferro_limits --limits-file ~/.ros/ferro_session_limits.yaml   # all PASS?
ros2 run ferro_driver ferro_session step                           # e = enable, "2 +3" = J2 +3 deg, y = go
```

- `capture` options: `--deg 20` (window half-width) and `--vel-deg 5`.
- `step` options: `--max-step 5`.
- Ctrl+C during a move does a quick stop and disables all drives.
- In RViz, choose the **Pilz PTP** planner for joint moves.
- Without calibration the RViz model shows raw encoder angles. The window is still correct because it is relative to the reading, but MoveIt's floor and self-collision checks are not reliable until you calibrate.
- Capture again after `calibrate_zero`, or after moving the arm by any other means.

**Bringing joints to zero.** `ferro_session capture --toward-zero` widens each window so it also covers the path to that joint's **nearest** zero. The nearest zero is a multiple of 360°, so J3 at −238.6° goes to −360°, not the long way round to 0°. After relaunching the session with that window, run `ros2 run ferro_driver ferro_zero_panel`. Each joint gets −, + and "toward 0" buttons that move at most 5° per click, at 1–5°/s, one joint at a time. The panel also has Enable, Disable, Stop and E-STOP buttons.

## 2. Real robot – first run (do this in order)

1. **Check CAN**: run `ros2 run ferro_driver can_doctor`. All 6 drives should be OK, with no faults.
2. **Calibrate zero, once.** The URDF zero pose is the arm standing **straight up**, with every joint at 0, like the picture in `display.launch.py`.
   - Jog each joint to that pose with the Windows control panel, or move it by hand with the brakes released.
   - Then start the driver: `ros2 launch ferro_bringup real.launch.py monitor:=true`.
   - Press **Calibrate 0…** in the monitor, or run `ros2 service call /ferro_driver/calibrate_zero std_srvs/srv/Trigger`.
   - The offsets are saved in `~/.ros/ferro_calibration.yaml`.
   - If you'd rather calibrate in a different known pose, set `calibration_pose` in `ferro_driver/config/ferro_driver.yaml`.
   - Until the arm is calibrated, motion is blocked.
3. **Check the directions.**
   - Press **Enable all**.
   - In RViz, set *Velocity/Accel scaling* to **0.05** and plan a small move (±10°) on one joint at a time.
   - The real arm must turn the same way as the RViz model. If a joint turns the wrong way, set `direction: -1` for it in `ferro_driver.yaml`, then calibrate again.
4. **Gear ratio.** All joints default to 101 (HTS-32-101 / HTS-17-101). Only motor 1 was verified, via P0.09. If a joint moves the wrong amount, fix `ratio` for that joint.

### Enabling and the safety behaviour

- The driver always starts **disabled**. **Enable all** (or `/ferro_driver/enable`) does the following:
  - fault check;
  - Profile-Position mode with target = current position;
  - enable;
  - a 1 s sag check;
  - restarts `arm_controller`, so it holds the **current** pose;
  - only then accepts motion.
- Any trip sends a quick stop and disables **all** joints. Trips are:
  - a drive fault;
  - a drive leaving Operation Enabled;
  - following error > 0.35 rad;
  - over-speed (> 1.3 × the joint limit);
  - leaving the soft limits;
  - lost CAN communication;
  - a command jump (a stale target after re-enable is rejected).
- Services under `/ferro_driver/`: `enable`, `disable`, `stop`, `fault_reset` and `calibrate_zero`. All use the type `std_srvs/srv/Trigger`.
- If MoveIt sends a plan while the arm is disabled, the arm does not move and the trajectory aborts. That is expected.

Motion streams with SDO in Profile-Position "change immediately" mode, as a velocity loop: feed-forward plus position correction, with a braking-distance lookahead. Each drive has its own thread, so the six SDO streams run in parallel. On simulated drives this gave about 150 Hz per joint and a 0.016 rad following error at 1 rad/s. On the real adapter, the monitor shows the rate as **CAN loop … Hz**. If you change the wiring (for example all six drives on CAN1), only the `channel`/`node` lines in `ferro_driver.yaml` change.

## 3. Monitor

```bash
ros2 run ferro_monitor ferro_monitor
ros2 run ferro_monitor ferro_monitor --ros-args -p "signals:=[position, velocity, acceleration, jerk, current]" -p window:=30.0
```

You choose which **joints** to show and which **signals** to plot. Each signal gets its own plot on a shared time axis. The signals are:

- position, velocity, acceleration
- deceleration (the braking part of the acceleration)
- jerk
- torque in N·m and in % of rated
- current, DC-bus voltage
- command vs. actual, following error
- temperature

A status table shows the bus/node, CiA-402 state, alarm text (A.xx), torque, current, voltage and following error. There are buttons for STOP, Enable, Disable, Fault reset and Calibrate, plus Pause and CSV export.

- In simulation it uses `/joint_states` and the controller state.
- On the real arm it adds `/ferro_driver/drive_states` (`ferro_msgs/DriveStates`).

## 4. Using it from your own nodes

| topic / action | type |
|---|---|
| `/joint_states` | `sensor_msgs/JointState` (all modes) |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` |
| `/gripper_controller/follow_joint_trajectory` | same, for grippers |
| `/move_action` | `moveit_msgs/action/MoveGroup` (plan + execute) |
| `/ferro_driver/drive_states` | `ferro_msgs/DriveStates` (real arm) |
| `/camera/image`, `/camera/depth_image`, `/camera/points`, `/camera/camera_info` | Gazebo wrist camera |

Examples you can copy:

```bash
ros2 run ferro_bringup ferro_goto.py ready                       # named SRDF pose (zero, ready, pick_low)
ros2 run ferro_bringup ferro_goto.py --joints 0 -0.3 1.2 0 1.57 0 --speed 0.2
ros2 run ferro_bringup ferro_goto.py --joints 0.5 0 1.5 0 -1.57 0 --pipeline pilz_industrial_motion_planner --planner PTP
ros2 run ferro_bringup ferro_goto.py close --group gripper
ros2 run ferro_bringup ferro_scene.py --box fixture 0.6 0 0.1 0.2 0.3 0.2     # add obstacles to MoveIt
```

These are the frames:

- `world` → `base_link` → … → `flange` → `tool0` (ISO flange, z out of the flange).
- `tcp`, when a tool is fitted.
- `camera_link`, `camera_color_optical_frame` and `camera_depth_optical_frame`. These names match the realsense2_camera driver, so a real D435 lines up when started with `ros2 launch realsense2_camera rs_launch.py camera_name:=camera publish_tf:=false`.

## 4b. SDK and API: one interface for every mode

The same calls work in mock, Gazebo, on the real arm and in Isaac Sim. There are four ways in.

**Python SDK** (`ferro_sdk`):

```python
from ferro_sdk import Ferro, Pose
with Ferro() as robot:
    robot.enable()                                   # real arm: arm the driver; simulation: no-op
    robot.move_named("ready", speed=0.3)
    robot.move_pose(0.55, 0.13, 0.35, 3.1416, 0, -1.5708)      # x y z [m], roll pitch yaw [rad]
    robot.move_relative(dz=-0.05, linear=True)       # straight line, world axes (frame="tool" for TCP axes)
    robot.move_path([(x, y, z, qx, qy, qz, qw), ...])  # straight-line Cartesian path
    robot.gripper("close") / robot.gripper(0.66)     # 0 = closed ... 1 = open
    robot.joints(), robot.tcp_pose(), robot.ik(pose), robot.fk(joints)
    robot.add_box("fixture", (0.2, 0.3, 0.1), (0.6, 0, 0.05)); robot.attach_object("part")
    m = robot.move_named("zero", wait=False); robot.stop(); robot.estop()
    robot.execute_joint_trajectory(points, times)    # your own planner / RL policy, no MoveIt
```

- Pose moves solve IK seeded from the **current** joints, then plan in joint space. The arm keeps its configuration, with no random elbow or wrist flips.
- `linear=True` uses Pilz LIN for a true straight line.
- Every motion returns a `Result`, which is truthy on success.

**ROS 2 services and topics**, for any language:

| | type |
|---|---|
| `/ferro/state` | `ferro_msgs/msg/RobotState`: joints, TCP pose, ready, moving, gripper (20 Hz) |
| `/ferro/move_joints` | `ferro_msgs/srv/MoveJoints` |
| `/ferro/move_pose` | `ferro_msgs/srv/MovePose` (free path or `linear`, absolute or `relative`; frame `tcp` for tool axes) |
| `/ferro/move_named` | `ferro_msgs/srv/MoveNamed` |
| `/ferro/gripper` | `ferro_msgs/srv/SetGripper` |
| `/ferro/stop`, `/ferro/estop`, `/ferro/enable`, `/ferro/disable`, `/ferro/fault_reset` | `std_srvs/srv/Trigger` |

**REST / JSON**, for Windows apps, PLC gateways, web pages and LabVIEW, with no ROS needed. Open `http://localhost:8080/` to list the endpoints. From Windows this works because WSL forwards `localhost`.

```bash
curl localhost:8080/api/state
curl -X POST localhost:8080/api/move/named    -d '{"name":"ready","speed":0.4}'
curl -X POST localhost:8080/api/move/relative -d '{"dz":-0.05,"linear":true}'
curl -X POST localhost:8080/api/move/pose     -d '{"x":0.55,"y":0.13,"z":0.35,"roll":3.1416,"pitch":0,"yaw":-1.5708}'
curl -X POST localhost:8080/api/gripper       -d '{"command":"close"}'
curl -X POST localhost:8080/api/stop
```

- Only one motion runs at a time. A second motion request gets HTTP 409 until the first finishes or you call `stop`.
- Errors come back as `{"success": false, "message": ...}`.

**CLI**: `ros2 run ferro_sdk ferro_cli state | named ready | joints ... --deg | pose x y z r p y --deg [--linear] | rel --dz -0.05 | gripper open | ik ... | enable | stop`

The examples are in `ferro_sdk/examples` (installed to `share/ferro_sdk/examples`):

- `hello_ferro.py`: SDK tour.
- `pick_and_place.py`: Gazebo demo that really grasps, lifts and places the red cube.
- `rest_client.py`: plain standard library, runs on Windows.
- `ros_client_node.py`: your own ROS node using the services.
- `ferro_examples_cpp/move_client`: the same from C++.

**RViz on its own** (another PC or display): `ros2 launch ferro_moveit_config moveit.launch.py move_group:=false ee:=gripper_2f`

## 5. End effectors and camera

- The tools are in `ferro_description/urdf/end_effectors/end_effectors.xacro`:
  - 2-finger parallel gripper (85 mm stroke);
  - 3-finger and 4-finger adaptive grippers;
  - welding torch (22° neck, TCP at the wire tip);
  - laser head.
- Each tool has an ISO adapter, mass/inertia, a `tcp` frame and, for grippers, finger joints with a `gripper_controller` and MoveIt `open`/`close` poses.
- **To add your own tool:** copy one macro and give it links and a `tcp` frame. If it has joints, add them to `EE_JOINTS` and `EE_LIMITS` in `ferro.urdf.xacro`, to `EE_JOINTS` in `ferro_moveit_config/launch/moveit.launch.py`, and to the SRDF lists.
- **On the real arm**, gripper joints run on mock hardware until a gripper driver exists. To change that, swap the plugin in `ferro_ee_ros2_control` (`ferro.ros2_control.xacro`).
- **Camera:** `camera:=true` adds a D435-class RGB-D camera on the flange. Its pose relative to `tool0` is set with `camera_xyz`/`camera_rpy`.
- The camera's Gazebo depth rendering needs a GPU. It hung on a GPU-less test machine; on a PC with a GPU (WSLg) it should run. If it hangs, launch without `camera:=true` first to check everything else works.

## 6. Isaac Sim (for RL)

```bash
ros2 run ferro_description export_urdf.py --isaac --ee gripper_2f --camera -o ~/ferro_isaac
```

This writes `ferro.urdf` with its meshes copied beside it, so the folder can be moved to Windows as is. Import it with Isaac's URDF importer: *fix base*, joint drive *position*, stiffness about 1e4 and damping about 1e3.

Add an Action Graph with these nodes:

- On Playback Tick → ROS2 Publish Clock
- ROS2 Publish Joint State on `/isaac_joint_states`
- ROS2 Subscribe Joint State on `/isaac_joint_commands` → Articulation Controller

Then run `ros2 launch ferro_bringup isaac.launch.py`; MoveIt and your nodes work as in the other modes. For pure RL in Isaac Lab, use the exported URDF directly.

## 7. Packages

| package | contents |
|---|---|
| `ferro_description` | URDF/xacro, CAD meshes (visual + convex collision), inertias, limits, ros2_control, Gazebo tags, tools, camera, `export_urdf.py` |
| `ferro_moveit_config` | SRDF (collision matrix), OMPL + Pilz, KDL, limits, RViz (used by every bringup) |
| `ferro_moveit_msa` | MoveIt Setup Assistant package (edit in the Setup Assistant, `demo.launch.py`) |
| `ferro_bringup` | mock / real / isaac launches, `ferro_goto.py`, `ferro_scene.py` |
| `ferro_gazebo` | world (floor + side table + parts), bridge, sim launch |
| `ferro_driver` | `can_bridge` (CANalyst-II CiA-402 driver), `can_doctor`, `ferro_driver.yaml` |
| `ferro_msgs` | `DriveState`, `DriveStates` |
| `ferro_monitor` | live plots + status GUI |
| `ferro_sdk` | Python SDK (`Ferro` class), `ferro_api` node (ROS services + REST), `ferro_cli`, examples |
| `ferro_examples_cpp` | C++ client example |
| `ferro_compliance` | compliance tests + `ferro_limits` (joint-window check), reports in `~/ferro_reports/` |

## Model data (from the STEP file)

- **Visual meshes** are COLLADA (`meshes/visual/*.dae`) using the STEP's own colours: white links, silver joint covers, blue joint rings and dark screws. They are smooth-shaded, so the cylinders look round in RViz and Gazebo. The plain single-colour STL versions are still included; use them with `visual_format:=stl`, for example for tools that dislike DAE.
- **The vendor STEP has no joint actuator bodies**, because the HTS modules are bought-in parts. The six actuator housings (HTS-32: Ø148 × 165.2 mm, HTS-17: Ø91 × 122.8 mm) were added from the catalogue to the visual **and collision** meshes, so MoveIt sees the real outer shape at every joint.

- **Joints:** J1 is z at 162.65 mm above the base plate. J2 is y. Upper arm 595.0 mm. Forearm 571.5 mm. Wrist offsets: d4 131.5, d5 115.0, d6 114.5 mm. These are UR-style DH values.
- **Limits:** J3 ±160°, the others ±360°.
- **Speeds:** J1–J3 120°/s, J4–J6 180°/s.
- **Effort:** start-stop torque, 433 N·m (HTS-32) and 70 N·m (HTS-17).
- **Masses (kg):** base 3.17, shoulder 7.38, upper arm 13.69, forearm 6.54, wrist1 2.16, wrist2 2.16, wrist3 0.91, total 36.0. Each is the CAD volume at the measured structure density plus the actuator module masses.
