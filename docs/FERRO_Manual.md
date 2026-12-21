---
title: FERRO Robotic Arm – Technical Manual
subtitle: Ferro 14R-12P-CAN on ROS 2 Jazzy – nodes, interfaces, CAN communication, SDK and operation
version: 1.0 – November 2026
author: Akshay Kangude
---

# 1. About this manual

This manual describes the **FERRO** software stack for the **Ferro 14R-12P-CAN** six-axis collaborative arm. It is written for three readers:

- **Operators** who start the system, jog the arm and run programs (chapters 3, 4, 10, 15).
- **Integrators** who connect PLCs, PCs, vision or their own ROS nodes (chapters 8, 9, 11, 12).
- **Developers and service engineers** who change the driver, the CAN set-up or the robot model (chapters 5, 6, 7, 13, 14).

Conventions used throughout:

| item | convention |
|---|---|
| angles in ROS / SDK | radians, unless a field or flag says degrees (`--deg`, `"deg": true`, `*_deg`) |
| angles in files the operator edits | degrees (`joint_offsets.yaml`) or radians (`*_limits.yaml`), as stated in each file |
| lengths | metres in ROS; millimetres only on the web jog page and in drawings |
| joint names | `joint_1` … `joint_6`, also written J1 … J6 |
| CAN numbers | hexadecimal with `0x` prefix; object dictionary entries as `index:sub`, e.g. `0x607D:01` |
| zero pose | all joints 0° = arm standing straight up (figure 5-1) |

> **Safety first.** The Ferro 14R-12P-CAN is an industrial robot. Read chapter 2 before any motion on the real arm. Software limits, guards and collision checks in this stack reduce risk; they do not replace a risk assessment, a hard-wired emergency stop or a safety-rated controller.

# 2. Safety

## 2.1 Rules for every session

1. A **hard-wired emergency stop** that removes drive power must be within reach of the person at the arm. The software E-STOP (quick stop + disable over CAN) is an additional function, not a replacement.
2. Keep the cell clear while the drives are enabled. Watch the **arm**, not the screen.
3. Start every new installation, every new tool and every change of calibration, offsets or directions at **low speed** (≤ 10 °/s, the default in `full_range_limits.yaml`) and with **small steps** (≤ 5°).
4. After changing `joint_offsets.yaml` (offsets or directions), jog every joint by +2° once and confirm the real joint and the RViz model turn the **same way**.
5. Never command motion from the `display.launch.py` slider window: it is a viewer with no collision check.
6. Use **"direct"** moves (monitor jog box, zero panel) only when you can see the whole arm: they bypass MoveIt collision checking.

## 2.2 Protective layers built into the software

| layer | where | what it does |
|---|---|---|
| joint window | URDF / MoveIt / ros2_control / driver / drive `0x607D` | every target outside the window is refused, capped or clamped; the window is written into each drive's own software position limit on Enable |
| speed cap | `planning_velocity` in the limits file, driver over-speed trip | MoveIt plans at ≤ planning velocity; the driver trips at 1.3 × planning velocity + 0.05 rad/s |
| self-collision + scene | MoveIt | all link pairs except neighbours, floor (z = 0), user objects |
| motion guard | `ferro_sdk.guard` (SDK, API, monitor) | joint range correction, singularity detection, straight-line fallback (chapter 10) |
| plan watch | `ferro_plan_watch` | checks every plan, also those made in RViz, and warns |
| driver safety trips | `can_bridge` | quick stop + disable **all** joints on fault, following error, over-speed, limit, CAN loss, command jump (chapter 6.9) |
| enable sequence | `can_bridge` | fault check, target = current position, 1 s sag check, controller restart so it holds the current pose |

## 2.3 Stop functions

| function | how | effect |
|---|---|---|
| **Stop move** | monitor jog `stop`, web page *Stop move*, `/ferro/stop`, `POST /api/stop`, Space key (keyboard jog) | cancels the running trajectory; drives stay enabled and hold position |
| **STOP / E-STOP (software)** | monitor *STOP*, web page *E-STOP*, `/ferro_driver/stop`, `/ferro/estop`, `POST /api/estop` | controlword `0x0002` (quick stop) then `0x0000` (disable voltage) to all six nodes as raw frames, without waiting for SDO replies |
| **Disable** | *Disable all*, `/ferro_driver/disable` | controlled `0x0006` then `0x0000`; brakes engage |
| **Hard-wired E-stop** | cabinet / pendant button | removes power – always available |

# 3. System overview

![Figure 3-1 – FERRO software architecture](images/architecture.png)

One robot description drives every back-end with the same controllers, MoveIt configuration, SDK and tools:

| mode | start command | hardware back-end |
|---|---|---|
| view only | `ros2 launch ferro_description display.launch.py` | none (sliders, RViz) |
| mock | `ros2 launch ferro_bringup mock.launch.py monitor:=true` | `mock_components/GenericSystem` |
| Gazebo | `ros2 launch ferro_gazebo sim.launch.py` | Gazebo Harmonic physics |
| real arm | `ros2 launch ferro_bringup real.launch.py monitor:=true` | `can_bridge` + CANalyst-II |
| real stack, no arm | `ros2 launch ferro_bringup real.launch.py transport:=sim monitor:=true` | `can_bridge` with simulated CiA-402 drives |
| Isaac Sim | `ros2 launch ferro_bringup isaac.launch.py` | Isaac Sim via `/isaac_joint_states` / `/isaac_joint_commands` |

## 3.1 Hardware

| item | value |
|---|---|
| robot | Ferro 14R-12P-CAN, 6 revolute joints, mass 36.0 kg (catalogue weight, matched by the URDF inertias) |
| joints 1–3 | HTS-32-101 hollow-shaft modules, gear ratio 101, rated torque 281 N·m, start/stop torque 433 N·m, 120 °/s |
| joints 4–6 | HTS-17-101 modules, gear ratio 101, rated torque 51 N·m, start/stop torque 70 N·m, 180 °/s |
| encoder | 131 072 counts per motor revolution (17 bit), position read from `0x6064` |
| drive firmware (seen on the bench) | device name "APOLLO DRIVE", HW 1.05, SW 1.050 |
| fieldbus | CANopen CiA-301 / CiA-402, 1 Mbit/s, two buses |
| PC interface | CANalyst-II USB-CAN adapter (USB ID `04d8:0053`), two channels |
| reach (model) | ≈ 1.28 m from the J2 axis to the flange along the arm (0.595 + 0.5715 + 0.115 m) |
| payload | see the Ferro 14R-12P-CAN datasheet for the rated payload of the Ferro 14R-12P-CAN |

## 3.2 Software

| item | version / value |
|---|---|
| OS | Windows 11 + WSL2 Ubuntu 24.04 (native Ubuntu 24.04 also works) |
| ROS | ROS 2 Jazzy, `rmw_cyclonedds_cpp` |
| motion planning | MoveIt 2 (OMPL RRTConnect, Pilz PTP/LIN/CIRC), KDL kinematics |
| control | ros2_control 200 Hz, `JointTrajectoryController`, `topic_based_ros2_control` for the real arm |
| simulation | Gazebo Harmonic, Isaac Sim (URDF export) |
| languages | Python 3.12 (driver, SDK, tools), C++ example client |

# 4. Installation and start-up

## 4.1 Install (WSL2 Ubuntu 24.04)

```bash
bash /mnt/c/Users/<you>/Documents/project/FERRO/ferro_jazzy_ws/setup_wsl.sh
```

The script installs ROS 2 Jazzy desktop, MoveIt 2, Gazebo Harmonic, ros2_control, `topic_based_ros2_control`, `canalystii`, `pyusb` and `pyqtgraph`, adds a udev rule for the CANalyst-II, copies the workspace to `~/ferro_jazzy_ws`, builds it and adds the setup lines to `~/.bashrc`. Run it again after editing files on the Windows side; the run script `1_update_build` does the same re-sync + build without re-installing packages.

## 4.2 Hand the CANalyst-II to WSL (every plug-in / reboot)

In a PowerShell window started **as Administrator**:

```powershell
winget install usbipd                 # once
usbipd list                           # find 04d8:0053 -> BUSID, e.g. 2-1
usbipd bind --busid 2-1 --force       # once (--force if another USB filter driver is installed)
usbipd attach --wsl --busid 2-1       # every time after plugging in or rebooting
```

Check from Ubuntu with `lsusb | grep 04d8` and the read-only `ros2 run ferro_driver can_doctor`. While the adapter is attached to WSL, Windows tools (drive control panel, USB-CAN Tool) cannot open it; `usbipd detach --busid 2-1` gives it back.

## 4.3 One-click run scripts (Windows)

All scripts are in `ferro_jazzy_ws\run\`. Each `.bat` opens a console that runs the matching `.sh` inside WSL (`env.sh` sources ROS, selects CycloneDDS and writes logs to `run\logs\`).

| script | purpose | moves the arm? |
|---|---|---|
| `0_stop_all` | disable the drives, then stop every FERRO process | no |
| `1_update_build` | copy the Windows workspace into WSL and `colcon build` | no |
| `2_view` | real arm, read-only view (drives stay disabled) | no |
| `3_capture`, `3b…3e` | capture a session window around the current pose (± 20°, ± 45°, ± 180°, custom, toward zero) | no |
| `4_session` | **real arm**: full joint range, offsets, self-collision, plan guard, monitor + jog box | only on command |
| `5_check` | check every layer of the joint window (`ferro_limits`) | no |
| `6_step` | interactive joint-by-joint stepping in a terminal (`ferro_session step`) | only after `y` |
| `7_status` | one-shot status of driver, controllers and joints | no |
| `8_stop_my_view` | stop only a view started by these scripts | no |
| `9_diag` | CAN and ROS diagnostics | no |
| `10_zero_panel` | joint-to-zero panel (needs a session window) | only on command |
| `11_collision_off` | switch MoveIt collision checking off in the running session (until restart) | no |
| `12_goal_examples` | terminal with ready-to-copy goal commands (topics, CLI, REST) | no |
| `13_sim_monitor` | **simulation**: mock arm + MoveIt + RViz + monitor with jog box | simulated only |
| `14_sim_selftest` | automatic test of the jog box in simulation (writes `logs\14_sim_selftest.log`) | simulated only |
| `ferro_jog.html` | browser jog page (open in Edge/Chrome while a session runs) | only on command |

## 4.4 First start on a new PC – checklist

1. `setup_wsl.sh` finished without errors.
2. `usbipd attach` done; `can_doctor` shows all six drives *OK*, no faults.
3. `joint_offsets.yaml` and `full_range_limits.yaml` are present in the workspace root.
4. `13_sim_monitor` and `14_sim_selftest` pass (proves ROS, MoveIt and the tools without the arm).
5. `2_view`: the RViz model matches the real arm pose. If not, see chapter 5.3.
6. `4_session` → *Enable all* → jog each joint +2° / −2° at 5 °/s and compare directions with RViz.

# 5. Kinematics, frames and the zero pose

## 5.1 Kinematic model

![Figure 5-1 – Zero pose and joint axes](images/pose_zero_axes.png)

The model was measured from the vendor STEP file (joint axes from cylindrical faces) and matches the arm drawing to 0.01 mm. In the zero pose the arm stands straight up.

| joint | parent → child | origin xyz [m] (in parent frame, zero pose) | axis | range | max speed |
|---|---|---|---|---|---|
| J1 | base_link → shoulder_link | (0, 0, 0.16265) | z | ± 360° | 120 °/s |
| J2 | shoulder_link → upper_arm_link | (0, 0, 0) | y | ± 360° | 120 °/s |
| J3 | upper_arm_link → forearm_link | (0, 0, 0.595) | y | ± 160° | 120 °/s |
| J4 | forearm_link → wrist_1_link | (0, 0, 0.5715) | y | ± 360° | 180 °/s |
| J5 | wrist_1_link → wrist_2_link | (0, 0.1315, 0) | z | ± 360° | 180 °/s |
| J6 | wrist_2_link → wrist_3_link | (0, 0, 0.115) | y | ± 360° | 180 °/s |
| flange | wrist_3_link → flange | (0, 0.1145, 0), z out of the flange face (Ø 66 h7, 6 × M6 on Ø 50) | – | – | – |

Equivalent UR-style DH parameters: d1 = 0.16265, a2 = 0.595, a3 = 0.5715, d4 = 0.1315, d5 = 0.115, d6 = 0.1145 m.

Link masses (kg): base 3.17, shoulder 7.38, upper arm 13.69, forearm 6.54, wrist 1 2.16, wrist 2 2.16, wrist 3 0.91; total 36.0 kg. Full inertia tensors are in `ferro_description/config/physical_parameters.yaml`.

## 5.2 Frames

| frame | meaning |
|---|---|
| `world` | cell frame; the arm is mounted with `mount_xyz` / `mount_rpy` (default identity) |
| `base_link` | robot base, z up, on the base plate |
| `shoulder_link` … `wrist_3_link` | link frames, rotate with J1 … J6 |
| `flange` / `tool0` | ISO flange, z out of the flange face; end effectors attach to `tool0` |
| `tcp` | tool centre point, present when a tool is fitted (`ee:=…`) |
| `camera_link`, `camera_color_optical_frame`, `camera_depth_optical_frame` | wrist camera (`camera:=true`), names compatible with `realsense2_camera` |

Positive joint rotation follows the right-hand rule about the axis shown in figure 5-1.

## 5.3 Joint offsets and direction flips (real arm only)

The drives report raw encoder angles. If the arm stands in the zero pose but RViz shows a different angle, or a joint turns the opposite way in RViz, correct it in **one file**: `joint_offsets.yaml` in the workspace root (passed to the driver by `4_session` and `2_view`).

```yaml
# shown angle = flip * (encoder angle + offset)        offsets in DEGREES
joint_1: 0.0
joint_2: 0.0
joint_3: 90.0
joint_4: 0.0
joint_5: -90.0
joint_6: 0.0
directions:          # 1 = as is, -1 = flip (real arm and RViz turned opposite ways)
  joint_1: 1
  joint_2: 1
  joint_3: 1
  joint_4: 1
  joint_5: 1
  joint_6: 1
```

![Figure 5-2 – The same arm pose before and after the offsets](images/offsets_before_after.png)

How it works inside `can_bridge`:

- reading: `angle = flip × (dir × (counts − zero_offset) / cpr + offset)`
- command: `counts = zero_offset + dir × (flip × angle − offset) × cpr`
- `cpr = 131072 × ratio / 2π` counts per joint radian (ratio 101 → 2 106 916 counts/rad, 36 773 counts/°).

Because the correction happens in the driver, every other layer – RViz, MoveIt, limits, the monitor, the SDK, the REST API and the drive soft limit `0x607D` – works in the corrected angles. Simulation does not read this file (simulated angles are model angles). To find an offset: put the arm in the zero pose, read the joint angle *a* in RViz and enter `−a`. After any change: save, `0_stop_all`, `4_session`; no rebuild.

Alternative: `calibrate_zero` (monitor *Calibrate 0…* or `/ferro_driver/calibrate_zero`) stores the current encoder counts as the zero pose in `~/.ros/ferro_calibration.yaml`. Use either calibration or offsets; both are consistent with each other.

## 5.4 Named poses

| name | J1…J6 [rad] | use |
|---|---|---|
| `zero` | 0, 0, 0, 0, 0, 0 | calibration / transport pose (singular – see chapter 10) |
| `ready` | 0, −0.17, 2.06, −0.31, −1.5708, 0 | start pose for work |
| `pick_low` | 0, 0.08, 2.18, −0.68, −1.5708, 0 | TCP 12 cm above the floor, 0.6 m in front |
| `now` (monitor preset) | 0, 0, −90°, 0, +90°, 0 | the bent elbow / wrist pose shown in figure 5-3 |

![Figure 5-3 – "now" preset](images/pose_now.png)

# 6. CAN communication (real arm)

## 6.1 Bus topology

![Figure 6-1 – CAN topology](images/can_topology.png)

| bus | CANalyst channel | bit rate | nodes | joints |
|---|---|---|---|---|
| CAN1 | 0 | 1 Mbit/s | 1, 2, 3 | J1, J2, J3 (HTS-32) |
| CAN1 | 0 | 1 Mbit/s | 4, 5, 6 | J4, J5, J6 (HTS-17) - same bus |

Each bus needs 120 Ω termination at both ends. Any other wiring (for example all six nodes on CAN1) is supported by changing only `channel` / `node` per joint in `ferro_driver.yaml`; bit rates are `bitrate_can1` / `bitrate_can2`.

## 6.2 CAN identifiers (CiA-301 pre-defined connection set)

| COB-ID | direction | service | use in FERRO |
|---|---|---|---|
| `0x000` | PC → all | NMT | `can_doctor`: reset communication `0x82`, pre-operational `0x80`, start `0x01` |
| `0x080 + node` | drive → PC | EMCY | logged by the bus reader (code, time) |
| `0x600 + node` | PC → drive | SDO request | every read / write, also raw quick-stop frames |
| `0x580 + node` | drive → PC | SDO response | matched by index / sub-index |
| `0x700 + node` | drive → PC | heartbeat / boot-up | node state (`0x00` boot-up, `0x04` stopped, `0x05` operational, `0x7F` pre-operational); period from `0x1017` (1000 ms) |

FERRO uses **expedited SDO only** (no PDO mapping), one SDO client per node with its own lock, 50 ms timeout and one retry in the motion loop (250 ms for service calls). Command specifiers: read `0x40`; write 1/2/4 bytes `0x2F` / `0x2B` / `0x23`; write acknowledge `0x60`; abort `0x80` (abort code in bytes 4–7).

Example – raw quick stop to node 4: COB-ID `0x604`, data `2B 40 60 00 02 00 00 00` (write `0x6040:00` = `0x0002`).

## 6.3 Object dictionary used by FERRO

| index:sub | name | type | unit / scaling | access by FERRO |
|---|---|---|---|---|
| `0x1000:00` | device type | u32 | `0x00020192` = CiA-402 servo | read (doctor) |
| `0x1001:00` | error register | u8 | bit field | read (doctor) |
| `0x1008:00` / `0x1009:00` / `0x100A:00` | device name / HW / SW version | string | segmented SDO | read (doctor) |
| `0x1017:00` | producer heartbeat time | u16 | ms | read (doctor) |
| `0x1018:01…04` | identity: vendor, product, revision, serial | u32 | – | read (doctor) |
| `0x603F:00` | error code | u16 | low byte = alarm number (table 6.8) | read every 7th cycle, on enable and on fault reset |
| `0x6040:00` | controlword | u16 | table 6.5 | write (enable, set-point, stop) |
| `0x6041:00` | statusword | u16 | table 6.4 | read every cycle |
| `0x6060:00` | modes of operation | i8 | 1 = Profile Position | write 1 on enable |
| `0x6061:00` | modes of operation display | i8 | – | read on enable (must be 1), round-robin |
| `0x6064:00` | position actual value | i32 | encoder counts, motor side | read every cycle |
| `0x6069:00` / `0x606C:00` | velocity actual | i32 | 0.1 rpm, motor side | read (doctor) |
| `0x6072:00` | max torque | u16 | 0.1 % rated | read (doctor) |
| `0x6077:00` | torque actual | i16 | 0.1 % rated | round-robin → `torque_percent`, `torque` |
| `0x6078:00` | current actual | i16 | 0.1 % rated (`current_scale` 0.1) | round-robin → `current` |
| `0x6079:00` | DC link voltage | u32 | mV | round-robin → `dc_voltage` |
| `0x607A:00` | target position | i32 | counts | written every motion cycle |
| `0x607D:01` / `0x607D:02` | software position limit min / max | i32 | counts | written on Enable = joint window ± 2 × `limit_margin` (`drive_soft_limits: true`) |
| `0x607F:00` | max profile velocity | u32 | 0.1 rpm | read (doctor) |
| `0x6081:00` | profile velocity | u32 | 0.1 rpm motor (`speed_unit: "0.1rpm"`, bench-verified) | written on enable and when the wanted speed changes > 10 % |
| `0x6083:00` / `0x6084:00` | profile acceleration / deceleration | u32 | 0.1 rpm/s motor | written on enable from `max_acceleration` |

Speed conversion: `raw = |ω_joint [rad/s]| × 60 / 2π × ratio × 10`. Example: 10 °/s at the joint = 0.1745 rad/s → 168.3 rpm motor → `0x6081` = 1683.

Position conversion: `counts = zero_offset + dir × angle × 131072 × ratio / 2π` (offsets and flips in chapter 5.3).

## 6.4 Statusword decoding (`0x6041`)

| mask | value | state shown by FERRO |
|---|---|---|
| `0x4F` | `0x00` | not ready |
| `0x4F` | `0x40` | disabled (switch on disabled) |
| `0x6F` | `0x21` | ready (ready to switch on) |
| `0x6F` | `0x23` | switched on |
| `0x6F` | `0x27` | **ENABLED** (operation enabled) |
| `0x6F` | `0x07` | quick stop active |
| `0x4F` | `0x0F` | fault reaction active |
| `0x4F` | `0x08` | **FAULT** |

Other bits used: bit 3 fault, bit 10 target reached, bit 12 set-point acknowledge.

## 6.5 Controlword values written (`0x6040`)

| value | meaning | when |
|---|---|---|
| `0x0006` | shutdown → ready to switch on | enable step 1, disable step 1 |
| `0x0007` | switch on | enable step 2 |
| `0x000F` | enable operation | enable step 3 |
| `0x002F` | enable + absolute + *change set immediately* (bit 5), new set-point bit low | after enable; first half of each set-point handshake |
| `0x003F` | as above with *new set-point* (bit 4) high | every new target `0x607A` |
| `0x0002` | quick stop | trip / STOP / E-STOP (raw frame) |
| `0x0000` | disable voltage | after quick stop, end of disable, enable abort |
| `0x0080` | fault reset (rising edge, sent as `0x00` → `0x80` → `0x00`) | `fault_reset` service |

![Figure 6-2 – CiA-402 state machine as used by FERRO](images/cia402_state_machine.png)

## 6.6 Enable sequence (`/ferro_driver/enable`)

For each joint, in order:

1. Read `0x6041`; if FAULT → refuse ("call fault_reset").
2. Read `0x6064`; convert to an angle; refuse if outside the joint window + `limit_margin` (wrong calibration / offsets).
3. If `drive_soft_limits`: write `0x607D:01/02` and read them back (warns if the drive does not support it).
4. Write `0x6060 = 1` (Profile Position) and verify `0x6061`.
5. Write `0x607A` = current counts (target = here, no jump).
6. Write `0x6081` (5 % of max speed), `0x6083` / `0x6084` (from `max_acceleration`).
7. Controlword `0x06` → `0x07` → `0x0F`, waiting ≤ 1 s for each state; then `0x2F`.

Then for all joints: 1 s **sag check** (no joint may move > 0.01 rad), **restart `arm_controller`** so it holds the current pose, then **arm** (accept motion). Any failure disables everything.

## 6.7 Motion streaming

ros2_control (200 Hz) writes position commands to `/ferro_hw/joint_commands`. One thread per CAN channel runs this cycle for each of its joints:

1. Drop the new-set-point bit raised last cycle (`0x6040 = 0x2F`).
2. Read `0x6041` (status) and `0x6064` (position); compute velocity over a ≥ 40 ms window.
3. Run the safety checks (chapter 6.9).
4. Profile Position is used as a **velocity loop**: wanted velocity = command velocity (feed-forward) + `position_gain` × error, limited to `max_velocity`; target = command + velocity × (`lookahead` + one measured cycle) + braking distance; profile velocity = |wanted| × `velocity_gain`.
5. Write `0x6081` (if changed > 10 %), `0x607A` (target counts), `0x6040 = 0x3F` (new set-point, change immediately).
6. Round-robin one extra object per cycle: `0x603F`, `0x6077`, `0x6078`, `0x6061`, `0x6079`.

The measured loop rate is shown in the monitor as *CAN loop … Hz* and published in `DriveStates.loop_hz`. With simulated drives the loop reached ≈ 150 Hz per joint and 0.016 rad following error at 1 rad/s.

## 6.8 Drive alarm codes (`0x603F`, low byte)

| code | text | code | text |
|---|---|---|---|
| A.03 | over-speed | A.18 | over-temperature |
| A.04 | overload | A.49 | motor encoder |
| A.05 | position deviation | A.50 | output encoder |
| A.06 | following error | A.66 | CAN communication |
| A.12 | over-current | A.67 | heartbeat timeout |
| A.13 / A.15 | over-voltage | A.68 | SYNC too early |
| A.14 | under-voltage | A.69 | SYNC timeout |
| | | A.132 | IP step |

The monitor table shows the decoded text; `fault_reset` clears latched alarms when the cause is gone.

## 6.9 Driver safety trips

Any trip sends quick stop + disable to **all six** joints and sets `DriveStates.message` to `STOP: <reason>`.

| trip | parameter | default |
|---|---|---|
| drive fault or drive leaves *Operation enabled* | – | – |
| following error (command − actual) | `following_error_limit` | 0.35 rad |
| over-speed | `overspeed_factor` × joint max velocity (planning velocity when a limits file sets it) | 1.3 |
| position outside window + margin | `limit_margin` | 0.02 rad |
| CAN communication lost | `comm_loss_cycles` missed cycles | 4 |
| command jump (stale command after re-enable) | `command_jump_limit` | 0.08 rad |
| shutdown of the driver while armed | – | – |

# 7. Packages

| package | type | contents |
|---|---|---|
| `ferro_description` | ament_cmake | URDF/xacro, CAD meshes (DAE visual, STL, convex collision), inertias, limits, ros2_control, Gazebo tags, end effectors, wrist camera, `export_urdf.py`, `joint_axes.py` |
| `ferro_moveit_config` | ament_cmake | SRDF (collision matrix, groups, named poses), OMPL + Pilz, KDL, joint limits, RViz config, `moveit.launch.py` |
| `ferro_moveit_msa` | ament_cmake | MoveIt Setup Assistant package (edit in the Setup Assistant, `demo.launch.py`) |
| `ferro_bringup` | ament_cmake | `mock` / `real` / `isaac` launches, `ferro_common.py`, `ferro_goto.py`, `ferro_scene.py`, `ferro_collision_off.py` |
| `ferro_gazebo` | ament_cmake | world (floor, side table, parts), ros_gz bridge, `sim.launch.py` |
| `ferro_driver` | ament_python | `can_bridge`, `can_doctor`, `ferro_session`, `ferro_zero_panel`, `canopen_io` (SDO engine + simulated drives) |
| `ferro_msgs` | ament_cmake | `DriveState`, `DriveStates`, `RobotState`, `MoveJoints`, `MovePose`, `MoveNamed`, `SetGripper` |
| `ferro_monitor` | ament_python | `ferro_monitor` (plots, status table, jog box) |
| `ferro_sdk` | ament_python | `Ferro` Python SDK, `guard`, `ferro_api`, `ferro_cli`, `ferro_jog`, `ferro_plan_watch`, examples |
| `ferro_examples_cpp` | ament_cmake | C++ client (`move_client`) |
| `ferro_compliance` | ament_python | `ferro_compliance` test runner, `ferro_limits`, ISO 10218 / ISO TS 15066 based checks |

# 8. Node reference

Each node is listed with its executable, purpose and ROS interfaces. "pub" = publishes, "sub" = subscribes, "srv" = service server, "act" = action client/server.

## 8.1 `can_bridge` (package `ferro_driver`) – real-arm driver

`ros2 run ferro_driver can_bridge` (started by `real.launch.py` as node `ferro_driver`)

| interface | name | type |
|---|---|---|
| sub | `/ferro_hw/joint_commands` | `sensor_msgs/JointState` (position, rad) |
| pub | `/ferro_hw/joint_states` | `sensor_msgs/JointState` (rad, rad/s, N·m) at `publish_rate` 100 Hz |
| pub | `/ferro_driver/drive_states` | `ferro_msgs/DriveStates` |
| srv | `/ferro_driver/enable` | `std_srvs/Trigger` – sequence in 6.6 |
| srv | `/ferro_driver/disable` | `std_srvs/Trigger` – controlled disable, brakes engage |
| srv | `/ferro_driver/stop` | `std_srvs/Trigger` – quick stop + disable all |
| srv | `/ferro_driver/fault_reset` | `std_srvs/Trigger` – only while disabled |
| srv | `/ferro_driver/calibrate_zero` | `std_srvs/Trigger` – store counts of `calibration_pose` |
| client | `/controller_manager/switch_controller` | restarts `arm_controller` on enable |

Main parameters (`ferro_driver/config/ferro_driver.yaml`):

| parameter | default | meaning |
|---|---|---|
| `transport` | `canalyst` | `canalyst` or `sim` (simulated drives) |
| `bitrate_can1`, `bitrate_can2` | 1000000 | bit rate per channel |
| `speed_unit` | `0.1rpm` | unit of `0x6081` / `0x6083` |
| `publish_rate` | 100.0 | Hz of `/ferro_hw/joint_states` |
| `following_error_limit`, `overspeed_factor`, `command_jump_limit`, `limit_margin`, `comm_loss_cycles` | 0.35, 1.3, 0.08, 0.02, 4 | safety trips (6.9) |
| `edge_margin` | 0.001 rad | commands held this far inside the window |
| `limits_file` | "" | joint window file ("" = master table `joint_limits.yaml`) |
| `offsets_file` | "" | joint offsets / directions ("" = `~/.ros/ferro_joint_offsets.yaml` if present) |
| `drive_soft_limits` | true | write the window into `0x607D` on enable |
| `position_gain`, `velocity_gain`, `lookahead`, `settle_band`, `min_profile_velocity_fraction` | 4.0, 1.05, 0.02 s, 0.01 rad, 0.05 | streaming loop (6.7) |
| `controllers_to_restart` | `[arm_controller]` | restarted on enable |
| `calibration_file`, `calibration_pose`, `require_calibration` | `~/.ros/ferro_calibration.yaml`, zeros, true | zero calibration |
| `joint_N` | channel, node, ratio, direction, lower, upper, max_velocity, max_acceleration, rated_torque | per-joint wiring and data |

## 8.2 `can_doctor` (package `ferro_driver`) – CAN diagnosis

`ros2 run ferro_driver can_doctor [--expect "1:1,2,3,4,5,6"] [--ratios "1:101"] [--no-reset]`

Read-only: never writes a controlword. Per channel it searches the bit rate, discovers nodes (heartbeats, NMT boot-ups, SDO sweep 1…127), compares expected and found nodes, tries SDO variants, runs an ACK test (TX error counter), and prints identity, heartbeat time, state, fault, mode, position, speed, torque and limits for each motor. It ends with a summary table, a verdict per motor and a report file `can_master_report_<date>.txt`.

## 8.3 `ferro_session` and `ferro_zero_panel` (package `ferro_driver`)

- `ferro_session capture [--deg 20] [--vel-deg 5] [--toward-zero] [--margin …] [--file …]` reads the pose of the disabled arm and writes a session window (`~/.ros/ferro_session_limits.yaml`): each joint may move only captured pose ± *deg* at ≤ *vel-deg* °/s.
- `ferro_session step [--max-step 5]` – interactive terminal stepping: `s` status, `e` enable, `d` disable, `2 +5` = J2 + 5° (asks for confirmation), `q` quit. Ctrl+C during a move = quick stop + disable.
- `ferro_zero_panel` – Qt panel with −, + and *toward 0* per joint (≤ 10° per click, 1–5 °/s, direct joint trajectory), Enable / Disable / Stop / E-STOP. It refuses to start without a narrow session window.

## 8.4 `ferro_api` (package `ferro_sdk`) – high-level interface

Started by every bringup 6 s after launch. Parameters: `mode` (mock / gz / real / isaac), `http_port` 8080 (0 = off), `http_host` 127.0.0.1 (0.0.0.0 = LAN), `api_token` (bearer token, empty = none), `state_rate` 20 Hz, `base_frame` world.

| interface | name | type |
|---|---|---|
| pub | `/ferro/state` | `ferro_msgs/RobotState` (20 Hz) |
| srv | `/ferro/move_joints` | `ferro_msgs/MoveJoints` |
| srv | `/ferro/move_pose` | `ferro_msgs/MovePose` |
| srv | `/ferro/move_named` | `ferro_msgs/MoveNamed` |
| srv | `/ferro/gripper` | `ferro_msgs/SetGripper` |
| srv | `/ferro/stop`, `/ferro/estop`, `/ferro/enable`, `/ferro/disable`, `/ferro/fault_reset` | `std_srvs/Trigger` |
| sub | `/ferro/goal/joints_deg` | `std_msgs/Float64MultiArray` – [j1…j6 °, (speed 0…1)] |
| sub | `/ferro/goal/pose_xyzrpy` | `std_msgs/Float64MultiArray` – [x y z m, roll pitch yaw °, (linear 0/1, speed)] |
| sub | `/ferro/goal/pose` | `geometry_msgs/PoseStamped` |
| pub | `/ferro/goal/result` | `std_msgs/String` – result of topic goals |
| pub / sub | `/ferro/warnings` | `std_msgs/String` – guard warnings (also shown in `/api/state`) |
| HTTP | `http://127.0.0.1:8080/` | REST / JSON (chapter 9.3) |

Only one motion runs at a time; a second request gets "busy" (HTTP 409) until the first finishes or `stop` is called.

## 8.5 `ferro_plan_watch` (package `ferro_sdk`)

Subscribes to `/display_planned_path` (`moveit_msgs/DisplayTrajectory`), `/robot_description` and `/robot_description_semantic`. Checks every plan (RViz MotionPlanning panel, SDK, jog panel) for joint range and singularities, logs `PLAN CHECK: …`, publishes `/ferro/warnings` and a text marker on `/ferro/guard_marker` (RViz display *PlanGuard*: green = OK, red = warning). It cannot change RViz plans; it warns.

## 8.6 `ferro_monitor` (package `ferro_monitor`) – status, plots and jog box

`ros2 run ferro_monitor ferro_monitor [--ros-args -p window:=30.0 -p deg:=true -p "signals:=[position, velocity, current]"]` – opened by `real.launch.py monitor:=true` and `mock.launch.py monitor:=true`.

![Figure 8-1 – FERRO monitor with the jog box (simulation)](images/monitor_jog.png)

| part | function |
|---|---|
| Robot box | STOP (driver quick stop), Enable all, Disable all, Fault reset, Calibrate 0…, driver status line (armed, calibrated, CAN loop Hz, last message) |
| **Jog box** | per joint: live angle, − / + buttons (step 0.5–30°, speed 1–60 °/s; real arm capped at the driver's planning speed), keyboard jog (J1 Q/A, J2 W/S, J3 E/D, J4 R/F, J5 T/G, J6 Y/H, Space = stop), command line, *current*, *check*, **GO**, *stop*, *direct* |
| Joints / Signals | choose joints and signals: position, velocity, acceleration, deceleration, jerk, torque N·m, torque %, current, DC voltage, command vs actual, following error, temperature |
| View | degrees, time window, pause, clear, CSV export |
| Status table | bus/node, CiA-402 state, fault text, position, velocity, acceleration, jerk, torque, current, voltage, following error |

Command line syntax (degrees):

| input | effect |
|---|---|
| `[0, -20, 60, 0, 60, 0]` or `0 -20 60 0 60 0` | all six joints |
| `j3=45 j5=-30` | only the named joints, the others stay |
| `+j2=5` | relative: J2 + 5° |
| `zero`, `home` | all joints 0° |
| `now` | J3 −90°, J5 +90° |

− / + and keys send one straight joint trajectory to `/arm_controller/follow_joint_trajectory` (no collision check). **GO** sends the target to `/ferro/move_joints` (MoveIt, collision-checked, guarded) when `ferro_api` runs, otherwise – or with *direct* ticked – straight to the controller. Every target passes the guard first (range correction, singularity warning).

Interfaces: sub `/joint_states`, `/ferro_driver/drive_states`, `/arm_controller/controller_state`, `/robot_description`, `/robot_description_semantic`; action client `/arm_controller/follow_joint_trajectory`; clients `/ferro/move_joints`, `/ferro/stop`, `/ferro_driver/{enable, disable, stop, fault_reset, calibrate_zero}`.

## 8.7 `ferro_jog` (package `ferro_sdk`) – collision-checked teach panel

`ros2 run ferro_sdk ferro_jog` (opened by the bringups unless `jog:=false`). Joint sliders and spin boxes set a target that MoveIt checks live (green = free, red = names the colliding links); the target ghost is published on `/ferro_jog/target_state` (`moveit_msgs/DisplayRobotState`, RViz display *JogTarget*). −/+ joint jog (planned), Cartesian X/Y/Z/Rx/Ry/Rz jog in world or tool frame (straight lines), named poses, gripper, speed, Enable / Disable / STOP, live TCP readout.

## 8.8 `ferro_cli` (package `ferro_sdk`)

```bash
ros2 run ferro_sdk ferro_cli state
ros2 run ferro_sdk ferro_cli named ready [--speed 0.3]
ros2 run ferro_sdk ferro_cli joints 0 -20 60 0 60 0 --deg [--planner ptp] [--relative]
ros2 run ferro_sdk ferro_cli pose 0.55 0.13 0.6 180 0 0 --deg [--linear]
ros2 run ferro_sdk ferro_cli rel --dz -0.05 [--frame tool] [--free]
ros2 run ferro_sdk ferro_cli gripper open|close|0.5
ros2 run ferro_sdk ferro_cli ik 0.55 0 0.35 180 0 0 --deg
ros2 run ferro_sdk ferro_cli enable|disable|stop|estop|fault_reset
```

## 8.9 Standard nodes started by the bringups

| node | package | role |
|---|---|---|
| `robot_state_publisher` | robot_state_publisher | URDF → TF at 100 Hz |
| `controller_manager` (`ros2_control_node`) | controller_manager | 200 Hz control loop, `enforce_command_limits: true` |
| `joint_state_broadcaster` | joint_state_broadcaster | `/joint_states` |
| `arm_controller` | joint_trajectory_controller | `/arm_controller/follow_joint_trajectory`, path tolerance 0.25 rad, goal 0.01 rad, spline interpolation |
| `gripper_controller` | joint_trajectory_controller | only with `ee:=gripper_*` |
| `move_group` | moveit_ros_move_group | planning, IK `/compute_ik`, `/move_action`, `/execute_trajectory`, planning scene |
| `rviz2` | rviz2 | MotionPlanning, JogTarget, PlanGuard, joint axes |
| `ferro_scene.py` | ferro_bringup | adds the floor (and optionally a table) to the planning scene |
| `joint_axes.py` | ferro_description | `/ferro/joint_axes` markers (rotation axis + direction) |

## 8.10 Helper scripts (package `ferro_bringup`)

- `ferro_goto.py ready` · `ferro_goto.py --joints 0 -0.3 1.2 0 1.57 0 --speed 0.2` · `--pipeline pilz_industrial_motion_planner --planner PTP` · `close --group gripper`
- `ferro_scene.py [--no-table] [--no-floor] [--box name x y z sx sy sz]`
- `ferro_collision_off.py` – allow all collisions and remove world objects in the running session (restart to restore).

## 8.11 Compliance tools (package `ferro_compliance`)

```bash
ros2 run ferro_compliance ferro_limits                         # every layer of the joint window
ros2 run ferro_compliance ferro_compliance [--motion] [--real-motion] [--only 'limits.*']
```

Reports go to `~/ferro_reports/compliance_<time>.md` and `.json`. Standard-based checks: ISO 10218-1 reduced speed (TCP ≤ 250 mm/s), ISO/TS 15066 Annex A transient-contact speed per body region, ISO 10218-1 / IEC 60204-1 stop category, time and distance. They are engineering evidence for the risk assessment, not certification.

# 9. Interfaces

## 9.1 Topics

| topic | type | publisher | notes |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | joint_state_broadcaster | all modes |
| `/ferro/state` | `ferro_msgs/RobotState` | ferro_api | 20 Hz |
| `/ferro_driver/drive_states` | `ferro_msgs/DriveStates` | can_bridge | real arm |
| `/ferro_hw/joint_states`, `/ferro_hw/joint_commands` | `sensor_msgs/JointState` | can_bridge / ros2_control | real-arm hardware link |
| `/ferro/goal/joints_deg`, `/ferro/goal/pose_xyzrpy`, `/ferro/goal/pose` | see 8.4 | your nodes | goal inputs |
| `/ferro/goal/result`, `/ferro/warnings` | `std_msgs/String` | ferro_api, guard, plan watch | results and warnings |
| `/ferro/guard_marker` | `visualization_msgs/Marker` | ferro_plan_watch | RViz text |
| `/ferro_jog/target_state` | `moveit_msgs/DisplayRobotState` | ferro_jog | target ghost |
| `/display_planned_path` | `moveit_msgs/DisplayTrajectory` | move_group | every plan |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | robot_state_publisher | frames |
| `/camera/image`, `/camera/depth_image`, `/camera/points`, `/camera/camera_info` | sensor_msgs | Gazebo bridge | wrist camera in simulation |

## 9.2 Messages and services (`ferro_msgs`)

**RobotState** – `header`, `mode`, `ready`, `moving`, `message`, `joint_names[]`, `position[]` (rad), `velocity[]`, `effort[]`, `tcp_pose` (geometry_msgs/Pose in `base_frame`), `base_frame`, `tcp_frame`, `gripper` (0 closed … 1 open, NaN = none).

**DriveStates** – `header`, `armed`, `calibrated`, `loop_hz`, `message`, `drives[]`.

**DriveState** – `joint`, `channel`, `node_id`, `online`, `enabled`, `fault`, `target_reached`, `statusword`, `state`, `mode`, `error_code`, `error_text`, `position_counts`, `position` (rad), `velocity`, `torque_percent`, `torque` (N·m), `current`, `dc_voltage`, `temperature`, `command`, `following_error`.

| service | request | response |
|---|---|---|
| `MoveJoints` | `positions[]` (rad), `speed` (0…1, 0 = 0.2), `planner` ("" / ompl / ptp), `relative` | `success`, `message`, `duration` |
| `MovePose` | `target` (PoseStamped; frame "" = base, "tcp" = tool), `speed`, `linear`, `relative`, `planner` | `success`, `message`, `duration` |
| `MoveNamed` | `name`, `group` ("" = arm), `speed` | `success`, `message`, `duration` |
| `SetGripper` | `command` (open / close / ""), `position` (0…1), `duration` | `success`, `message` |

## 9.3 REST / JSON API (`ferro_api`, port 8080)

Reachable from Windows at `http://127.0.0.1:8080/` (WSL forwards localhost). With `api_token` set, send `Authorization: Bearer <token>`. Add `"deg": true` to any POST to give angles (positions, roll, pitch, yaw, droll …) in degrees.

| method and path | body | result |
|---|---|---|
| `GET /api/state` | – | joints, TCP pose, ready, moving, gripper, warnings |
| `GET /api/info` | – | joint names, limits, named poses, frames, planners |
| `POST /api/move/joints` | `{"positions":[6], "speed":0.3, "planner":"ompl\|ptp", "relative":false}` | success, message |
| `POST /api/move/pose` | `{"x","y","z","roll","pitch","yaw"` or `"qx".."qw", "frame":"world", "linear":false, "speed":0.3}` | success, message |
| `POST /api/move/relative` | `{"dx","dy","dz","droll","dpitch","dyaw","frame":"world\|tool","linear":true}` | success, message |
| `POST /api/move/named` | `{"name":"ready","group":"arm"}` | success, message |
| `POST /api/move/path` | `{"waypoints":[{pose},…],"speed":0.2}` | straight-line Cartesian path |
| `POST /api/gripper` | `{"command":"open\|close"}` or `{"position":0.5}` | success, message |
| `POST /api/stop`, `/api/estop`, `/api/enable`, `/api/disable`, `/api/fault_reset` | – | success, message |
| `POST /api/scene/box` | `{"name","size":[x,y,z],"x","y","z"}` | collision object |
| `POST /api/scene/cylinder`, `/remove`, `/attach`, `/detach` | `{"name",…}` | collision objects |
| `POST /api/scene/mesh` | `{"name","file","x","y","z"[,"roll","pitch","yaw","scale","units"]}` | CAD model (STEP / IGES / STL / OBJ / PLY / FERRO Studio `.npz`) as a collision object (v4.2) |
| `POST /api/suggest` | pose | nearest poses that work: tool turned / tilted / point moved (v4.2) |
| `POST /api/ik`, `/api/fk` | pose / `{"positions":[…]}` | joints / pose |
| `POST /api/check` | `{"positions":[…], "deg":true}` | corrected target, warnings, dexterity – nothing moves |

```bash
curl localhost:8080/api/state
curl -X POST localhost:8080/api/move/joints -d '{"positions":[0,-20,60,0,60,0],"deg":true,"speed":0.5}'
curl -X POST localhost:8080/api/move/pose -d '{"x":0.5,"y":0.13,"z":0.6,"roll":0,"pitch":90,"yaw":0,"deg":true}'
curl -X POST localhost:8080/api/stop
```

## 9.4 Browser jog page (`run/ferro_jog.html`)

![Figure 9-1 – Browser jog page](images/web_jog_page.png)

Opens in any Windows browser while a session runs. Enable / Disable / Stop move / E-STOP, step 0.5–10°, speed 1–10 °/s, per-joint −/+, a *Go to target* section (six joint angles in degrees with *Use current*, *Check only*, *Go – joint move*; TCP pose X Y Z in mm and roll pitch yaw in degrees with *straight line*), live TCP pose and the guard warnings list.

## 9.5 Actions

| action | type | server |
|---|---|---|
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | arm_controller |
| `/gripper_controller/follow_joint_trajectory` | same | gripper_controller (with a gripper) |
| `/move_action` | `moveit_msgs/MoveGroup` | move_group (plan, or plan + execute) |
| `/execute_trajectory` | `moveit_msgs/ExecuteTrajectory` | move_group |

# 10. Motion guard: joint range and singularities

The guard (`ferro_sdk/guard.py`) is pure numpy and runs inside the SDK, `ferro_api`, the monitor jog box and `ferro_plan_watch`.

**Range.** A joint target outside its range is first replaced by the equivalent angle ± 360° when that lies inside the range (same physical pose: 400° → 40°). Otherwise it is clamped 0.5° inside the limit. Each correction is reported as a warning. Planned trajectories that leave the range are refused.

**Singularities.** FERRO is a UR-type arm: J2, J3 and J4 are parallel; J5 is perpendicular; J6 is parallel to J4 when J5 = 0.

| singularity | condition | effect |
|---|---|---|
| elbow | J3 ≈ 0° or ± 180° (upper arm and forearm in line) | the TCP cannot move along the arm |
| wrist | J5 ≈ 0° or ± 180° (J4 and J6 aligned) | one orientation direction is lost; J4 and J6 can spin against each other |
| shoulder | wrist point close to the J1 axis | J1 must turn very fast for small sideways TCP moves |

Measure: the smallest singular value of the 6 × 6 geometric Jacobian at the TCP, with the linear rows divided by 0.5 m ("dexterity", 0 = singular). Warning below 0.06 (≈ 10° from a wrist singularity), stop level 0.02 (≈ 3°). The zero pose is an elbow **and** wrist singularity.

What the guard does:

| situation | action |
|---|---|
| joint move (OMPL / PTP) passes near a singularity | warning only – harmless in joint space |
| goal itself is near a singularity | warning ("straight-line moves from here are not possible") |
| pose goal whose IK solution is near a singularity | tries other wrist seeds for the same pose; uses the best one and reports it |
| straight-line (LIN / Cartesian) path through a singularity, or a joint-speed spike | refused, then **corrected** to a collision-free OMPL joint move to the same goal (`linear_fallback = True`) |
| pose out of reach | refused with the distance from the shoulder and the maximum reach |

Warnings appear in the result message, on `/ferro/warnings`, in `/api/state`, on the browser page and in the monitor status bar.

# 11. Python SDK (`ferro_sdk`)

```python
from ferro_sdk import Ferro, Pose
import math
with Ferro() as robot:                      # connects to whatever mode is running
    robot.enable()                          # real arm: arm the driver; simulation: no-op
    robot.move_named("ready", speed=0.3)
    robot.move_joints([0, -0.35, 1.05, 0, 1.05, 0])
    robot.move_joints([0, 0, 5, 0, 0, 0], relative=True, speed=0.2)  # rad; use math.radians()
    robot.move_pose(0.55, 0.13, 0.35, math.pi, 0, -math.pi / 2)      # x y z [m], roll pitch yaw [rad]
    robot.move_relative(dz=-0.05, linear=True)
    print(robot.joints(), robot.tcp_pose())
```

| method | purpose |
|---|---|
| `Ferro(connect_timeout=…)`, `shutdown()`, context manager | connect / disconnect |
| `enable()`, `disable()`, `fault_reset()`, `calibrate_zero()`, `stop()`, `estop()` | drive control |
| `move_joints(positions, speed, planner, relative, wait)` | joint move (guarded) |
| `move_named(name, speed, group)` | SRDF pose |
| `move_pose(*pose, speed, linear, frame, …)` | TCP pose; IK seeded from current joints, non-singular solution preferred |
| `move_relative(dx, dy, dz, droll, dpitch, dyaw, frame, linear)` | relative TCP move in world or tool axes |
| `move_path(waypoints, speed, step)` | straight-line Cartesian path (guarded) |
| `execute_joint_trajectory(points, times, velocities)` | your own trajectory, no planner |
| `gripper(command, duration)` | open / close / 0…1 |
| `joints()`, `joint_state()`, `velocities()`, `efforts()`, `tcp_pose()`, `gripper_opening()`, `drive_states()` | state |
| `ready`, `moving`, `is_real`, `has_gripper` | properties |
| `ik(pose, seed)`, `fk(positions)`, `check_state(positions)` | kinematics and collision check |
| `add_box()`, `add_cylinder()`, `add_sphere()`, `add_mesh()`, `remove_object()`, `attach_object()`, `detach_object()` | planning scene; `add_mesh(name, file, pose, scale, units)` loads a CAD model (STEP / IGES need `pip install gmsh`), simplified to 20 000 triangles |
| `suggest_pose(pose)` | for a pose that is unreachable / singular: up to 3 nearest poses that work, `[(text, Pose, joints)]`; `move_pose` puts the first one in its warning |
| `guard()`, `check_trajectory(positions_list, cartesian)` | motion guard |
| `joint_limits()`, `named_poses()`, `group_joints()` | model information |
| `on_state(callback)`, `wait()` | callbacks / waiting |

Every motion returns a `Result` (`success`, `message`, `error_code`, `duration`, `planning_time`, `trajectory`), truthy on success; with `wait=False` a `Motion` handle (`done()`, `result()`, `cancel()`). Attributes: `guard_enabled`, `linear_fallback`, `seeded_ik`, `planning_time`, `default_speed`, `free_tcp_speed` (0.25 m/s: a planned detour never moves the TCP faster), `auto_replan` (True: an object added or moved into the running path through the SDK / REST stops the arm, a new path to the same target is planned and run), `replan_wait_s` (20 s: no way round - keep trying this long).

Examples (installed to `share/ferro_sdk/examples`): `hello_ferro.py`, `pick_and_place.py` (Gazebo), `rest_client.py` (plain Python, Windows), `ros_client_node.py`; C++: `ferro_examples_cpp/move_client`.

# 12. Working with the arm – typical procedures

## 12.1 Simulation (no arm)

1. `13_sim_monitor` – mock arm, MoveIt, RViz and the monitor start in the zero pose.
2. In the monitor jog box type `[0, -20, 60, 0, 60, 0]` and press Enter; or tick *keyboard jog* and use Q/A … Y/H.
3. In RViz drag the orange interactive marker and press *Plan & Execute*.
4. `14_sim_selftest` checks the jog box automatically (expected: `SELFTEST PASSED`).

## 12.2 Real arm – daily start

1. Power the arm, attach the CANalyst-II (`usbipd attach --wsl --busid 2-1`).
2. `0_stop_all`, then `4_session`.
3. Confirm the RViz model matches the real pose.
4. Monitor: *Enable all* (or the browser page *Enable drives*).
5. Jog small steps first; then use GO, RViz, the SDK or the API.
6. At the end: *Disable all*, `0_stop_all`.

## 12.3 Feeding goals from other software

| from | joints | TCP pose |
|---|---|---|
| monitor | command line `[j1…j6]` (degrees) | – |
| browser page | six boxes (degrees) | X Y Z (mm), roll pitch yaw (degrees) |
| ROS topic | `ros2 topic pub --once /ferro/goal/joints_deg std_msgs/msg/Float64MultiArray "{data: [0, -20, 60, 0, 60, 0]}"` | `/ferro/goal/pose_xyzrpy "{data: [0.5, 0.13, 0.6, 0, 90, 0, 0]}"` |
| ROS service | `/ferro/move_joints` (rad) | `/ferro/move_pose` |
| CLI | `ferro_cli joints … --deg` | `ferro_cli pose … --deg [--linear]` |
| REST | `POST /api/move/joints` with `"deg":true` | `POST /api/move/pose` with `"deg":true` |
| Python | `robot.move_joints([...])` | `robot.move_pose(x, y, z, r, p, y)` |

## 12.4 Changing the joint range or speed

Edit `full_range_limits.yaml` (radians; `planning_velocity` = planning speed, `velocity` = ros2_control clamp, normally 3 ×). Save, `0_stop_all`, `4_session`; no rebuild. The master table for all other modes is `ferro_description/config/joint_limits.yaml` (rebuild after changes). Check with `5_check`.

## 12.5 End effectors and camera

Launch argument `ee:=none|gripper_2f|gripper_3f|gripper_4f|welding_torch|laser_head`. Each tool has an ISO adapter, mass and inertia, a `tcp` frame and, for grippers, finger joints with `gripper_controller` and MoveIt `open`/`close` poses. `camera:=true` adds a D435-class RGB-D camera on the flange. On the real arm, gripper joints run on mock hardware until a gripper driver exists.

# 13. Configuration files

| file | content | after a change |
|---|---|---|
| `joint_offsets.yaml` (workspace root) | offsets [°] and direction flips per joint | restart `4_session` |
| `full_range_limits.yaml` (workspace root) | real-arm joint range [rad], `planning_velocity`, clamp `velocity`, effort, damping, friction | restart `4_session` |
| `~/.ros/ferro_session_limits.yaml` | captured session window | restart the session launch |
| `~/.ros/ferro_calibration.yaml` | `zero_offset` counts per joint from `calibrate_zero` | restart the driver |
| `ferro_driver/config/ferro_driver.yaml` | wiring, ratios, directions, gains, safety limits | `1_update_build` |
| `ferro_description/config/joint_limits.yaml` | master joint window | `1_update_build` |
| `ferro_description/config/kinematics.yaml`, `physical_parameters.yaml` | geometry and inertias | `1_update_build` |
| `ferro_description/config/ros2_controllers.yaml` | controllers, tolerances, 200 Hz | `1_update_build` |
| `ferro_description/config/initial_positions*.yaml` | simulation start pose | relaunch |
| `ferro_moveit_config/config/*` | SRDF, planners, MoveIt limits, Pilz Cartesian limits, RViz | `1_update_build` |

# 14. Troubleshooting

| symptom | cause | remedy |
|---|---|---|
| `No Canalyst-II USB device found` | adapter not attached to WSL | Admin PowerShell: `usbipd attach --wsl --busid 2-1`, then `0_stop_all`, `4_session` |
| `Resource busy` on the CANalyst | another FERRO launch or a Windows tool holds it | `0_stop_all`; close Windows CAN tools |
| `usbipd bind` access denied | not an administrator / filter driver | Admin PowerShell, `usbipd bind --busid 2-1 --force` |
| CAN timeouts (errno 110), all drives offline | arm not powered, bus not terminated, wrong bit rate | power on; check 120 Ω; run `can_doctor` |
| one drive offline | node ID / wiring / connector | `can_doctor` table; check the node and channel in `ferro_driver.yaml` |
| tools show no data, scripts cannot see nodes | DDS mismatch or session window closed | keep the `4_session` console open; `env.sh` selects CycloneDDS for every script |
| enable refused: "outside soft limits" | wrong offsets or calibration | fix `joint_offsets.yaml`; compare the RViz pose with the arm |
| enable refused: FAULT | latched drive alarm | read the alarm (monitor), remove the cause, *Fault reset* |
| trip: following error | load, collision, speed too high | lower the speed; check the payload and brakes |
| trip: over-speed | jog speed above the planning speed | the monitor caps direct jogs; raise `planning_velocity` carefully if needed |
| RViz refuses every plan (self-collision) | model pose differs from the arm (no offsets / calibration) | fix offsets first; `11_collision_off` only to move away, then restart |
| joint turns the opposite way in RViz | direction | `directions: joint_N: -1` in `joint_offsets.yaml`, restart |
| warning "near a singularity" | J3 or J5 near 0° / 180°, wrist near the J1 axis | expected near the zero pose; use joint moves, avoid straight lines there |
| WSLg window cursor disappears | WSLg focus issue | use `ferro_jog.html` in the Windows browser |
| `controller_manager` overrun warnings | WSL timing | harmless at these speeds |

# 15. Appendix

## 15.1 Launch arguments

| launch file | arguments |
|---|---|
| all bringups | `ee`, `camera`, `moveit`, `rviz`, `mount_xyz`, `mount_rpy`, `floor`, `jog`, `api`, `api_port`, `api_host`, `api_token` |
| `real.launch.py` | `driver_config`, `transport` (canalyst / sim), `monitor`, `limits_file`, `offsets_file`, `require_calibration` |
| `mock.launch.py` | `monitor`, `initial_positions_file` |
| `sim.launch.py` | `world`, `headless`, `software_render` |
| `display.launch.py` | `ee`, `camera`, `prefix`, `gui`, `rviz` |
| `moveit.launch.py` | `ee`, `camera`, `use_sim_time`, `rviz`, `move_group`, `rviz_config`, `limits_file` |

## 15.2 Unit conversions

| quantity | formula | example |
|---|---|---|
| joint angle → counts | `zero + dir × angle × 131072 × 101 / 2π` | 1° = 36 773 counts |
| joint speed → `0x6081` | `ω × 60 / 2π × 101 × 10` (0.1 rpm motor) | 10 °/s → 1683 |
| torque | `0x6077 / 10` % × rated torque | 50.0 % of 281 N·m = 140.5 N·m |
| current | `0x6078 × 0.1` % rated | 123 → 12.3 % |
| DC voltage | `0x6079` mV / 1000 | 48 000 → 48.0 V |

## 15.3 Glossary

| term | meaning |
|---|---|
| CiA-402 | CANopen device profile for drives and motion control |
| SDO | Service Data Object – confirmed read/write of one object dictionary entry |
| NMT | Network Management – start / stop / reset of CANopen nodes |
| EMCY | emergency message sent by a drive on an error |
| PP | Profile Position mode (`0x6060 = 1`) |
| TCP | tool centre point |
| OMPL / Pilz | MoveIt planners: sampling-based free paths / industrial PTP, LIN, CIRC |
| dexterity | smallest singular value of the scaled Jacobian (0 = singular) |
| session window | temporary narrow joint window around the captured pose |
