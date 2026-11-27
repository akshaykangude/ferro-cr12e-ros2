# FERRO – Honpine CR-12E-C00 robotic arm on ROS 2 Jazzy

Complete ROS 2 software stack for the **Honpine CR-12E-C00** six-axis arm: a CAD-accurate robot model, a CANopen CiA-402 driver for the real arm (CANalyst-II, two CAN buses), MoveIt 2 motion planning with self-collision checking, a Python SDK, a REST/JSON API, operator tools (monitor with jog box, teach panel, browser jog page) and simulation in mock, Gazebo and Isaac Sim with the same interfaces.

📘 **Full manual:** [`docs/FERRO_Manual.pdf`](docs/FERRO_Manual.pdf) · [`docs/FERRO_Manual.docx`](docs/FERRO_Manual.docx) · [`docs/FERRO_Manual.md`](docs/FERRO_Manual.md). It covers every node and its functions, all interfaces, the CAN object dictionary and identifiers, the SDK, safety and troubleshooting.

<p align="center"><img src="docs/images/pose_zero_axes.png" width="360"> <img src="docs/images/pose_now.png" width="360"></p>

## Features

- **Robot model** built from the vendor STEP file. It matches the drawing to 0.01 mm, has real meshes and inertias, and comes to 36 kg in total, the catalogue weight. It includes end effectors (2-, 3- and 4-finger grippers, welding torch, laser head) and an RGB-D wrist camera.
- **Real-arm driver** (`can_bridge`):
  - CiA-402 Profile Position over expedited SDO, one thread per CAN channel.
  - Safety trips: fault, following error, over-speed, limits, CAN loss and command jump. Any trip quick-stops and disables all joints.
  - Joint offsets and direction flips, set in one YAML file.
  - The joint window is also written into each drive (`0x607D`).
- **MoveIt 2**: OMPL and Pilz (PTP, LIN, CIRC) planners, KDL IK, self-collision checking, the floor and scene objects.
- **Motion guard**:
  - Out-of-range joint targets are corrected: the same pose 360° away is used if it fits, otherwise the target is clamped.
  - Elbow, wrist and shoulder singularities are detected.
  - A straight-line move through a singularity is replaced by a collision-free joint move.
  - Every plan, including the ones made in RViz, is checked.
- **One interface for every mode**: Python SDK (`Ferro`), ROS 2 services and topics, REST/JSON on port 8080, CLI, and topic goal inputs (joint angles in degrees, or XYZ + roll/pitch/yaw).
- **Operator tools**:
  - `ferro_monitor`: live plots, a status table with CiA-402 state and alarms, and a jog box (−/+ per joint, keyboard jog, joint-array command line).
  - `ferro_jog`: collision-checked teach panel.
  - `ferro_jog.html`: browser jog page for Windows.
  - `can_doctor`: read-only CAN diagnosis.
  - `ferro_session`: careful first motion inside a captured window.
- **Compliance checks** based on ISO 10218-1 and ISO/TS 15066, plus a joint-window audit across every layer.
- **Windows one-click scripts** (`run/*.bat`) for WSL2.

## Architecture

![Architecture](docs/images/architecture.png)

## Quick start

```bash
# 1. install (WSL2 Ubuntu 24.04): ROS 2 Jazzy, MoveIt 2, Gazebo, ros2_control, CAN tools + build
bash setup_wsl.sh

# 2. simulation, no arm needed
ros2 launch ferro_bringup mock.launch.py monitor:=true            # or run\13_sim_monitor.bat

# 3. real arm (after `usbipd attach --wsl --busid <id>` in an Admin PowerShell)
ros2 run ferro_driver can_doctor                                  # read-only check of all six drives
ros2 launch ferro_bringup real.launch.py monitor:=true \
     limits_file:=$PWD/full_range_limits.yaml offsets_file:=$PWD/joint_offsets.yaml   # or run\4_session.bat
```

Moving the arm:

```bash
ros2 run ferro_sdk ferro_cli joints 0 -20 60 0 60 0 --deg
ros2 topic pub --once /ferro/goal/pose_xyzrpy std_msgs/msg/Float64MultiArray "{data: [0.5, 0.13, 0.6, 0, 90, 0, 0]}"
curl -X POST localhost:8080/api/move/joints -d '{"positions":[0,-20,60,0,60,0],"deg":true}'
```

```python
from ferro_sdk import Ferro
with Ferro() as robot:
    robot.enable()
    robot.move_named("ready", speed=0.3)
    robot.move_pose(0.55, 0.13, 0.35, 3.1416, 0, -1.5708)
```

## CAN set-up (real arm)

| bus | CANalyst channel | bit rate | nodes | joints |
|---|---|---|---|---|
| CAN1 | 0 | 1 Mbit/s | 1, 2, 3 | J1–J3 (HTS-32-101) |
| CAN2 | 1 | 1 Mbit/s | 4, 5, 6 | J4–J6 (HTS-17-101) |

These are the SDO identifiers and the main objects the driver uses. The manual, chapter 6, has the full object dictionary, statusword and controlword tables, the enable sequence and the alarm codes.

- **SDO identifiers:** request `0x600+node`, response `0x580+node`; heartbeat `0x700+node`; EMCY `0x080+node`.
- **Main objects:**

  | object | meaning |
  |---|---|
  | `0x6040` / `0x6041` | controlword / statusword |
  | `0x6060` | mode = 1 (Profile Position) |
  | `0x6064` | position actual |
  | `0x607A` | target position |
  | `0x6081` | profile velocity, 0.1 rpm on the motor side |
  | `0x6083` / `0x6084` | profile acceleration / deceleration |
  | `0x607D` | software position limits |
  | `0x603F` | error code |
  | `0x6077` / `0x6078` / `0x6079` | torque / current / DC-link voltage |

## Repository layout

| path | contents |
|---|---|
| `src/ferro_description` | URDF/xacro, meshes, inertias, limits, ros2_control, Gazebo, tools, camera |
| `src/ferro_moveit_config`, `src/ferro_moveit_msa` | MoveIt configuration and Setup Assistant package |
| `src/ferro_bringup` | mock / real / Isaac launches, helper scripts |
| `src/ferro_gazebo` | Gazebo world and launch |
| `src/ferro_driver` | `can_bridge`, `can_doctor`, `ferro_session`, `ferro_zero_panel`, CANopen engine |
| `src/ferro_msgs` | messages and services |
| `src/ferro_monitor` | monitor GUI with jog box |
| `src/ferro_sdk` | SDK, motion guard, `ferro_api`, `ferro_cli`, `ferro_jog`, `ferro_plan_watch`, examples |
| `src/ferro_examples_cpp` | C++ client example |
| `src/ferro_compliance` | compliance tests and joint-window audit |
| `run/` | Windows one-click scripts, browser jog page, simulation self-test |
| `joint_offsets.yaml` | real-arm angle offsets and direction flips |
| `full_range_limits.yaml` | real-arm joint range and speed cap |
| `docs/` | manual (PDF, DOCX, Markdown) and images |

## Safety

This is industrial robot software. Use a hard-wired emergency stop and do a risk assessment for your cell. Start new set-ups at low speed with small steps. The software limits, guards and the compliance checks reduce risk; they do not replace safety-rated hardware. Read chapter 2 of the manual before the first motion.

---
Private repository – © Akshay Kangude. All rights reserved.
