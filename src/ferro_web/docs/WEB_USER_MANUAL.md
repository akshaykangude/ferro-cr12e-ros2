# FERRO Operator Station — Web Interface User Manual

Version 3.0.4 · ROS 2 Humble (Ubuntu 22.04) · package `ferro_web`

The FERRO Operator Station is a web page served by the robot PC (NUC or Ubuntu PC) next to the
Ferro 14R-12P-CAN arm. Any browser on the plant network opens it — PC, tablet or phone. Nothing is
installed on the client. All robot logic (motion planning, programs, recordings, event log) runs on
the robot PC; the page only displays data and sends short commands, so a running program or
recording continues when the browser is closed.

---

## 1. Start the system

> **mock vs real — read this first.** `mock` is a pure RViz/MoveIt **simulation**: no CANalyst-II, no
> motors, Enable just reports "simulation: always enabled", and the demo always runs. It's for trying the
> page and writing programs with no hardware. To drive the **physical** Ferro 14R-12P-CAN you must launch **`real`**
> (`robot:=real`, or `start_ferro.sh real`) with the CANalyst-II plugged in — only then does Enable
> energise the drives and Communication climb to ~100 Hz. If motors won't enable from the terminal or a
> program "runs" with no CAN, you are almost certainly in `mock`. The top-bar **mode** badge tells you
> which you're in.

### 1.1 One command (robot + MoveIt + RViz + web page)

```bash
source /opt/ros/humble/setup.bash
source ~/ferro_humble_ws/install/setup.bash
export ROS_DOMAIN_ID=7          # keep FERRO separate from other ROS systems on the PC

ros2 launch ferro_web web_robot.launch.py                       # simulated (mock) arm
ros2 launch ferro_web web_robot.launch.py robot:=gz             # Gazebo Fortress
ros2 launch ferro_web web_robot.launch.py robot:=real \
     offsets_file:=$HOME/ferro_humble_ws/joint_offsets.yaml     # REAL ARM (CANalyst-II)
ros2 launch ferro_web web_robot.launch.py robot:=none           # web page only (robot started elsewhere)
```

Options: `rviz:=false` (no RViz, e.g. on the NUC), `config:=/path/my_ferro_web.yaml`.

Tip — one word for all three setup lines:

```bash
echo "alias ferro='source /opt/ros/humble/setup.bash; source ~/ferro_humble_ws/install/setup.bash; export ROS_DOMAIN_ID=7'" >> ~/.bashrc
```

### 1.2 Open the page

| Where | Address |
|---|---|
| on the robot PC | http://localhost:8090 |
| from another PC / tablet | http://&lt;robot-PC-IP&gt;:8090 (find the IP with `hostname -I`) |

After an update press **Ctrl+Shift+R** once to reload the page.

### 1.3 Start automatically at boot (NUC)

```bash
sudo cp ~/ferro_humble_ws/src/ferro_web/systemd/ferro-web.service /etc/systemd/system/
sudo nano /etc/systemd/system/ferro-web.service      # User= and the workspace path
sudo systemctl daemon-reload && sudo systemctl enable --now ferro-web
journalctl -u ferro-web -f                            # log
```

---

## 1b. Command reference (all commands)

```bash
# --- one-time setup on the PC
bash ~/ferro_humble_ws/setup_ubuntu_humble.sh            # install dependencies + build

# --- start everything (robot + MoveIt planner + RViz + web page); browser opens by itself
bash ~/ferro_humble_ws/run/start_ferro.sh                # real arm (CANalyst-II)
bash ~/ferro_humble_ws/run/start_ferro.sh mock           # simulation (no hardware)
bash ~/ferro_humble_ws/run/start_ferro.sh gz             # Gazebo Fortress

# --- or start by hand (same effect)
source /opt/ros/humble/setup.bash
source ~/ferro_humble_ws/install/setup.bash
export ROS_DOMAIN_ID=7
ros2 launch ferro_web web_robot.launch.py robot:=real offsets_file:=$HOME/ferro_humble_ws/joint_offsets.yaml

# --- web page:  http://localhost:8090   (operator password in src/ferro_web/config/ferro_web.yaml)

# --- long test run with recording (endless loop)
bash ~/ferro_humble_ws/run/soak_test.sh Demo_Small_J4zero 60 0.08     # program, minutes, speed

# --- turn the recordings into graphs + a summary (results/ folder)
python3 ~/ferro_humble_ws/run/export_results.py

# --- upload the ROS 2 workspace + docs + results to GitHub
bash ~/ferro_humble_ws/run/publish_github.sh

# --- build a shareable, source-protected release ZIP (bytecode nodes, editable URDF/SRDF/web)
bash ~/ferro_humble_ws/run/make_release.sh

# --- send a command from the terminal (same as the web buttons)
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"home\"}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"zero\"}"}'
ros2 topic echo /ferro_web/joints_deg                    # live position/velocity/acceleration (deg)

# --- stop everything
#   Ctrl+C in the launch terminal
```

---

## 2. Log in

| Login | Who | Can do |
|---|---|---|
| **Monitor** | anyone on the network (optionally protected by a viewer password) | watch everything (3D robot, position / velocity / acceleration graphs, errors, connection); **enable / disable**, **Home / Zero**, **E-STOP**, and **select + run existing programs** (with the global Spd / Acc). Monitor **cannot** teach, write or edit programs, jog, or record. |
| **Operator** | the robot owner (password) | everything: enable, jog, Home / Zero, teach, write programs, recordings, torque data; run a recipe **with or without collision detection**, reset a collision stop |
| **Developer** | integrator (own password `developer_pin`) | Operator + **record / extend the collision reference** of a recipe, **edit the collision limits**, delete a reference |

Monitor may also run a recipe with collision detection ON / off and press **Reset collision**.

Choose **Monitor** or **Operator**, type the password (letters and digits, or use the keypad) and
press **Enter**. Only one operator has control at a time; another operator presses the
**"take control"** badge in the top bar. **STOP** and **E-STOP** work for every operator, always.

### 2.1 Change the passwords

File: `~/ferro_humble_ws/src/ferro_web/config/ferro_web.yaml`

```yaml
ferro_web:
  ros__parameters:
    operator_pin: "ekts00332"   # operator password (letters + digits)
    developer_pin: "ferrodev26" # developer password ("" = the operator password also opens Developer)
    viewer_pin: ""              # "" = anyone may watch; set a password to restrict Monitor
    allow_control: true         # false = monitor-only page (no motion from the web)
    max_speed: 0.25             # cap for every motion started from the web (0..1)
```

```bash
nano ~/ferro_humble_ws/src/ferro_web/config/ferro_web.yaml
# then restart the launch (Ctrl+C, start again) - no rebuild needed with --symlink-install
```

Wrong passwords are slowed down (0.8 s per try). Logins last 12 hours, the ⎋ button logs out.

---

## 3. The screen

Top bar (always visible):

| Item | Meaning |
|---|---|
| ● live · 20 Hz | link between this browser and the robot PC (red = connection lost) |
| ● ENABLED / DISABLED / MOVING / FAULT | robot state |
| mode | `real`, `mock`, `gz` |
| ● you have control / take control | operator control |
| **E-STOP** | quick stop + disable all drives (operator) |

Left menu: Overview · Graphs · Jog · Program · Errors · API · Connect. A red number on **Errors**
counts the errors of the last 24 h.

---

## 4. Overview

- **Robot / Drives enabled / Communication / Errors 24 h / Program** — status cards.
  *Communication* shows the measured CAN feedback rate (messages per second from the drives).
- **Quick move** (operator): **⏻ Enable**, **⌂ Home**, **⓪ Zero**, **↺ Fault reset**, **■ Stop**
  and a speed slider.
  - **Zero** = all joints 0° (arm straight up, calibration pose).
  - **Home** = the named pose `ready` (folded working pose: J2 −10°, J3 118°, J4 −18°, J5 −90°).
    Change it with `home_pose` in `ferro_web.yaml` (any named pose of the MoveIt config).
- **Robot · live 3D** — the real FERRO meshes, moving with the arm. Drag = rotate, right-drag or
  Shift-drag = pan, wheel / pinch = zoom, double-click = reset; buttons Iso / Front / Side / Top.
- **Joint dials J1…J6** — angle, velocity, acceleration, drive state (ON / OFF / FAULT / OFFLINE).
- **Joint speed · live** and **Latest events**.

---

## 5. Graphs

Live **position (deg)**, **velocity (deg/s)**, **acceleration (deg/s²)** and, for the operator,
**torque (N·m)** of J1…J6.

- Click **J1…J6** to show / hide a joint; window **10 s / 30 s / 60 s / All**; **❚❚ Pause**;
  **⤓ CSV** exports what is on screen.

### 5.1 Recorder (operator only)

The robot PC records at 20 Hz, independent of the browser.

1. Type a name (optional) and press **● Record**. The top of the card shows **● REC**, time and samples.
2. Work with the robot (jog, programs …).
3. Press **■ Stop recording**.
4. Choose the recording in **Recordings** → **▶ Open graph**: the four graphs show the recording;
   use **All / 10 / 30 / 60 s** and the **scroll** bar to move through it.
5. **● Back to live** returns to live data. **⤓ CSV** downloads every sample, **🗑** deletes.

Files: `~/.ferro_web/recordings/<name>.csv` — columns: time, position / velocity / acceleration of
J1–J6, enabled, moving, fault, communication rate, torque J1–J6 (N·m), motor current J1–J6.
Long recordings are thinned for the graph view (e.g. every 12th sample for one hour); the CSV
always has all samples. Monitor users cannot see or open recordings.

---

## 6. Jog (operator)

**⏻ Enable** first (Drives card). **Speed** (% of `max_speed`) is shared by all three modes.
The Drives card also has **⌂ Home**, **⓪ Zero position**, **↺ Fault reset**, **Disable**, **■ STOP MOTION**.
Choose the mode at the top of the Jog card:

### 6.0 Tool (end effector)

At the top of the Jog panel, **Tool (EE)** selects the end effector in front of the flange — the same
10 types as the Windows app: none, pneumatic / electric / vacuum gripper, custom, cutting wheel,
drilling / deburring, grinding, touch probe, welding torch. Selecting a tool sets its **TCP offset**
(tip), so:

- the **3D view** draws the tool on the flange,
- the **TCP read-out** (jog and Go-to) reports the tool tip, not the flange,
- a **Go-to → TCP pose** move sends the **tool tip** to the pose you type (the planner is given the
  matching flange pose), and the taught path follows the tip.

The chosen tool and its offset (mm) are shown next to the selector. Changing the tool is an **operator**
action; a monitor sees the active tool but cannot change it. Tool offsets live in `ferro_web/core.py`
(`TOOLS`) and mirror the Windows app. *With a tool selected, TCP-jog rotations pivot about the tool tip,
and linear jogs and absolute TCP moves use the tool tip too.*

### 6.1 Joint

Choose **Step** (0.5 … 10°) and **hold − or +** of a joint: the arm moves step after step while you
hold; release = stops after the current step.

### 6.2 TCP · X Y Z / R P Y (Cartesian jog)

| Setting | Choice |
|---|---|
| **Frame** | **Base** = robot base (X forward, Y left, Z up) · **Tool (TCP)** = axes of the tool flange / TCP |
| **Step** | 1 / 5 / 10 / 25 / 50 mm for X Y Z, 1 / 2 / 5 / 10° for Roll Pitch Yaw |
| **straight line** | on = the TCP moves on a straight line (Pilz LIN); off = free joint path |

Hold **−** or **+** of **X, Y, Z, Roll, Pitch, Yaw**. The current TCP pose (mm, deg, base frame) is
shown in each row. Roll / Pitch / Yaw are rotations about X / Y / Z of the chosen frame.

### 6.3 Go to

- **Joint angles (deg)**: type J1…J6 (**⟲ Current** fills the present angles) → **▶ Move to joint angles**.
- **TCP pose (base frame)**: type X Y Z (mm) and Roll Pitch Yaw (deg) (**⟲ Current** fills the
  present pose) → **▶ Move TCP to pose**; tick **straight line** for a linear move.

Every move goes through MoveIt and the FERRO guard (limits, collisions, reach, singularities); a
refused move is shown as a red message, the arm does not move. Limits per step: 50 mm, 10°.

---

## 7. Program — teach pendant (operator)

### 7.1 Teach points

1. Jog the arm to a position.
2. **◉ Teach current pose** → a point `P1`, `P2` … with the six joint angles.
3. **Go** moves to a point, **Touch-up** re-teaches it with the current pose, **✕** deletes it.

### 7.2 Write the program

Select a step (click its row) — new steps are inserted after it.

| Instruction | Meaning |
|---|---|
| **MOVE PTP** | point-to-point joint move to a point |
| **MOVE FREE** | planned path around obstacles of the planning scene |
| **WAIT** | pause, seconds |
| **HOME** | named pose `ready` |
| **ZERO** | all joints 0° |

Speed per step in % (capped by `max_speed`); ▲ ▼ reorder, ✕ delete.

**Speed and curve for all moves (v4.2):** the row above the step table sets the speed % and / or the motion
curve of the moves in one go — **selected** applies it to the selected step, **all moves** to every MOVE step
(WAIT / HOME / ZERO / GRIP are not changed). Save the program afterwards.
Type a **name** and press **💾 Save**. Programs are kept on the robot PC in
`~/.ferro_web/programs/<name>.json`.

### 7.3 Run

| Control | Action |
|---|---|
| **Spd** | global run speed **%** (5–100) — scales *every* step's taught speed for this run |
| **Acc** | global acceleration **%** (0–100) — `0` = acceleration follows Spd (old behaviour); a smaller value makes starts/stops gentler without slowing the whole move |
| **Loops** | number of cycles |
| **∞ Forever** | repeat until **■ Stop** / E-STOP |
| **▶ Run** | run from the selected step (or from the start) |
| **⏭ Step** | run only the selected step — use it to check a new program (operator) |
| **■ Stop** | stop the motion, hold position |
| **★ Select on NUC** | the program the robot PC runs when started from ROS (`{"cmd":"run"}`) |

The running step is highlighted green, the bar shows the progress and the line under it the loop.
Spd and Acc are run-time only — they scale the taught speeds, they don't change the saved program.

> **Run only moves a ready robot.** Run / Jog / Home / Zero / Go-to are refused when there is no live
> connection to the robot, or the arm is not ready (not enabled). On the **real** arm that means the
> program will **not** silently run with the CANalyst-II unplugged — it returns *"robot not ready —
> press Enable first."* In **mock** the arm is always ready, so the demo always runs.

### 7.4 Demo programs

| Program | What it does |
|---|---|
| `Demo_Cycle` | Zero → Home → J1 ±30° → wrist move → Home (around the Home pose) |
| `Demo_Small_J4zero` | J4 always 0°, all other joints within ±20° of Zero; endless-loop test |

Always run a new program once with **⏭ Step** at low speed before **▶ Run**.

### 7.4b GRIP step and part weight

**+ GRIP** adds a gripper step: `close` / `open` (service `/ferro/gripper`; without a gripper service only the
load is changed), **part kg** = weight the gripper holds from now on (empty = unchanged; `0` on the open step),
and a wait time. The part weight is used by the collision detection (below).

### 7.4c Collision detection (Collision tab)

Same method as the Windows FERRO Studio Collision tab.

1. **Developer** – Program tab → `Record reference (2 cycles)` → ▶ Run. Keep the work area clear, use the real
   tool and put the **real part** in the gripper on the GRIP steps, so the path is trained with that load.
   `Add reference run` records one more run on top (max 10 runs).
2. **Operator / Monitor** – choose the recipe, `Collision: ON` → ▶ Run (or `Collision: off` to run without).
   Collision runs always start at step 1 and use the speed of the recording (the path matches the reference).
3. **Stop** – the motion is cancelled and the arm holds where it is; a red bar shows the joint, the torque and the
   reference. **Reset collision & continue** (or the automatic reset after *after s*; *obstacle: N collisions in T s* - e.g. 3 in 15 s - stops the self reset and asks for a manual reset)
   plans the **same step again** from where the arm stands and the program continues.
4. **Limits** (Collision tab, developer edits): per joint *Use*, *Cap %*, *Min N·m*; allowed deviation =
   the largest of cap % × |reference|, Min N·m, noise k × recorded noise. A stop needs *confirm* samples outside
   the band and an *impulse* (N·m·s) or more than 2 × the allowed value. **Suggest** proposes Min N·m from the
   recorded noise (press Save). Clean cycles are added to the reference (*learn clean cycles*).
5. **Other part weight** – change *part kg* on the GRIP step: the gravity torque of the difference is removed
   before the comparison (URDF kinematics), no new recording needed. Changing points / speeds / steps needs a
   new recording.

Torque comes from `/ferro_driver/drive_states` (real arm, 100 Hz) or `/ferro/state` effort (simulation, 20 Hz);
the guard samples at 50 Hz. Reference files: `~/.ferro_web/collision/<recipe>.coll.json`, limits:
`~/.ferro_web/collision/settings.json`.

### 7.4d Motion profiles (Profiles tab)

Same curves as the Windows FERRO Studio Motion profile tab. MoveIt plans the collision-free **path**, the profile
gives it the **timing** (the planned joint path is re-timed along its length).

| curve | character |
|---|---|
| 7-segment S-curve | jerk-limited; *Smoothness* 0 % = trapezoid corners … 100 % = only jerk phases |
| 7-segment sine S-curve (4.1) | acceleration: half sine rise – dwell – half sine fall, cruise, deceleration the same (area acc = area dec, peaks from Acceleration / Deceleration); smooth jerk starting and ending at zero. Profile **Sine 7-segment** |
| S-shape (sine) | sine-shaped acceleration, no jerk steps |
| Trapezoid | constant acceleration, shortest time |
| Quintic / Septic | 5th / 7th-order polynomial (septic: also zero jerk at the ends, softest) |
| Cycloidal | sine-based rest-to-rest, no cruise phase |

Per profile: Velocity, Acceleration, Deceleration (% of the joint limits × the speed), Smoothness, Jog accel /
braking / smoothing. Saved profiles: New / Duplicate / Save / Delete (operator); preview of position, velocity,
acceleration and jerk of one joint with *compare*. **moves** / **jog** at the top choose the active profiles
("MoveIt timing" = none): every program step can also choose its own curve in the Program tab (the drop-down next
to the speed); steps without one, Home / Zero / Go-to use the *moves* profile, jog steps the *jog* profile.
Library file: `~/.ferro/motion_profiles.json` (shared with `ferro_api` and the Python SDK:
`robot.move_joints(q, profile="Soft quintic")`, REST `"profile"` on every move).

### 7.5 Program file format

```json
{"name": "Recipe_A",
 "points": {"P1": [0, -20, 45, 0, 30, 0], "P2": [35, -5, 60, 0, 25, 10]},
 "steps": [{"type": "home", "speed": 0.2},
           {"type": "ptp",  "point": "P1", "speed": 0.2},
           {"type": "free", "point": "P2", "speed": 0.15},
           {"type": "wait", "s": 1.0},
           {"type": "zero", "speed": 0.2}]}
```

Points are J1…J6 in degrees. Files written by hand can be copied into `~/.ferro_web/programs/`.
Change all speeds of a program at once:

```bash
sed -i -E 's/"speed": *[0-9.]+/"speed": 0.08/g' ~/.ferro_web/programs/Demo_Small_J4zero.json
```

---

## 8. Soak test (long run + recording)

```bash
bash ~/ferro_humble_ws/run/soak_test.sh                          # Demo_Small_J4zero, 60 min, speed 0.15
bash ~/ferro_humble_ws/run/soak_test.sh Demo_Small_J4zero 60 0.08
bash ~/ferro_humble_ws/run/soak_test.sh Demo_Cycle 120 0.1        # program, minutes, speed of the Zero move
```

It logs in as operator, enables, moves to Zero, starts the recording `soak_<program>_<date>`,
runs the program forever and stops + saves after the time. **Ctrl+C** stops at once and saves.
The program speed is the speed in its steps (change it as in 7.5). Results: Graphs → recording,
CSV in `~/.ferro_web/recordings/`, faults on the Errors tab.

---

## 9. Errors

- **Last 24 h / Today / Frequency per hour / Most frequent** cards.
- **Frequency by error type**, **per hour (24 h)** histogram, **by joint**.
- **Event log** with filter and **⤓ CSV**.

Event types: `DRIVE FAULT` (drive alarm with code), `COMM LOST` (drive does not answer),
`LINK LOST` (robot data stream stopped), `WARNING` (guard / MoveIt), `ROBOT`, `COMMAND`
(refused web command), `SESSION`, `RECORD`. Stored in `~/.ferro_web/events.jsonl`.

---

## 10. Connect

- **Signal path**: this screen → robot PC → robot API → drives (CAN); a red node shows where the
  chain is broken.
- **Drives**: on-line, power, CiA-402 state, alarm, temperature per joint.
- **Communication rates**: CAN feedback, joint states, robot API, drive status, web stream (Hz).
- **Robot services**: which robot services are ready.

---

## 11. API

The **API** tab shows the data interface (`web/INTERFACE.md`): ROS 2 topics to subscribe
(`/ferro_web/joint_states`, `/ferro_web/joints_deg`, `/ferro_web/status`, `/ferro_web/events`),
the JSON commands on `/ferro_web/command` (enable, home, zero, goto, jog, teach, set_point,
save_program, select, run, stop …) and the same over HTTP — with Python examples.

Quick examples:

```bash
ros2 topic echo /ferro_web/joints_deg
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"zero\",\"speed\":0.1}"}'
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"run\",\"program\":\"Demo_Cycle\",\"loops\":2}"}'
ros2 topic echo /ferro_web/result --field data
```

---

## 12. What the page does not show

The page and the ROS interface carry only user data: joint position / velocity / acceleration,
torque and the TCP pose (operator), drive status, events, programs and recordings. Kinematics, joint axes, limits,
the URDF text, the dynamic model and the configuration stay on the robot PC; the 3D view receives
only the link meshes and their poses, already computed on the robot PC. Lock the robot PC down
for the plant network:

```bash
echo 'export ROS_LOCALHOST_ONLY=1' >> ~/.bashrc        # ROS 2 traffic stays on the robot PC
sudo ufw default deny incoming && sudo ufw allow 8090/tcp && sudo ufw allow 22/tcp && sudo ufw enable
```

---

## 13. Troubleshooting

| Problem | Fix |
|---|---|
| `Package 'ferro_web' not found` | `source ~/ferro_humble_ws/install/setup.bash` — in `~/.bashrc` the FERRO line must come **after** other workspaces |
| `executable '….py' not found on the libexec directory` | files copied from Windows lost the executable flag: `find ~/ferro_humble_ws/src -path "*/scripts/*" -name "*.py" -exec chmod +x {} \;` |
| Page shows `{"error": "not found"}` | update to ≥ 3.0.1 (symlink-install path check) and restart the launch |
| Topics `/ferro_web/*` not visible | same `ROS_DOMAIN_ID` in every terminal (7); another robot / simulation on the PC uses its own domain |
| 3D view: "3D model not available" | `robot_state_publisher` (`/robot_description`) not running — start the robot launch |
| Communication shows "—" | no CAN feedback: mock / sim mode, or check `ros2 topic hz /ferro_hw/joint_states` and the CANalyst-II (`lsusb | grep 04d8:0053`) |
| Jog refused "another operator has control" | press **take control** in the top bar |
| Jog / run refused "busy" | a motion or program is running — **■ Stop** first |
| Program step "unknown point" | the step uses a point that is not in the program — teach it or fix the name |
| Duplicate package `ferro_web` in colcon | a backup folder is inside `src/` — move `src/ferro_web.backup_*` out of `src/` |

Logs: terminal of the launch, `~/.ros/log/`, events in `~/.ferro_web/events.jsonl`.

---

## 13b. Make a shareable, source-protected release

Give a colleague a ready-to-run FERRO stack (robot + MoveIt + RViz + web page) that they can build
their own ROS 2 nodes on top of — **without** the node source.

```bash
bash ~/ferro_humble_ws/run/make_release.sh
# -> ~/FERRO_ROS2_Humble_v<version>_release.zip   (share this one file)
```

In the ZIP:

| Part | Form |
|---|---|
| ROS 2 node logic (kinematics, IK, SDK, CAN driver, web server, 3D maths) | compiled **bytecode** (`.pyc`, no source) — runs, not editable / not debuggable |
| Robot **URDF** + **SRDF** (xacro), meshes | editable text |
| Web front-end (HTML / CSS / JS) | editable text |
| Config (`ferro_web.yaml`), launch files | editable text |
| `RUN_FERRO.sh`, `INSTALL_DEPS.sh`, `README_RELEASE.md`, `WEB_USER_MANUAL.md`, `ROS2_HTTP_INTERFACE.md` | included |

The recipient (Ubuntu 22.04 + ROS 2 Humble):

```bash
unzip FERRO_ROS2_Humble_v<version>_release.zip && cd FERRO_ROS2_Humble_v<version>_release
bash INSTALL_DEPS.sh          # ROS 2 Humble packages FERRO needs (once)
./RUN_FERRO.sh mock           # robot + MoveIt + RViz + web page   (mock | gz | real)
```

They integrate through the `/ferro_web/*` and `/ferro/*` topics and services (see the API tab /
`ROS2_HTTP_INTERFACE.md`), and can change the robot model (URDF/SRDF) and the web page, but not the
node internals.

**Honest limit:** bytecode is obfuscation, not encryption — a determined expert can decompile it.
For stronger protection use a commercial obfuscator (PyArmor) or port the key nodes to C++.

---

## 14. Files

| Path (robot PC) | Content |
|---|---|
| `~/ferro_humble_ws/src/ferro_web/config/ferro_web.yaml` | port, passwords, speed cap, home pose |
| `~/.ferro_web/programs/*.json` | programs (recipes) |
| `~/.ferro_web/recordings/*.csv` | recordings |
| `~/.ferro_web/events.jsonl` | event log |
| `~/.ferro_web/selected.txt` | program selected for ROS `run` |
| `~/ferro_humble_ws/src/ferro_web/web/INTERFACE.md` | ROS 2 / HTTP interface |
