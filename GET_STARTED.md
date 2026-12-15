# FERRO — Get started (web app + operate the arm)

Guide for setting up the FERRO operator station on a **fresh Ubuntu 22.04 PC** and operating the
Ferro 14R-12P-CAN arm over a **CANalyst-II**. You edit the web front end, run the arm (or a
simulation), and build your own ROS 2 nodes on top.

---

## 0. What you need

- A PC with **Ubuntu 22.04** (ROS 2 Humble runs on 22.04).
- For the real arm: the **CANalyst-II** USB-CAN adapter and the arm powered and wired (CAN1 → J1-J3,
  CAN1 → J4-J6 as well: all six joints on one bus).
- Internet (to install ROS 2 and the dependencies).

> No hardware? You can still run everything in **simulation** (RViz + MoveIt). Skip the CAN steps.

---

## 1. Get the code

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/akshaykangude/ferro-cr12e-ros2.git
cd ferro-cr12e-ros2
```

(This is a public repository — no login or access request needed.)

---

## 2. Set up — one command

```bash
bash setup_coworker.sh
```

This installs **ROS 2 Humble** (if it isn't already), then all the FERRO dependencies (MoveIt,
ros2_control, RViz, CAN tools), and **builds** the workspace into `~/ferro_humble_ws`. It asks for your
sudo password and takes roughly 15-30 minutes the first time. Re-running it later only updates and
rebuilds.

When it finishes it prints the commands below. **Open a new terminal** before the next step (so the new
setup is loaded).

---

## 3. Run it and see it

Try the **simulation** first — it needs no hardware and proves everything works:

```bash
bash ~/ferro_humble_ws/run/start_ferro.sh mock
```

- An **RViz** window opens with the arm and the MoveIt **MotionPlanning** panel.
- After ~20 seconds a browser opens the **operator web page** at **http://localhost:8090**
  (or open it yourself). From another PC on the network: `http://<this-PC-IP>:8090`.
- Log in: **Monitor** to watch, or **Operator** to control. The operator password is in
  `~/ferro_humble_ws/src/ferro_web/config/ferro_web.yaml` (ask Akshay).

In the web page you get: live 3D robot, position / velocity / acceleration / torque graphs, jog
(joint, TCP X Y Z / roll pitch yaw, or go-to a pose), a teach pendant with programs, a recorder, and
an error log. Press Ctrl+C in the terminal to stop.

---

## 4. Run the real arm (CANalyst-II)

1. Plug in the CANalyst-II. If this is the first time, **log out and back in once** (the setup added
   you to the USB group).
2. Check the six drives answer (this moves nothing):
   ```bash
   source /opt/ros/humble/setup.bash && source ~/ferro_humble_ws/install/setup.bash && export ROS_DOMAIN_ID=7
   ros2 run ferro_driver can_doctor
   ```
   You should see nodes 1-6 online. If not, re-plug the adapter and check `lsusb | grep 04d8:0053`.
3. Start the arm + web page (keep the E-STOP within reach):
   ```bash
   bash ~/ferro_humble_ws/run/start_ferro.sh real
   ```
4. In the web page: **Operator** login → **Enable** → **⓪ Zero** or **⌂ Home** at low speed. Then jog,
   teach points and run programs.

> The real arm uses `joint_offsets.yaml` for its calibrated zero. Get the correct one from Akshay — a
> wrong zero means wrong angles.

---

## 5. Edit the front end

The web page is plain HTML/CSS/JS, open to edit:

```bash
nano ~/ferro_humble_ws/src/ferro_web/web/index.html      # or open it in VS Code
```

Save, then reload the browser with **Ctrl+Shift+R** — no rebuild needed. The robot model (URDF) is in
`src/ferro_description/urdf/`, the MoveIt semantics (SRDF) in `src/ferro_moveit_config/config/`.

---

## 6. Build your own ROS 2 nodes on top

The web application publishes its data and takes commands on plain topics, so your own node can
integrate without touching the web code:

```bash
ros2 topic echo /ferro_web/joints_deg                     # position / velocity / acceleration (deg)
ros2 topic echo /ferro_web/status --field data            # robot / drives / program state (JSON)
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\"cmd\":\"home\"}"}'
```

Full list of topics, commands and Python examples: **[`src/ferro_web/web/INTERFACE.md`](src/ferro_web/web/INTERFACE.md)**
(also the **API** tab inside the web page). Complete web manual:
**[`src/ferro_web/docs/WEB_USER_MANUAL.md`](src/ferro_web/docs/WEB_USER_MANUAL.md)**.

---

## 7. Common problems

| Problem | Fix |
|---|---|
| Motors won't **enable** from the terminal / a program **runs with no CAN** / Enable says "simulation: always enabled" | You're in **mock** (simulation). Launch **`real`**: `bash ~/ferro_humble_ws/run/start_ferro.sh real` with the CANalyst-II plugged in. Check the top-bar **mode** badge. |
| Run / Jog / Home refused: *"robot not ready — press Enable first"* | On the real arm, press **Enable** first (and make sure `can_doctor` sees the six drives). This guard is intentional — it stops motion commands going nowhere when the CAN link is down. |
| `Package 'ferro_web' not found` | `source ~/ferro_humble_ws/install/setup.bash` in that terminal (every terminal needs it + `export ROS_DOMAIN_ID=7`) |
| Web page shows `{"error":"not found"}` | restart the launch and reload the browser (Ctrl+Shift+R) |
| 3D view: "model not available" | the robot launch (RViz) must be running |
| `can_doctor`: no drives | re-plug the CANalyst-II; log out/in once; `lsusb | grep 04d8:0053` |
| Topics not visible from your node | same `ROS_DOMAIN_ID=7` in every terminal |

Tip: add this alias so one word loads everything in a new terminal —
```bash
echo "alias ferro='source /opt/ros/humble/setup.bash; source ~/ferro_humble_ws/install/setup.bash; export ROS_DOMAIN_ID=7'" >> ~/.bashrc
```
then just type `ferro` before any `ros2 ...` command.

---

## This repository

Public repo, ROS 2 Humble web/operator workspace for the Ferro 14R-12P-CAN arm:
**https://github.com/akshaykangude/ferro-cr12e-ros2**

Clone it, run `setup_coworker.sh`, then `run/start_ferro.sh`. The full project (Windows app, SDK, Gazebo,
compliance) lives in Akshay's private `FERRO_Product` repository.
