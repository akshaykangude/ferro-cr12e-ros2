#!/usr/bin/env bash
# Build a shareable, source-protected FERRO ROS 2 release ZIP.
#   bash ~/ferro_humble_ws/run/make_release.sh
# Produces  ~/FERRO_ROS2_Humble_v<ver>_release.zip  (give this one file to anyone).
#
#   PROTECTED  (compiled to Python bytecode .pyc, source removed - not plain text, not normally
#              editable or debuggable): all ROS 2 node logic (kinematics, SDK, driver, web server, ...).
#   EDITABLE   (kept as text): robot URDF + SRDF (xacro), the web front-end (HTML/CSS/JS),
#              the config (ferro_web.yaml), the launch files.
# The recipient unzips, installs the ROS 2 deps once, and runs it - NO rebuild needed.
# Target: Ubuntu 22.04 + ROS 2 Humble + Python 3.10, x86_64 (same as this PC).
#
# HONEST NOTE: .pyc is obfuscation, NOT encryption. A determined expert can decompile it.
# For stronger protection use a commercial obfuscator (PyArmor) or port the key nodes to C++.
set -e
WS="${FERRO_WS:-$HOME/ferro_humble_ws}"
VER="$(grep -oP '<version>\K[^<]+' "$WS/src/ferro_web/package.xml")"
NAME="FERRO_ROS2_Humble_v${VER}_release"
OUT="${1:-$HOME/$NAME}"
PKGS="ferro_msgs ferro_description ferro_moveit_config ferro_sdk ferro_driver ferro_monitor ferro_bringup ferro_gazebo ferro_web"
[ -f /opt/ros/humble/setup.bash ] || { echo "!! ROS 2 Humble not found"; exit 1; }
command -v zip >/dev/null || { echo "installing zip ..."; sudo apt-get install -y zip >/dev/null; }
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

echo "== 1/5 build (Release, bytecode-optimised) into the release folder"
rm -rf "$OUT"; mkdir -p "$OUT"
cd "$WS"
colcon build --packages-select $PKGS --build-base "$OUT/.build" --install-base "$OUT/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
rm -rf "$OUT/.build"

echo "== 2/5 protect the Python node logic (compile -> bytecode, remove source)"
python3 - "$OUT/install" <<'PY'
import os, sys, py_compile
root = sys.argv[1]; prot = 0; kept = 0
for dp, _dirs, files in os.walk(root):
    in_pkg = (os.sep + "site-packages" + os.sep) in (dp + os.sep)
    for f in files:
        if not f.endswith(".py"):
            continue
        p = os.path.join(dp, f)
        if not in_pkg:                      # launch / scripts / params stay runnable + editable
            kept += 1; continue
        try:
            py_compile.compile(p, cfile=p + "c", doraise=True, optimize=2)   # -> module.pyc (sourceless)
            os.remove(p); prot += 1
        except Exception as e:              # noqa: BLE001
            print("  skip", p, e)
for dp, _dirs, files in os.walk(root):      # drop __pycache__ (we use the sourceless .pyc beside the module)
    if os.path.basename(dp) == "__pycache__":
        for f in files:
            os.remove(os.path.join(dp, f))
print("  protected %d node modules, kept %d launch/script files editable" % (prot, kept))
PY

echo "== 3/5 runner + dependency installer"
cp "$WS/joint_offsets.yaml" "$OUT/" 2>/dev/null || true
cat > "$OUT/RUN_FERRO.sh" <<'EOF'
#!/usr/bin/env bash
# Start FERRO: robot + MoveIt planner + RViz + operator web page.  ./RUN_FERRO.sh [mock|real|gz]
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HERE/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
MODE="${1:-mock}"; EXTRA=()
[ "$MODE" = real ] && EXTRA+=("offsets_file:=$HERE/joint_offsets.yaml")
echo "FERRO $MODE | web page http://localhost:8090 | Ctrl+C = stop"
( sleep 20; xdg-open http://localhost:8090 >/dev/null 2>&1 || true ) &
exec ros2 launch ferro_web web_robot.launch.py robot:="$MODE" "${EXTRA[@]}"
EOF
chmod +x "$OUT/RUN_FERRO.sh"
cat > "$OUT/INSTALL_DEPS.sh" <<'EOF'
#!/usr/bin/env bash
# Install the ROS 2 Humble packages FERRO needs at run time (MoveIt, ros2_control, Gazebo, CAN). Run once.
sudo apt update && sudo apt install -y \
  ros-humble-moveit ros-humble-moveit-planners-ompl ros-humble-pilz-industrial-motion-planner \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher-gui ros-humble-rviz2 \
  ros-humble-ros-gz ros-humble-ign-ros2-control ros-humble-topic-based-ros2-control \
  python3-usb python3-pyqt5 python3-pyqtgraph libusb-1.0-0
EOF
chmod +x "$OUT/INSTALL_DEPS.sh"

echo "== 4/5 docs + where-to-edit pointers"
cp "$WS/src/ferro_web/docs/WEB_USER_MANUAL.md" "$OUT/WEB_USER_MANUAL.md" 2>/dev/null || true
cp "$WS/src/ferro_web/web/INTERFACE.md" "$OUT/ROS2_HTTP_INTERFACE.md" 2>/dev/null || true
WEB="install/ferro_web/share/ferro_web/web"
URDF="install/ferro_description/share/ferro_description/urdf"
SRDF="install/ferro_moveit_config/share/ferro_moveit_config/config/ferro.srdf.xacro"
CFG="install/ferro_web/share/ferro_web/config/ferro_web.yaml"
cat > "$OUT/README_RELEASE.md" <<EOF
# FERRO — Honpine CR-12E-C00 · ROS 2 Humble release v${VER}

A ready-to-run FERRO robot stack: real arm (CANalyst-II) or simulation, MoveIt planner, RViz and a
browser operator station (live 3D, graphs, jog, teach pendant, recorder). Build your own ROS 2 nodes
on top using the \`/ferro_web/*\` and \`/ferro/*\` topics and services (see ROS2_HTTP_INTERFACE.md).

**Target:** Ubuntu 22.04 · ROS 2 Humble · Python 3.10 · x86_64.

## Install (once)

\`\`\`bash
unzip ${NAME}.zip && cd ${NAME}
bash INSTALL_DEPS.sh          # ROS 2 Humble packages FERRO needs (asks for sudo)
\`\`\`

(ROS 2 Humble itself: https://docs.ros.org/en/humble/Installation.html — \`ros-humble-desktop\`.)

## Run — robot + MoveIt + RViz + web page

\`\`\`bash
./RUN_FERRO.sh mock          # simulation (no hardware)
./RUN_FERRO.sh gz            # Gazebo Fortress
./RUN_FERRO.sh real          # real arm (CANalyst-II; edit joint_offsets.yaml for your zero)
\`\`\`

RViz opens with the MoveIt MotionPlanning panel. The browser opens **http://localhost:8090**
(from another PC: http://<this-PC-IP>:8090). Operator password: see \`$CFG\`.
Full guide: **WEB_USER_MANUAL.md**.

## Use it from your own ROS 2 nodes

\`\`\`bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=7
ros2 topic echo /ferro_web/joints_deg                 # position/velocity/acceleration (deg)
ros2 topic pub --once /ferro_web/command std_msgs/msg/String '{data: "{\\"cmd\\":\\"home\\"}"}'
ros2 topic list | grep ferro                          # all FERRO topics
\`\`\`

Interfaces, commands and Python examples: **ROS2_HTTP_INTERFACE.md**.

## What you can edit (kept as text in this release)

| Edit | File |
|---|---|
| Web front-end (page look & behaviour) | \`$WEB/index.html\` |
| Robot model (links, joints, meshes)   | \`$URDF/ferro.urdf.xacro\`, \`$URDF/ferro_macro.xacro\` |
| MoveIt semantics / named poses        | \`$SRDF\` |
| Web settings (port, password, speed)  | \`$CFG\` |
| Launch wiring                         | \`install/ferro_web/share/ferro_web/launch/\` |

Edit and just relaunch — no rebuild. The web page is read fresh each load (Ctrl+Shift+R).

## What is protected

All ROS 2 **node logic** (kinematics, inverse kinematics, the SDK, the CAN driver, the web server,
the 3D pose maths) ships as compiled Python **bytecode** (\`.pyc\`, no source) — it runs, but is not
plain text and cannot be edited or stepped through normally. The data interface above is everything a
new developer needs to build on top, without the internals.

> Note: bytecode is obfuscation, not encryption; a determined expert can decompile it.

## Troubleshooting

- \`Package 'ferro_web' not found\` → \`source install/setup.bash\` in that terminal.
- Topics not visible from another node → same \`ROS_DOMAIN_ID\` (7) in every terminal.
- No 3D model / "model not available" → the robot launch (robot_state_publisher) must be running.
- Real arm not moving → \`lsusb | grep 04d8:0053\` (CANalyst-II), and the zero in \`joint_offsets.yaml\`.
EOF

echo "== 5/5 zip"
cd "$(dirname "$OUT")"
rm -f "$NAME.zip"
zip -rqy "$NAME.zip" "$(basename "$OUT")"
SZ=$(du -h "$NAME.zip" | cut -f1)
echo
echo "== DONE: $(pwd)/$NAME.zip  ($SZ)"
echo "   share this one file. The recipient: unzip, bash INSTALL_DEPS.sh, ./RUN_FERRO.sh mock"
