#!/usr/bin/env bash
# =====================================================================================
#  FERRO (Honpine CR-12E-C00) - one-shot setup for WSL2 Ubuntu 24.04 + ROS 2 Jazzy
#
#  From Windows the workspace lives in  Documents\project\ferro_jazzy_ws
#  In Ubuntu (WSL) run:
#     bash /mnt/c/Users/<you>/Documents/project/ferro_jazzy_ws/setup_wsl.sh
#  It copies the sources to ~/ferro_jazzy_ws (building on /mnt/c is slow and breaks symlinks),
#  installs everything and builds. Run it again after you change files on the Windows side.
# =====================================================================================
set -eo pipefail
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${FERRO_WS:-$HOME/ferro_jazzy_ws}"
ROS_DISTRO=jazzy
say() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

if ! grep -q "24.04" /etc/os-release; then
  echo "!! expected Ubuntu 24.04 (ROS 2 Jazzy). Found: $(grep PRETTY /etc/os-release)"; exit 1
fi

# ------------------------------------------------------------------ ROS 2 Jazzy apt repo
if [ ! -f /opt/ros/$ROS_DISTRO/setup.bash ]; then
  say "Adding the ROS 2 apt repository"
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
fi

say "Installing ROS 2 Jazzy desktop, MoveIt 2, Gazebo Harmonic, ros2_control (takes a while the first time)"
sudo apt-get update
sudo apt-get install -y \
  ros-$ROS_DISTRO-desktop ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-joint-state-publisher-gui \
  ros-$ROS_DISTRO-robot-state-publisher \
  ros-$ROS_DISTRO-ros2-control ros-$ROS_DISTRO-ros2-controllers \
  ros-$ROS_DISTRO-moveit ros-$ROS_DISTRO-moveit-planners-ompl ros-$ROS_DISTRO-pilz-industrial-motion-planner \
  ros-$ROS_DISTRO-ros-gz ros-$ROS_DISTRO-gz-ros2-control \
  python3-colcon-common-extensions python3-rosdep python3-pip \
  python3-numpy python3-yaml python3-usb python3-pyqt5 python3-pyqtgraph \
  libusb-1.0-0 usbutils rsync git
# optional extras (not fatal if a mirror lacks them)
sudo apt-get install -y ros-$ROS_DISTRO-moveit-setup-assistant ros-$ROS_DISTRO-warehouse-ros-sqlite ros-$ROS_DISTRO-pick-ik ros-$ROS_DISTRO-realsense2-camera ros-$ROS_DISTRO-realsense2-description || \
  echo "   (optional packages skipped)"

# topic_based_ros2_control: apt if available, else build from source in the workspace
TBRC_APT=1
sudo apt-get install -y ros-$ROS_DISTRO-topic-based-ros2-control || TBRC_APT=0

say "Python packages for the CANalyst-II"
pip3 install --break-system-packages --upgrade canalystii pyusb

# ------------------------------------------------------------------ USB access for CANalyst-II
say "udev rule for the CANalyst-II (04d8:0053) - lets you open it without sudo"
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="04d8", ATTR{idProduct}=="0053", MODE="0666", GROUP="plugdev"' \
  | sudo tee /etc/udev/rules.d/99-canalyst.rules >/dev/null
sudo usermod -aG plugdev,dialout "$USER" || true
(sudo service udev restart 2>/dev/null || sudo /lib/systemd/systemd-udevd --daemon 2>/dev/null || true)
sudo udevadm control --reload-rules 2>/dev/null || true
sudo udevadm trigger 2>/dev/null || true

# ------------------------------------------------------------------ real-time priority for ros2_control
# (removes "Could not enable FIFO RT scheduling policy"; takes effect after `wsl --shutdown` in PowerShell)
say "Real-time scheduling permission for ros2_control"
sudo groupadd -f realtime
sudo usermod -aG realtime "$USER"
printf '@realtime - rtprio 98\n@realtime - memlock unlimited\n' | sudo tee /etc/security/limits.d/99-ros-realtime.conf >/dev/null

# ------------------------------------------------------------------ workspace
say "Copying the workspace to $WS"
mkdir -p "$WS"
rsync -a --delete --exclude build --exclude install --exclude log --exclude '__pycache__' \
  "$SRC_DIR/" "$WS/"
if [ "$TBRC_APT" = 0 ] && [ ! -d "$WS/src/topic_based_ros2_control" ]; then
  say "topic_based_ros2_control not in apt -> cloning it into the workspace"
  git clone --depth 1 -b main https://github.com/PickNikRobotics/topic_based_ros2_control.git "$WS/src/topic_based_ros2_control"
fi

say "rosdep (fills anything still missing)"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init || true
rosdep update --rosdistro $ROS_DISTRO || true
# shellcheck disable=SC1090
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths "$WS/src" --ignore-src -y --rosdistro $ROS_DISTRO \
  --skip-keys "python3-pyqtgraph python3-usb" || true

# files copied from Windows can carry timestamps a little in the future (Windows clock ahead of WSL)
# -> "Clock skew detected" in make. Reset only those files to "now".
find "$WS/src" "$WS/setup_wsl.sh" -newermt "now" -exec touch -h -c {} + 2>/dev/null || true

say "Building"
cd "$WS"
# -DBUILD_TESTING=OFF + -Wno-deprecated*: no test-only deps and no third-party deprecation noise
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -Wno-deprecated \
  "-DCMAKE_CXX_FLAGS=-Wno-deprecated-declarations"

# ------------------------------------------------------------------ shell setup
if ! grep -q "ferro_jazzy_ws/install/setup.bash" ~/.bashrc; then
  {
    echo ""
    echo "# FERRO / ROS 2 Jazzy"
    echo "source /opt/ros/$ROS_DISTRO/setup.bash"
    echo "[ -f $WS/install/setup.bash ] && source $WS/install/setup.bash"
    echo "export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-0}"
  } >> ~/.bashrc
fi

say "DONE. Open a NEW Ubuntu terminal, then for example:"
cat <<'EOF'
  ros2 launch ferro_description display.launch.py                  # just look at the robot (RViz + sliders)
  ros2 launch ferro_bringup mock.launch.py ee:=gripper_2f           # MoveIt + RViz, no simulator (fastest)
  ros2 launch ferro_gazebo sim.launch.py ee:=gripper_3f camera:=true   # Gazebo Harmonic + MoveIt + RViz
  ros2 launch ferro_bringup real.launch.py transport:=sim monitor:=true  # REAL stack against simulated drives
  ros2 launch ferro_bringup real.launch.py monitor:=true            # REAL ARM (CANalyst attached with usbipd)
  ros2 run ferro_monitor ferro_monitor                              # live plots / status
  ros2 run ferro_compliance ferro_limits                            # joint window + every layer holding it
  ros2 run ferro_compliance ferro_compliance --motion               # compliance tests -> ~/ferro_reports/
  ros2 run ferro_driver can_doctor                                  # read-only CAN check of all 6 drives
EOF
