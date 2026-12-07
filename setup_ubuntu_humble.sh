#!/usr/bin/env bash
#  FERRO v3.0.0 - one-shot setup for Ubuntu 22.04 + ROS 2 Humble (native PC or NUC)
#
#  1) copy this folder (ferro_humble_ws) to the Ubuntu PC, e.g. with a USB stick or git
#  2) bash ferro_humble_ws/setup_ubuntu_humble.sh
#     -> installs MoveIt 2, ros2_control, Gazebo Fortress (ros_gz), CAN tools, builds into ~/ferro_humble_ws
#  Re-run it any time: it only installs what is missing and rebuilds.
set -e
say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
ROS_DISTRO=humble
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${FERRO_WS:-$HOME/ferro_humble_ws}"

grep -q "22.04" /etc/os-release || { echo "!! expected Ubuntu 22.04 (ROS 2 Humble). Found: $(grep PRETTY /etc/os-release)"; exit 1; }
[ -f /opt/ros/humble/setup.bash ] || { echo "!! ROS 2 Humble not found in /opt/ros/humble - install ros-humble-desktop first"; exit 1; }

say "ROS 2 Humble packages: MoveIt 2, ros2_control, Gazebo Fortress bridge, tools"
sudo apt-get update
sudo apt-get install -y \
  ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-joint-state-publisher-gui ros-$ROS_DISTRO-robot-state-publisher \
  ros-$ROS_DISTRO-ros2-control ros-$ROS_DISTRO-ros2-controllers \
  ros-$ROS_DISTRO-moveit ros-$ROS_DISTRO-moveit-planners-ompl ros-$ROS_DISTRO-pilz-industrial-motion-planner \
  ros-$ROS_DISTRO-moveit-configs-utils \
  ros-$ROS_DISTRO-ros-gz ros-$ROS_DISTRO-ign-ros2-control \
  python3-colcon-common-extensions python3-rosdep python3-pip \
  python3-numpy python3-yaml python3-usb python3-pyqt5 python3-pyqtgraph \
  libusb-1.0-0 usbutils rsync git python3-matplotlib
sudo apt-get install -y ros-$ROS_DISTRO-moveit-setup-assistant ros-$ROS_DISTRO-pick-ik || echo "   (optional packages skipped)"

TBRC_APT=1
sudo apt-get install -y ros-$ROS_DISTRO-topic-based-ros2-control || TBRC_APT=0

say "Python packages for the CANalyst-II"
pip3 install --user --upgrade canalystii pyusb

say "udev rule for the CANalyst-II (04d8:0053)"
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="04d8", ATTR{idProduct}=="0053", MODE="0666", GROUP="plugdev"' \
  | sudo tee /etc/udev/rules.d/99-canalyst.rules >/dev/null
sudo usermod -aG plugdev,dialout "$USER" || true
sudo udevadm control --reload-rules 2>/dev/null || true
sudo udevadm trigger 2>/dev/null || true

say "Real-time scheduling permission for ros2_control"
sudo groupadd -f realtime
sudo usermod -aG realtime "$USER"
printf '@realtime - rtprio 98\n@realtime - memlock unlimited\n' | sudo tee /etc/security/limits.d/99-ros-realtime.conf >/dev/null

if [ "$SRC_DIR" != "$WS" ]; then
  say "Copying the workspace to $WS"
  mkdir -p "$WS"
  rsync -a --exclude build --exclude install --exclude log --exclude '__pycache__' "$SRC_DIR/" "$WS/"
fi
if [ "$TBRC_APT" = 0 ] && [ ! -d "$WS/src/topic_based_ros2_control" ]; then
  say "topic_based_ros2_control not in apt -> cloning it into the workspace"
  git clone --depth 1 -b humble https://github.com/PickNikRobotics/topic_based_ros2_control.git "$WS/src/topic_based_ros2_control" || \
  git clone --depth 1 https://github.com/PickNikRobotics/topic_based_ros2_control.git "$WS/src/topic_based_ros2_control"
fi

say "rosdep (fills anything still missing)"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init || true
rosdep update --rosdistro $ROS_DISTRO || true
# shellcheck disable=SC1091
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths "$WS/src" --ignore-src -y --rosdistro $ROS_DISTRO \
  --skip-keys "python3-pyqtgraph python3-usb" || true

find "$WS/src" -path "*/scripts/*" -name "*.py" -exec chmod +x {} \;
find "$WS/run" -name "*.sh" -exec chmod +x {} \; 2>/dev/null || true
say "Building"
cd "$WS"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

if ! grep -q "ferro_humble_ws/install/setup.bash" ~/.bashrc; then
  {
    echo ""
    echo "# FERRO v3.0.0 (ROS 2 Humble)"
    echo "source /opt/ros/humble/setup.bash"
    echo "source $WS/install/setup.bash"
  } >> ~/.bashrc
fi

say "Done. Open a NEW terminal, then try:"
cat <<'TXT'
  ros2 launch ferro_web web_robot.launch.py                  # mock arm + MoveIt + RViz + web page
  ros2 launch ferro_web web_robot.launch.py robot:=gz        # Gazebo Fortress + MoveIt + RViz + web page
  ros2 launch ferro_bringup mock.launch.py                   # MoveIt + RViz only
  ros2 launch ferro_gazebo sim.launch.py                     # Gazebo only
  web page:  http://localhost:8090   (Operator PIN 1234 - change it in src/ferro_web/config/ferro_web.yaml)
TXT
