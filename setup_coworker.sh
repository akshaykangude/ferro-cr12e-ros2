#!/usr/bin/env bash
# FERRO web / UI-UX workspace — one-command setup for a fresh Ubuntu 22.04 PC.
#   bash setup_coworker.sh
# Installs ROS 2 Humble (if missing), then the FERRO dependencies, then builds the workspace.
# Safe to re-run. Asks for your sudo password. Needs internet.
set -e
say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

. /etc/os-release
if [ "$VERSION_ID" != "22.04" ]; then
  echo "!! This needs Ubuntu 22.04 (ROS 2 Humble). Found: $PRETTY_NAME"
  echo "   Install Ubuntu 22.04, or follow https://docs.ros.org/en/humble/Installation.html for your system."
  exit 1
fi

# ---- 1. ROS 2 Humble ---------------------------------------------------------
if [ -f /opt/ros/humble/setup.bash ]; then
  say "ROS 2 Humble already installed — skipping"
else
  say "Installing ROS 2 Humble (this is the big step, ~10-20 min)"
  sudo apt update && sudo apt install -y locales software-properties-common curl
  sudo locale-gen en_US en_US.UTF-8 && sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
  sudo add-apt-repository -y universe
  # current ROS 2 apt source package (ros-infrastructure/ros-apt-source)
  if ! { V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}') \
     && curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${VERSION_CODENAME}_all.deb" \
     && sudo apt install -y /tmp/ros2-apt-source.deb; }; then
    # fallback: classic key + repo
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${VERSION_CODENAME} main" \
      | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
  fi
  sudo apt update
  sudo apt install -y ros-humble-desktop ros-dev-tools
  [ -f /opt/ros/humble/setup.bash ] || { echo "!! ROS 2 Humble install failed. Follow https://docs.ros.org/en/humble/Installation.html then re-run."; exit 1; }
fi

# ---- 2. FERRO dependencies + build ------------------------------------------
say "FERRO dependencies + build"
bash "$HERE/setup_ubuntu_humble.sh"

say "Setup complete."
cat <<'TXT'
Open a NEW terminal, then:

  bash ~/ferro_humble_ws/run/start_ferro.sh mock      # try it first - RViz + MoveIt + web page (no hardware)
  bash ~/ferro_humble_ws/run/start_ferro.sh real      # real arm (plug in the CANalyst-II first)

Then open  http://localhost:8090  in a browser (Operator password is in
~/ferro_humble_ws/src/ferro_web/config/ferro_web.yaml).  Full guide: GET_STARTED.md
TXT
