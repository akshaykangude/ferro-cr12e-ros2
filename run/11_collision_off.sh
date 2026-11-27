#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
# build the new script into the install space if needed (fast, no-op when already built)
if ! ros2 pkg executables ferro_bringup 2>/dev/null | grep -q ferro_collision_off; then
  echo "installing ferro_collision_off ..."
  rsync -a "$SRC/src/ferro_bringup/" "$WS/src/ferro_bringup/"
  (cd "$WS" && colcon build --packages-select ferro_bringup >/dev/null) && source "$WS/install/setup.bash"
fi
ros2 run ferro_bringup ferro_collision_off.py 2>&1 | tee "$LOGS/11_collision_off.log"
echo; echo "To switch collision checking back ON: double-click 0_stop_all, then 4_session."
