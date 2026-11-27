#!/usr/bin/env bash
# stops ONLY the launch started by 2_view.sh (not a launch started in another terminal)
for p in $(pgrep -f "run/2_view.sh"); do
  for c in $(pgrep -P $p); do kill -INT $c 2>/dev/null; done
done
sleep 6
pkill -9 -f "run/2_view.sh"
echo "stopped 2_view launch"; ps -eo pid,etime,cmd | grep -E "ros2 launch" | grep -v grep
