#!/usr/bin/env bash
source "$(dirname "$0")/env.sh"
{
echo "=== update + build $(date)"
rsync -a --exclude build --exclude install --exclude log --exclude '__pycache__' --exclude run "$SRC/" "$WS/"
find "$WS/src" -newermt "now" -exec touch -h -c {} + 2>/dev/null || true
cd "$WS" && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -Wno-deprecated "-DCMAKE_CXX_FLAGS=-Wno-deprecated-declarations"
echo "=== BUILD EXIT $?"
} 2>&1 | tee "$LOGS/1_build.log"
