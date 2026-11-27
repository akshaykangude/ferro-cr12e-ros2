#!/usr/bin/env bash
# Create the PRIVATE GitHub repo (first time) and push this workspace. Run again after every change.
source "$(dirname "$0")/env.sh"
REPO=${FERRO_REPO:-akshaykangude/ferro-cr12e-ros2}
L="$LOGS/15_push_github.log"
{
echo "=== push $(date)   repo: $REPO (private)"
cd "$SRC" || exit 1
command -v git >/dev/null || { echo "git missing: sudo apt install -y git"; exit 1; }
[ -d .git ] || git init -b main
git config core.filemode false
git config core.autocrlf false
git config user.name  >/dev/null || git config user.name  "Akshay Kangude"
git config user.email >/dev/null || git config user.email "akshaykangude@users.noreply.github.com"
git add -A
git commit -q -m "FERRO update $(date +%Y-%m-%d\ %H:%M)" && echo "committed" || echo "(nothing new to commit)"
git log --oneline | head -3
if ! command -v gh >/dev/null; then
  echo; echo "GitHub CLI not installed. In this window run:"
  echo "   sudo apt install -y gh     &&   gh auth login      (choose GitHub.com, HTTPS, login with browser)"
  echo "then run 15_push_github again."; exit 2
fi
if ! gh auth status >/dev/null 2>&1; then
  echo; echo "Not logged in to GitHub. Starting: gh auth login  (choose GitHub.com, HTTPS, Login with a web browser)"
  gh auth login -h github.com -p https -w || exit 3
  gh auth setup-git
fi
if ! gh repo view "$REPO" >/dev/null 2>&1; then
  gh repo create "$REPO" --private --description "FERRO - Honpine CR-12E-C00 robotic arm on ROS 2 Jazzy: CANopen driver, MoveIt, SDK, REST API, tools, manual" || exit 4
fi
git remote get-url origin >/dev/null 2>&1 || git remote add origin "https://github.com/$REPO.git"
gh auth setup-git >/dev/null 2>&1
git push -u origin main && echo "=== PUSHED: https://github.com/$REPO  (private: $(gh repo view $REPO --json visibility -q .visibility))"
} 2>&1 | tee "$L"
