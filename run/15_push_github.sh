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
export PATH="$HOME/.local/bin:$PATH"
if ! command -v gh >/dev/null; then
  echo "installing the official GitHub CLI into ~/.local/bin (no sudo) ..."
  mkdir -p "$HOME/.local/bin" /tmp/ghcli && cd /tmp/ghcli || exit 2
  TAG=$(curl -fsSL https://api.github.com/repos/cli/cli/releases/latest | python3 -c "import sys,json;print(json.load(sys.stdin)['tag_name'])") || { echo "cannot reach api.github.com"; exit 2; }
  V=${TAG#v}
  curl -fsSL -o gh.tgz "https://github.com/cli/cli/releases/download/$TAG/gh_${V}_linux_amd64.tar.gz" || { echo "download failed"; exit 2; }
  tar xzf gh.tgz && cp "gh_${V}_linux_amd64/bin/gh" "$HOME/.local/bin/gh" && chmod +x "$HOME/.local/bin/gh"
  cd "$SRC"; echo "installed: $(gh --version | head -1)"
fi
if ! gh auth status >/dev/null 2>&1; then
  printf '#!/bin/sh\ncmd.exe /c start "" "$1" >/dev/null 2>&1\n' > "$HOME/.local/bin/winbrowser"; chmod +x "$HOME/.local/bin/winbrowser"
  echo; echo ">>> GitHub login: copy the one-time code below, the browser opens github.com/login/device - paste it and approve."
  BROWSER="$HOME/.local/bin/winbrowser" gh auth login -h github.com -p https -w -s repo </dev/null || exit 3
  gh auth setup-git
fi
if ! gh repo view "$REPO" >/dev/null 2>&1; then
  gh repo create "$REPO" --private --description "FERRO - Honpine CR-12E-C00 robotic arm on ROS 2 Jazzy: CANopen driver, MoveIt, SDK, REST API, tools, manual" || exit 4
fi
git remote get-url origin >/dev/null 2>&1 || git remote add origin "https://github.com/$REPO.git"
gh auth setup-git >/dev/null 2>&1
git push -u origin main && echo "=== PUSHED: https://github.com/$REPO  (private: $(gh repo view $REPO --json visibility -q .visibility))"
} 2>&1 | tee "$L"
