#!/usr/bin/env bash
# Upload ONLY the FERRO ROS 2 Humble workspace (+ docs + results) to GitHub.
#   bash ~/ferro_humble_ws/run/publish_github.sh                       # akshaykangude/FERRO_Product, branch ros2-humble
#   bash ~/ferro_humble_ws/run/publish_github.sh <repo-url> <branch>
# The branch contains only this workspace (no Windows app, no SDK copies). build/ install/ log/ are not uploaded.
# Login: GitHub asks for user name + a personal access token (Settings > Developer settings > Tokens, scope "repo"),
# or run `gh auth login` once if the GitHub CLI is installed.
set -e
REPO="${1:-https://github.com/akshaykangude/FERRO_Product.git}"
BRANCH="${2:-ros2-humble}"
WS="${FERRO_WS:-$HOME/ferro_humble_ws}"
STAGE="$HOME/.ferro_publish"
VER="$(grep -oP '<version>\K[^<]+' "$WS/src/ferro_web/package.xml")"

echo "== 1/4 graphs + data -> $WS/results"
python3 "$WS/run/export_results.py" --out "$WS/results" || echo "   (export skipped)"

echo "== 2/4 collecting the workspace (no build/install/log, no Windows tools)"
if [ -d "$STAGE/.git" ]; then
  git -C "$STAGE" fetch -q origin "$BRANCH" 2>/dev/null || true
else
  rm -rf "$STAGE"; mkdir -p "$STAGE"; git -C "$STAGE" init -q
  git -C "$STAGE" remote add origin "$REPO"
  if git -C "$STAGE" fetch -q origin "$BRANCH" 2>/dev/null; then
    git -C "$STAGE" checkout -q -b "$BRANCH" FETCH_HEAD
  else
    git -C "$STAGE" checkout -q --orphan "$BRANCH"
  fi
fi
rsync -a --delete --exclude .git \
  --exclude build/ --exclude install/ --exclude log/ --exclude __pycache__/ --exclude '*.pyc' \
  --exclude 'src/*.backup_*' --exclude 'setup_wsl.sh' \
  --include 'run/' --include 'run/soak_test.sh' --include 'run/start_ferro.sh' \
  --include 'run/export_results.py' --include 'run/publish_github.sh' --include 'run/make_release.sh' --exclude 'run/*' \
  "$WS/" "$STAGE/"

echo "== 3/4 commit"
cd "$STAGE"
git config user.name >/dev/null 2>&1 || git config user.name "$(whoami)"
git config user.email >/dev/null 2>&1 || git config user.email "$(whoami)@$(hostname)"
git add -A
if git diff --cached --quiet; then
  echo "   nothing changed since the last upload"
else
  git commit -q -m "FERRO ROS 2 Humble workspace v$VER: ferro_web operator page, docs, results $(date +%Y-%m-%d)

- ROS 2 Humble (Ubuntu 22.04) port of the FERRO workspace
- ferro_web: live 3D, graphs incl. torque, jog, teach pendant, forever loop, recorder + playback,
  error frequency, communication rates, ROS 2 / HTTP interface, password login
- docs: src/ferro_web/docs/WEB_USER_MANUAL.md, web/INTERFACE.md, HUMBLE_PORT.md, SOAK_TEST.md
- results/: recordings (CSV + graphs), programs, event log

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01ADvFE52WiGCpRkJf4tneQa"
  echo "   committed: $(git log --oneline -1)"
fi
git tag -f "ros2-humble-v$VER" >/dev/null

echo "== 4/4 push to $REPO  branch $BRANCH"
git push -u origin "$BRANCH"
git push -f origin "ros2-humble-v$VER"
echo "== done: ${REPO%.git}/tree/$BRANCH"
