#!/usr/bin/env bash
# FERRO soak test: run a program in an endless loop for N minutes and record everything (20 Hz, NUC side).
#   bash ~/ferro_humble_ws/run/soak_test.sh                          # Demo_Small_J4zero, 60 min
#   bash ~/ferro_humble_ws/run/soak_test.sh Demo_Cycle 30            # other program / minutes
# Needs the robot + web page running (ros2 launch ferro_web web_robot.launch.py robot:=real ...).
# Ctrl+C stops the program and saves the recording at once. E-STOP on the page / arm always works.
PROG="${1:-Demo_Small_J4zero}"; MIN="${2:-60}"; SPEED="${3:-0.15}"
NUC="${FERRO_URL:-http://localhost:8090}"
CFG="${FERRO_WS:-$HOME/ferro_humble_ws}/src/ferro_web/config/ferro_web.yaml"
PASS="${FERRO_PASS:-$(grep -oP 'operator_pin:\s*"\K[^"]+' "$CFG" 2>/dev/null)}"
js() { python3 -c "import sys,json;d=json.load(sys.stdin);print($1)" 2>/dev/null; }
TOK=$(curl -s -X POST "$NUC/api/login" -d "{\"role\":\"operator\",\"pin\":\"$PASS\"}" | js "d.get('token','')")
[ -n "$TOK" ] || { echo "!! login failed - is ferro_web running at $NUC, password right in $CFG?"; exit 1; }
post() { local b="${2:-}"; [ -z "$b" ] && b='{}'; curl -s -X POST -H "X-Token: $TOK" "$NUC$1" -d "$b" | js "('OK  ' if d.get('ok', 'token' in d) else 'FAIL') + ' ' + str(d.get('msg',''))"; }
NAME="soak_${PROG}_$(date +%Y%m%d_%H%M)"
finish() {
  echo; echo "== stopping"
  printf 'program stop:  '; post /api/program/stop
  sleep 3
  printf 'recording:     '; post /api/rec/stop
  echo "== CSV: ~/.ferro_web/recordings/$NAME.csv   (web page: Graphs > $NAME > Open graph)"
  exit 0
}
trap finish INT TERM
echo "== FERRO soak test: $PROG for $MIN min at speed $SPEED  (Ctrl+C = stop + save)"
printf 'take control:  '; post /api/take_control
printf 'enable:        '; post /api/cmd/enable; sleep 2
printf 'zero:          '; post /api/zero "{\"speed\":$SPEED}"
printf 'record:        '; post /api/rec/start "{\"name\":\"$NAME\"}"
printf 'run forever:   '; post /api/program/run "{\"name\":\"$PROG\",\"loops\":0}"
END=$(( $(date +%s) + MIN * 60 ))
while [ "$(date +%s)" -lt "$END" ]; do
  S=$(curl -s "$NUC/api/state?token=$TOK")
  LINE=$(echo "$S" | js "'%s  left %3d min  loop %-4s %-24s rec %6s samples  fault=%s' % (__import__('time').strftime('%H:%M:%S'), ($END-__import__('time').time())//60, d['run']['loop'], d['run']['msg'][:24], d.get('rec',{}).get('n'), d['fault'])")
  printf '\r%s ' "$LINE"
  RUN=$(echo "$S" | js "d['run']['running']")
  [ "$RUN" = "True" ] || { echo; echo "!! program stopped before the end (fault / E-STOP / Stop) - see the Errors tab"; break; }
  sleep 5
done
finish
