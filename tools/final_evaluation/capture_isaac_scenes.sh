#!/bin/bash
# Actual Isaac Sim screenshots of evaluation scenes: capture_isaac_scenes.sh OUT_DIR WORLD:SCENARIO[:X,Y,YAW] ...
# One plan-only session per scene (start_parking_demo.sh isaac --plan-only: no exploration, the
# robot stays at its start), fixed view cameras from isaac_scene_views.py, capture after the
# scene was spawned and verified, then SIGTERM to that session only. Waits for a free
# workstation first; never runs during an evaluation execution (same simulator check and lock).
D=$(realpath -m "${1:?out dir}"); shift
P=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$P/../.." && pwd)
: "${RIDGEBACK_PERCEPTION_VENV:?set RIDGEBACK_PERCEPTION_VENV}"; : "${DISPLAY:?a display is needed}"
mkdir -p "$D"; cd "$ROOT"
git rev-parse HEAD > "$D/commit.txt"; git status --short >> "$D/commit.txt"
for spec in "$@"; do
  IFS=: read -r W SC POSE <<< "$spec"
  LOG="$D/console_${W}_${SC}.log"
  # dev copy: waits for this user's own simulators only
  while pgrep -u "$(id -u)" -f '(^|/)(isaac_runner\.py|gzserver)( |$)|[/ ]gz sim( |$)' >/dev/null; do timeout 5 tail -n0 -f /dev/null; done
  LOCK="${XDG_RUNTIME_DIR:-/tmp}/ridgeback-parking-${UID}.lock"
  until flock -n "$LOCK" true 2>/dev/null; do timeout 2 tail -n0 -f /dev/null; done
  [ -n "$POSE" ] && export ISAAC_VIEW_START="$POSE"
  python3 -B "$P/isaac_scene_views.py" views "$SC" "$W" "$D/views_${W}_${SC}.json" || { echo "$W $SC views_failed" | tee -a "$D/captures.txt"; continue; }
  export RIDGEBACK_ISAAC_VIEW_CAMERAS="$D/views_${W}_${SC}.json"
  ARGS=("demo_scenario:=$SC" "world:=$W")
  if [ -n "$POSE" ]; then IFS=, read -r X Y YAW <<< "$POSE"; ARGS+=("x:=$X" "y:=$Y" "yaw:=$YAW"); fi
  setsid bash start_parking_demo.sh isaac --plan-only "${ARGS[@]}" > "$LOG" 2>&1 &
  LPID=$!; result=timeout
  for _ in $(seq 300); do
    grep -q 'Created and verified demo scenario' "$LOG" 2>/dev/null && { result=ready; break; }
    grep -qE 'STARTUP_FAILED' "$LOG" 2>/dev/null && { result=startup_failed; break; }
    kill -0 $LPID 2>/dev/null || { result=launch_exited; break; }
    timeout 2 tail -n0 -f /dev/null
  done
  if [ $result = ready ]; then
    timeout 15 tail -n0 -f /dev/null    # let the view cameras render their first frames
    ( source "$P/ros_env.sh" "$ROOT"; timeout 300 python3 -B "$P/isaac_scene_views.py" capture "$SC" "$W" "$RIDGEBACK_ISAAC_VIEW_CAMERAS" "$D" ) >> "$D/capture.log" 2>&1 \
      && result=captured || result=capture_incomplete
  fi
  kill -TERM -- -$LPID 2>/dev/null
  for _ in $(seq 60); do ps -eo sid= | awk -v g=$LPID '$1==g' | grep -q . || break; timeout 1 tail -n0 -f /dev/null; done
  ps -eo sid= | awk -v g=$LPID '$1==g' | grep -q . && kill -KILL -- -$LPID 2>/dev/null
  unset RIDGEBACK_ISAAC_VIEW_CAMERAS
  echo "$W $SC $result" | tee -a "$D/captures.txt"
done
