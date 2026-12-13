#!/bin/bash
# One final-evaluation EXECUTION: run_eval_mission.sh gz|isaac SCENARIO EXECUTION_DIR
#
#  * the execution directory must not exist (never overwritten); execution.json is written
#    first, so even a hard kill leaves a persistent record of the execution;
#  * recorders start BEFORE the robot stack (bag, Gazebo truth over gz-transport, sim watch,
#    localization frames) and stop AFTER it; their crashes are detected while the mission runs;
#  * limits: simulation time (SIM_LIMIT_S, sim_watch.py exit 3) and wall clock (WALL_LIMIT_S);
#  * SIGINT/SIGTERM: the same teardown runs and result.json records termination=interrupted;
#  * after teardown the bag is extracted (EXECUTION_DIR/extracted) and integrity.py judges the
#    recording relative to the stages that occurred; result.json combines both.
# result.json classification: infrastructure_failure true (recording/orchestration failed:
# workstation busy, manifest or snapshot failed, recorder/truth/sim-watch crash, extraction or
# integrity problems), false (mission terminal state or timeout with a complete recording), or
# null with needs_review (the stack exited without a terminal state: simulator crash or software
# crash cannot be told apart automatically). Interrupted executions are never eligible.
# termination=startup_failed (infrastructure): the launch reported that the parking startup
# prerequisites failed before any mission state; the stack is torn down at once instead of
# waiting for the launch to exit (pilot 2026-12-06: a launch hung in its own shutdown after a
# startup failure and was only ended by the wall limit).
# Ground truth only goes to files read by the offline evaluator; no robot node subscribes to it.
#
# Every ROS subprocess initializes the real workspace through ros_env.sh, which disables nounset
# only while install/setup.bash is sourced (first pilot: `set -u` aborted every recorder).
# effective_environment.json records the communication settings each process actually had
# (/proc/PID/environ); manifest.json separates the caller's from the effective environment.
# process_before.json / process_check.json: this user's ROS 2 daemons before, and after teardown
# any process left in the execution directory or the stack session (recorded, never signalled).
# SMOKE_TEST=1: manifest, recorders and a parameter-dump environment check only; the robot stack
#   and the simulator are never launched (smoke_result.json; never a benchmark execution).
#
# Environment: EXECUTION_ID, TRIAL_ID, PROTOCOL (yaml path), PROTOCOL_ENTRY (JSON), WORLD,
#   START_X/START_Y/START_YAW (both backends), NOISE_SEED (Isaac odometry noise), SIM_LIMIT_S (900), WALL_LIMIT_S (1800),
#   WAIT_FREE_S (600), SAVE_LOCALIZATION_FRAMES (1), DRY_RUN=1, RIDGEBACK_PERCEPTION_VENV, DISPLAY.
# Synthetic tests only: EVAL_TEST_STUBS=1 with TEST_BAG_CMD, TEST_TRUTH_CMD, TEST_WATCH_CMD,
#   TEST_LAUNCH_CMD, TEST_MANIFEST_CMD, TEST_POST_CMD replacing the simulator-facing commands.
set -u
B=${1:?gz|isaac}; SC=${2:?scenario}; D=$(realpath -m "${3:?execution dir}")
P=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$P/../.." && pwd)
EXECUTION_ID=${EXECUTION_ID:-$(basename "$D")}; TRIAL_ID=${TRIAL_ID:-$EXECUTION_ID}; WORLD=${WORLD:-parking_demo}
SIM_LIMIT_S=${SIM_LIMIT_S:-900}; WALL_LIMIT_S=${WALL_LIMIT_S:-1800}; WAIT_FREE_S=${WAIT_FREE_S:-600}
STUB=${EVAL_TEST_STUBS:-0}; SMOKE=${SMOKE_TEST:-0}
EVAL_CALLER_ENV=$(python3 -B -c "import json,os; print(json.dumps({k: os.environ.get(k) for k in ('RMW_IMPLEMENTATION','ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','GZ_PARTITION','GZ_IP','CYCLONEDDS_URI','ROS_DISTRO','AMENT_PREFIX_PATH')}))")
export EVAL_CALLER_ENV
case "$B" in gz|isaac) ;; *) echo "backend must be gz or isaac" >&2; exit 2 ;; esac
LAUNCH_ARGS=("demo_scenario:=$SC" "world:=$WORLD")
# Both backends read the spawn pose from x:=/y:=/yaw:= (Isaac: backend.launch.py -> runner --spawn).
if [ -n "${START_X:-}" ]; then LAUNCH_ARGS+=("x:=$START_X" "y:=${START_Y:?}" "yaw:=${START_YAW:?}"); fi
if [ "$B" = isaac ] && [ -n "${NOISE_SEED:-}" ]; then LAUNCH_ARGS+=("noise_seed:=$NOISE_SEED"); fi
# D4: Isaac records robot contacts with G1 and scene objects (contact_recorder.py); the evaluator reads them.
if [ "$B" = isaac ] && [ "${RECORD_CONTACTS:-1}" != 0 ]; then LAUNCH_ARGS+=("contacts_csv:=$D/isaac_contacts.csv"); fi
# Development pilots (validation stage 2026-12-10): extra key:=value launch arguments, word-split.
if [ -n "${DEV_EXTRA_LAUNCH_ARGS:-}" ]; then for a in $DEV_EXTRA_LAUNCH_ARGS; do LAUNCH_ARGS+=("$a"); done; fi
for a in "${LAUNCH_ARGS[@]}"; do case "$a" in --parallel*) echo "--parallel refused" >&2; exit 2 ;; esac; done
mapfile -t TOPICS < <(python3 -B -c "
import yaml
d=yaml.safe_load(open('$P/protocol/topics.yaml'))
print('\n'.join(t['topic'] for t in d['common'] + (d['isaac_only'] if '$B'=='isaac' else [])))")
ROS_ENV="source '$P/ros_env.sh' '$ROOT'"     # real workspace setup; nounset restored afterwards
GZ_ENV="export GZ_PARTITION=ridgeback-parking-$(id -u)-83 GZ_IP=127.0.0.1"
BAG_CMD="ros2 bag record -s mcap -o '$D/bag' --qos-profile-overrides-path '$P/protocol/qos_overrides.yaml' --topics ${TOPICS[*]}"
TRUTH_CMD="python3 -B $P/gz_truth_logger.py '$D/gz_truth.csv' --world $WORLD"
TRUTH_LOG=gz_truth.log
if [ "$B" = isaac ]; then   # G1/object stage poses over the simulator's scene service (ROS, evaluation only)
  TRUTH_CMD="python3 -B $P/isaac_truth_logger.py '$D/isaac_entities.csv'"; TRUTH_LOG=isaac_truth.log; fi
WATCH_CMD="python3 -B $P/sim_watch.py '$D/sim_watch.json' --sim-limit-s $SIM_LIMIT_S"
FRAMES_CMD="python3 -B $P/localization_frame_saver.py '$D/localization_frames'"
LAUNCH_CMD="bash start_parking_demo.sh $B ${LAUNCH_ARGS[*]}"
MANIFEST_CMD="python3 -B $P/write_manifest.py '$D/manifest.json' --execution-id '$EXECUTION_ID' --trial-id '$TRIAL_ID' --simulator $B --scenario $SC ${PROTOCOL:+--protocol '$PROTOCOL'} --protocol-entry \"\${PROTOCOL_ENTRY:-null}\" --launch-args ${LAUNCH_ARGS[*]}"
ENV_REC="python3 -B $P/record_env.py '$D/effective_environment.json'"
POST_CMD="$ROS_ENV && python3 -B -s $P/evaluator/extract_run.py '$D/bag' '$D/extracted'"
if [ "$STUB" = 1 ]; then
  BAG_CMD=${TEST_BAG_CMD:?}; TRUTH_CMD=${TEST_TRUTH_CMD:?}; WATCH_CMD=${TEST_WATCH_CMD:?}; LAUNCH_CMD=${TEST_LAUNCH_CMD:?}
  MANIFEST_CMD=${TEST_MANIFEST_CMD:?}; POST_CMD=${TEST_POST_CMD:-true}; GZ_ENV=true
  [ "${TEST_REAL_ROS_ENV:-0}" = 1 ] || ROS_ENV=true
  SAVE_LOCALIZATION_FRAMES=0; WAIT_FREE_S=0
fi
if [ "${DRY_RUN:-0}" = 1 ]; then
  echo "[dry-run] $EXECUTION_ID (trial $TRIAL_ID): would create $D (refused if it exists)"
  echo "[dry-run]   ROS environment of every ROS subprocess: $ROS_ENV"
  echo "[dry-run]   wait <= ${WAIT_FREE_S}s for no simulator and the demo lock; manifest (in that environment): $MANIFEST_CMD"
  echo "[dry-run]   recorder: $BAG_CMD"
  [ "$B" = gz ] && echo "[dry-run]   truth: ($GZ_ENV; $TRUTH_CMD)"
  [ "$B" = isaac ] && echo "[dry-run]   truth: ($ROS_ENV; $TRUTH_CMD)"
  echo "[dry-run]   sim watch: $WATCH_CMD"
  [ "${SAVE_LOCALIZATION_FRAMES:-1}" = 1 ] && echo "[dry-run]   frames: $FRAMES_CMD"
  echo "[dry-run]   launch (after recorders are listening): setsid $LAUNCH_CMD"
  echo "[dry-run]   limits: simulation ${SIM_LIMIT_S}s, wall ${WALL_LIMIT_S}s; SIGINT/SIGTERM -> teardown + interrupted"
  echo "[dry-run]   after teardown: $POST_CMD; integrity.py; result.json"
  exit 0
fi
if [ "$STUB" != 1 ] && [ "$SMOKE" != 1 ]; then : "${RIDGEBACK_PERCEPTION_VENV:?set RIDGEBACK_PERCEPTION_VENV}"; export DISPLAY="${DISPLAY:?a display is needed}"; fi
if [ -e "$D" ]; then echo "execution directory exists, refusing to overwrite: $D" >&2; exit 4; fi
mkdir -p "$D"; cd "$ROOT"
T0=$(date +%s.%N)
python3 -B -c "import json,sys,time; json.dump({'execution_id':sys.argv[1],'trial_id':sys.argv[2],'simulator':sys.argv[3],'scenario':sys.argv[4],'started_wall_s':time.time()}, open(sys.argv[5],'w'), indent=1)" \
  "$EXECUTION_ID" "$TRIAL_ID" "$B" "$SC" "$D/execution.json"
python3 -B "$P/process_check.py" before "$D" > "$D/process_check.log" 2>&1   # this user's ROS 2 daemons

PIDS=(); RPID=; TPID=; WPID=; FPID=; LPID=; TORN=0; FINAL=0
CRASH_RECORDER=0; CRASH_TRUTH=0; CRASH_WATCH=0; WATCH_CODE=
alive() { [ -n "$1" ] && kill -0 "$1" 2>/dev/null; }
teardown() {   # idempotent: the stack first (its end is recorded), then the recorders
  [ $TORN = 1 ] && return; TORN=1
  if [ -n "$LPID" ]; then
    # Development harness (2026-12-10): teardown timing and any SIGKILL are logged (contact recording
    # completes only on the runner's normal exit).
    echo "$(date +%s.%N) TERM session $LPID; runner pids: $(pgrep -s "$LPID" -f isaac_runner.py | tr '\n' ' ')" >> "$D/teardown.log"
    kill -TERM -- -"$LPID" 2>/dev/null
    for k in $(seq 60); do ps -eo sid= | awk -v g="$LPID" '$1==g' | grep -q . || break; timeout 1 tail -n0 -f /dev/null; done
    if ps -eo sid= | awk -v g="$LPID" '$1==g' | grep -q .; then
      echo "$(date +%s.%N) KILL after 60 s; still alive: $(ps -o pid=,comm= -s "$LPID" | tr '\n' ';')" >> "$D/teardown.log"
      kill -KILL -- -"$LPID" 2>/dev/null
    else echo "$(date +%s.%N) session ended after TERM" >> "$D/teardown.log"; fi
  fi
  for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null; pkill -TERM -P "$p" 2>/dev/null; done
  for p in "${PIDS[@]}"; do timeout 30 tail --pid="$p" -f /dev/null; done
}
finalize() {   # termination detail -> post-processing, integrity, result.json (exactly once)
  [ $FINAL = 1 ] && return; FINAL=1
  local term=$1 detail=$2 post_rc=skipped integ_rc=skipped
  python3 -B "$P/process_check.py" after "$D" --script-pid $$ --session "${LPID:-0}" >> "$D/process_check.log" 2>&1
  if [ -d "$D/bag" ] || [ "$STUB" = 1 ]; then
    if [ "$term" != interrupted ]; then
      bash -c "$POST_CMD" > "$D/post.log" 2>&1; post_rc=$?
      python3 -B "$P/evaluator/integrity.py" "$D" > "$D/integrity.log" 2>&1; integ_rc=$?
    fi
  fi
  python3 -B "$P/evaluator/finalize_result.py" "$D" --termination "$term" --detail "$detail" --t0 "$T0" \
    --post-rc "$post_rc" --integrity-rc "$integ_rc" --crash-recorder $CRASH_RECORDER --crash-truth $CRASH_TRUTH \
    --crash-watch $CRASH_WATCH --watch-code "${WATCH_CODE:-none}" --execution-id "$EXECUTION_ID" --trial-id "$TRIAL_ID" \
    --simulator "$B" --scenario "$SC"
}
on_signal() { teardown; finalize interrupted "signal received by run_eval_mission.sh"; exit 130; }
trap on_signal INT TERM

# 1. Free workstation (no simulator, demo lock free), bounded.
if [ "$STUB" != 1 ] && [ "$SMOKE" != 1 ]; then
  LOCK="${XDG_RUNTIME_DIR:-/tmp}/ridgeback-parking-$(id -u).lock"; waited=0
  while pgrep -u "$(id -u)" -f '(^|/)(isaac_runner\.py|gzserver)( |$)|[/ ]gz sim( |$)' >/dev/null || ! flock -n "$LOCK" true 2>/dev/null; do
    [ $waited -ge "$WAIT_FREE_S" ] && { finalize workstation_busy "simulator or demo lock still held after ${WAIT_FREE_S}s"; exit 5; }
    timeout 2 tail -n0 -f /dev/null; waited=$((waited + 2)); done
fi
# 2. Provenance: manifest and scenario snapshot must succeed before anything is launched.
if ! ( eval "$ROS_ENV" || exit 97; exec bash -c "$MANIFEST_CMD" ) > "$D/manifest.log" 2>&1 || ! python3 -B -c "import json,sys; json.load(open(sys.argv[1]))" "$D/manifest.json" 2>/dev/null; then
  finalize manifest_failed "write_manifest.py failed or wrote no valid manifest"; exit 6; fi
SRC_SCEN=install/ridgeback_autonomy/share/ridgeback_autonomy/config/parking_scenarios.yaml
[ "$STUB" = 1 ] && SRC_SCEN="$P/scenarios/parking_scenarios_final_eval_draft.yaml"
if ! cp "$SRC_SCEN" "$D/scenarios.yaml" || ! cmp -s "$SRC_SCEN" "$D/scenarios.yaml"; then
  finalize snapshot_failed "scenario file snapshot failed"; exit 6; fi
echo "$WORLD" > "$D/world.txt"
# 3. Recorders first.
( eval "$ROS_ENV" || exit 97; exec bash -c "$BAG_CMD" ) > "$D/bag_record.log" 2>&1 & RPID=$!; PIDS+=($RPID)
if [ "$B" = gz ]; then ( eval "$GZ_ENV"; exec bash -c "$TRUTH_CMD" ) > "$D/$TRUTH_LOG" 2>&1 & TPID=$!; PIDS+=($TPID)
else ( eval "$ROS_ENV" || exit 97; exec bash -c "$TRUTH_CMD" ) > "$D/$TRUTH_LOG" 2>&1 & TPID=$!; PIDS+=($TPID); fi
( eval "$ROS_ENV" || exit 97; exec bash -c "$WATCH_CMD" ) > "$D/sim_watch.log" 2>&1 & WPID=$!; PIDS+=($WPID)
if [ "${SAVE_LOCALIZATION_FRAMES:-1}" = 1 ]; then
  ( eval "$ROS_ENV" || exit 97; exec bash -c "$FRAMES_CMD" ) > "$D/frames.log" 2>&1 & FPID=$!; PIDS+=($FPID); fi
for i in $(seq 30); do grep -qiE 'listening for topics|subscribed to topic|recording' "$D/bag_record.log" 2>/dev/null && break
  alive $RPID || break; timeout 1 tail -n0 -f /dev/null; done
if ! alive $RPID || ! grep -qiE 'listening for topics|subscribed to topic|recording' "$D/bag_record.log"; then
  CRASH_RECORDER=1; teardown; finalize recorder_failed "rosbag2 recorder not listening"; exit 6; fi
timeout 2 tail -n0 -f /dev/null
if ! alive $TPID; then CRASH_TRUTH=1; teardown; finalize truth_logger_failed "truth logger exited at start"; exit 6; fi
if ! alive $WPID; then CRASH_WATCH=1; teardown; finalize sim_watch_failed "sim watch exited at start"; exit 6; fi
bash -c "$ENV_REC recorder --pid $RPID; $ENV_REC sim_watch --pid $WPID" >> "$D/env_record.log" 2>&1
[ -n "$TPID" ] && bash -c "$ENV_REC truth_logger --pid $TPID" >> "$D/env_record.log" 2>&1
[ -n "$FPID" ] && bash -c "$ENV_REC frame_saver --pid $FPID" >> "$D/env_record.log" 2>&1
dump_params() {   # NODE_TIMEOUT_S NODES...: parameter dumps in the effective ROS environment
  local t=$1; shift
  ( eval "$ROS_ENV" || { echo "workspace environment failed" > "$D/params/ENV_FAILED"; exit 97; }
    bash -c "$ENV_REC parameter_dump --self" >> "$D/env_record.log" 2>&1
    # --no-daemon: `ros2 param dump` otherwise spawns a persistent ros2-daemon that outlives the
    # execution (pilot-02 smoke test); --spin-time bounds discovery without the daemon's cache.
    for n in "$@"; do timeout "$t" ros2 param dump --no-daemon --spin-time 5 "/r100_0001/$n" > "$D/params/$n.yaml" 2>&1
      echo $? > "$D/params/$n.rc"; done )
}
mkdir -p "$D/params"
if [ "$SMOKE" = 1 ]; then   # nothing is launched: check the parameter-dump environment, hold, stop
  dump_params 15 mission_manager_node   # > the 5 s discovery spin: the dump must complete (Node not found)
  timeout "${SMOKE_HOLD_S:-8}" tail -n0 -f /dev/null
  alive $RPID && alive $WPID && smoke_alive=1 || smoke_alive=0
  teardown
  python3 -B -c "import json,sys; json.dump({'termination': 'smoke_test', 'recorders_alive_until_teardown': sys.argv[1] == '1', 'stack_launched': False}, open(sys.argv[2], 'w'), indent=1)" "$smoke_alive" "$D/smoke_result.json"
  finalize smoke_test "ROS-only smoke test: nothing launched"
  echo "$EXECUTION_ID smoke_test"; exit 0
fi
# 4. The stack, in its own session.
setsid bash -c "$LAUNCH_CMD" > "$D/console.log" 2>&1 & LPID=$!
if [ "$STUB" != 1 ]; then
  ( for i in $(seq 120); do grep -q 'Mission state transition' "$D/console.log" 2>/dev/null && break; timeout 1 tail -n0 -f /dev/null; done
    for pat in 'ros2 launch' 'mission_manager_node'; do
      pid=$(ps -eo pid=,sid=,args= | awk -v g="$LPID" -v p="$pat" '$2==g && index($0,p) {print $1; exit}')
      [ -n "$pid" ] && bash -c "$ENV_REC stack_${pat// /_} --pid $pid" >> "$D/env_record.log" 2>&1; done
    dump_params 30 mission_manager_node controller_server planner_server velocity_smoother collision_monitor bt_navigator
  ) & PIDS+=($!)
fi
# 5. Wait: terminal state, simulation-time limit, wall limit, launch exit or a recorder crash.
term=wall_limit; detail="wall-clock limit ${WALL_LIMIT_S}s"; end=$((SECONDS + WALL_LIMIT_S))
while [ $SECONDS -lt $end ]; do
  if ! alive $WPID; then wait $WPID; WATCH_CODE=$?
    case $WATCH_CODE in
      0) term=terminal_state; detail="sim_watch: terminal mission state" ;;
      3) term=sim_limit; detail="simulation-time limit ${SIM_LIMIT_S}s" ;;
      *) CRASH_WATCH=1; term=sim_watch_crashed; detail="sim_watch.py exited with code $WATCH_CODE" ;;
    esac; break; fi
  r=$(grep -oE -- "-> (MISSION_COMPLETE|MISSION_FAILED|PARKING_PLANNING_FAILED|PARKING_EXECUTION_FAILED|MOTION_SETTLEMENT_FAILED)" "$D/console.log" 2>/dev/null | tail -1)
  [ -n "$r" ] && { term=terminal_state; detail="console ${r#-> }"; break; }
  if grep -q 'Parking startup gate failed' "$D/console.log" 2>/dev/null; then
    term=startup_failed
    detail="parking startup failed before the mission: $(grep -o 'STARTUP_FAILED: .*' "$D/console.log" | head -1 | cut -c1-240)"
    break; fi
  if ! alive $RPID; then wait $RPID; CRASH_RECORDER=1; term=recorder_crashed; detail="rosbag2 recorder exited during the mission"; break; fi
  if ! alive $TPID; then CRASH_TRUTH=1; term=truth_logger_crashed; detail="truth logger exited during the mission"; break; fi
  alive $LPID || { term=launch_exited; detail="launch process exited without a terminal mission state"; break; }
  timeout 2 tail -n0 -f /dev/null
done
timeout 3 tail -n0 -f /dev/null
teardown
finalize "$term" "$detail"
echo "$EXECUTION_ID $SC $B $term"
