#!/usr/bin/env bash
# Automated test in the simulation (make sim-test): starts PX4 + Gazebo (no window), the bridge, RTAB-Map
# (no viewer) and MAVROS, flies the fixed route of sim/flight_route.py RUNS times with nobody at the
# controls, then scores every flight against the ground truth (tools/evaluate_flight.py --check) and stops
# everything. Exit code 0 only if every flight meets the limits in tools/flight_eval.py.
# Each test goes in its own folder, $SIM_TESTS/<date>_<time>/ (default ~/sim_tests):
#   flights/<date>_<time>/   one recorded flight per run (without the camera images: ~2 GB a minute less),
#                            with its map, evaluation.json and trajectory.csv
#   report.txt               the comparison table and the verdict
#   logs/                    output of the sim, bridge, RTAB-Map, MAVROS and each flight
# Usage: sim/sim_test.sh [runs] [path/to/PX4-Autopilot]     (default: 1, ~/PX4-Autopilot)
#        GUI=true sim/sim_test.sh   shows Gazebo's window too
# Runs on its own ROS domain (SIM_TEST_DOMAIN, default 42), so a replay or anything else on the laptop's
# usual domain is not disturbed. Refuses to start while another simulation runs.
set -eo pipefail  # not -u: the ROS setup script reads unset variables

RUNS="${1:-1}"
PX4_DIR="${2:-$HOME/PX4-Autopilot}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${SIM_TESTS:-$HOME/sim_tests}/$(date +%Y-%m-%d_%H-%M-%S)"
FLIGHTS="$OUT/flights"
LOGS="$OUT/logs"
[[ "$RUNS" =~ ^[1-9][0-9]*$ ]] || { echo "error: runs must be a positive number, not '$RUNS'" >&2; exit 1; }
if pgrep -f 'px4_sitl_default/bin/[p]x4' >/dev/null; then
  echo "error: a simulation is already running; stop it first (the test starts its own)" >&2
  exit 1
fi
[ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ] || { echo "error: no PX4 SITL build in $PX4_DIR (make px4)" >&2; exit 1; }
mkdir -p "$FLIGHTS" "$LOGS"

source /opt/ros/humble/setup.bash
if [ -n "${ROS_OVERLAY:-}" ]; then source "$ROS_OVERLAY"; fi
export ROS_DOMAIN_ID="${SIM_TEST_DOMAIN:-42}" ROS_LOCALHOST_ONLY=1
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$HERE/sim/fastdds.xml}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
export PYTHONNOUSERSITE=1
if [ "${GUI:-false}" != true ]; then export HEADLESS=1; fi

say() { echo "[sim-test $(date +%H:%M:%S)] $*"; }

# Each part runs in its own session, so stopping it also stops everything it started (Gazebo, RTAB-Map's nodes).
# A script starts its background commands with SIGINT ignored, and ros2 launch keeps that: env gives it back.
# A `ros2 launch` gets Ctrl+C alone: it then stops its nodes itself. Sent to all of them at once, a node with
# respawn (the flight recorder) can exit first and be started again, and the launch hangs until killed.
PIDS=()
GROUP_STOP=()
start() {
  local name=$1; shift
  setsid env --default-signal=INT "$@" </dev/null >"$LOGS/$name.log" 2>&1 &
  PIDS=("$!" "${PIDS[@]}")  # stopped newest first
  if [ "$name" = sim ] || [ "$name" = bridge ]; then GROUP_STOP+=("$!"); fi
  say "started $name (log: $LOGS/$name.log)"
}
stop_all() {
  local pid
  for pid in "${PIDS[@]}"; do
    if [[ " ${GROUP_STOP[*]} " == *" $pid "* ]]; then kill -INT -- "-$pid" 2>/dev/null || true
    else kill -INT "$pid" 2>/dev/null || true; fi
  done
  for _ in $(seq 1 90); do  # RTAB-Map gets 60 s to save (rtabmap.sh)
    local alive=0
    for pid in "${PIDS[@]}"; do kill -0 -- "-$pid" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && return
    sleep 1
  done
  for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
}
trap stop_all EXIT
trap 'exit 130' INT TERM

wait_for() {  # wait_for <seconds> <what> <command...>: until the command succeeds
  local seconds=$1 what=$2; shift 2
  local deadline=$((SECONDS + seconds))
  until "$@" >/dev/null 2>&1; do
    if [ $SECONDS -ge $deadline ]; then say "FAIL: no $what after ${seconds} s (see $LOGS)"; exit 1; fi
    sleep 2
  done
  say "$what: ok"
}
px4_ready() {
  timeout 5 "$PX4_DIR/build/px4_sitl_default/bin/px4-listener" vehicle_status -n 1 | grep -q 'pre_flight_checks_pass: True'
}
newest_flight() { find "$FLIGHTS" -mindepth 1 -maxdepth 1 -type d -name '2*' | sort | tail -n 1; }
new_flight() { [ "$(newest_flight)" != "$before" ]; }  # the recorder made a folder since the run started
flight_saved() {  # the recorder has finished with the newest flight (status saved / grid only)
  local f
  f="$(newest_flight)"
  [ -n "$f" ] && [ -f "$f/flight.json" ] && ! grep -q '"status": "flying"' "$f/flight.json"
}

say "test folder: $OUT ($RUNS run(s), ROS domain $ROS_DOMAIN_ID)"
# PX4's pxh> shell reads stdin: at end of file it prints its prompt nonstop (GBs of log), so it gets a pipe
# that stays open instead.
start sim bash -c 'tail -f /dev/null | NO_GCS=true "$0" "$1"' "$HERE/sim/launch_sim.sh" "$PX4_DIR"
wait_for 300 "PX4 ready to arm" px4_ready
start bridge "$HERE/sim/bridge.sh"
start rtabmap "$HERE/sim/rtabmap.sh" rtabmap_viz:=false record_camera:=false recordings_dir:="$FLIGHTS" \
  database_path:="$OUT/rtabmap.db"
start mavros ros2 launch "$HERE/sim/mavros.launch.py"
wait_for 180 "visual odometry from RTAB-Map" timeout 10 ros2 topic echo --once /rtabmap/odom

failed=0
for run in $(seq 1 "$RUNS"); do
  if [ "$run" -gt 1 ]; then
    READY_WAIT=30 "$HERE/sim/reset_drone.sh" "$PX4_DIR" >>"$LOGS/reset.log" 2>&1 ||
      { say "FAIL: could not reset the drone: $(tail -n 1 "$LOGS/reset.log")"; failed=1; break; }
  fi
  say "run $run of $RUNS: flying the route"
  before="$(newest_flight)"
  if ! python3 "$HERE/sim/sim_test_flight.py" --ros-args -p use_sim_time:=true >"$LOGS/flight_$run.log" 2>&1; then
    say "FAIL: run $run did not complete: $(grep -E 'ERROR|error' "$LOGS/flight_$run.log" | tail -n 1)"
    failed=1
    break
  fi
  wait_for 60 "recording of run $run" new_flight
  wait_for 600 "map of run $run" flight_saved
done

stop_all
trap - EXIT
say "scoring the flights"
set +e
FLIGHT_RECORDINGS="$FLIGHTS" python3 "$HERE/tools/evaluate_flight.py" --check all | tee "$OUT/report.txt"
scored=${PIPESTATUS[0]}
set -e
if [ $failed = 0 ] && [ "$scored" = 0 ]; then
  say "PASS ($OUT/report.txt)" | tee -a "$OUT/report.txt"
  exit 0
fi
say "FAIL ($OUT/report.txt)" | tee -a "$OUT/report.txt"
exit 1
