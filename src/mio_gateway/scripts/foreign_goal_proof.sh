#!/usr/bin/env bash
# Prove the gateway survives a Nav2 goal it did not send: `ros2 action send_goal`, RViz's Nav2 Goal,
# mio_power, mio_patrol. rclrs 0.8 knew the rcl_action return codes by their pre-Kilted values
# (2103) where Lyrical returns 4103, so the first such goal killed the gateway's executor and the
# robot side went silent (third_party/rclrs-0.8.0-patched/README.md).
#
# Headless Gazebo (small_house) + Nav2 + the supervisor + this gateway + the real Brain, with
# wiretap.ts in between. Needs miobots-brain and miobots-protocol beside this repo, ./build.sh,
# and the gateway built with `cargo build --features ros`.
#
#   src/mio_gateway/scripts/foreign_goal_proof.sh [output dir]
#
# Exits 0 only if every check passes.

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
BRAIN_DIR="${BRAIN_DIR:-$REPO/../miobots-brain}"
WORKSPACE="${WORKSPACE:-$REPO}"
GATEWAY="${GATEWAY:-$REPO/src/mio_gateway/target/debug/mio_gateway}"
OUT="${1:-$(mktemp -d /tmp/foreign-goal-proof.XXXX)}"
mkdir -p "$OUT"; OUT="$(cd "$OUT" && pwd)"

source /opt/ros/lyrical/setup.bash
source "$WORKSPACE/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-45}" GZ_PARTITION="${GZ_PARTITION:-foreign-goal-$$}"
export DEV_TOKEN=foreign-goal-token DEVICE_ID=heart-proof
BRAIN_PORT="${BRAIN_PORT:-8397}" TAP_PORT="${TAP_PORT:-8398}"
export BRAIN_URL="ws://127.0.0.1:$TAP_PORT/ws"
TAP="$OUT/tap.jsonl"
REGIONS="$(ros2 pkg prefix mio_nav)/share/mio_nav/maps/small_house.regions.json"
rm -f "$TAP" "$OUT"/*.log; rm -rf "$OUT/outbox"

failed=0
pass() { echo "PASS  $*"; }
fail() { echo "FAIL  $*"; failed=1; }
step() { echo; echo "== $(date +%T) $*"; }
wait_for() { local t=$1; shift; for ((i = 0; i < t; i++)); do "$@" && return 0; sleep 1; done; return 1; }
now_ms() { date +%s%3N; }
# tapped_since <ms> <topic>: the gateway sent <topic> to the Brain after <ms>.
tapped_since() { python3 -I -c 'import json,sys
for l in open(sys.argv[1]):
    t = json.loads(l)
    if t["dir"] == "heart→brain" and t["topic"] == sys.argv[3] and t["at"] > int(sys.argv[2]): sys.exit(0)
sys.exit(1)' "$TAP" "$1" "$2" 2>/dev/null; }
params_answer() { timeout 20 ros2 param get /mio_gateway outbox_dir >>"$OUT/param.log" 2>&1; }
# goto <place>: the app asks the Brain; true once the gateway sent feedback and a result for it.
goto() {
  local t; t=$(now_ms)
  bun "$HERE/app_goal.ts" "ws://127.0.0.1:$BRAIN_PORT/ws" "$DEV_TOKEN" "$1" | tee -a "$OUT/app.log"
  [ "${PIPESTATUS[0]}" = 0 ] && pass "nav.goto $1 accepted" || { fail "nav.goto $1 not accepted"; return; }
  wait_for 30 tapped_since "$t" nav.feedback && pass "nav.feedback for $1" || fail "no nav.feedback for $1"
  wait_for 150 tapped_since "$t" nav.result && pass "nav.result for $1" || fail "no nav.result for $1"
}

pids=()
start() { setsid "$@" & pids+=($!); }
stop() { kill -INT -- "-$1" 2>/dev/null; for _ in $(seq 15); do kill -0 "$1" 2>/dev/null || return; sleep 1; done; kill -KILL -- "-$1" 2>/dev/null; }
cleanup() { for p in "${pids[@]}"; do stop "$p"; done; wait 2>/dev/null; ros2 daemon stop >/dev/null 2>&1; }
trap cleanup EXIT

step "simulation, Nav2 and the supervisor (headless, small_house)"
start ros2 launch mio_sim sim.launch.py world:=small_house headless:=true camera:=false >"$OUT/sim.log" 2>&1
sleep 10
start ros2 launch mio_nav navigation.launch.py world:=small_house use_rviz:=false >"$OUT/nav.log" 2>&1
if wait_for 150 bash -c 'ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q active'; then pass "Nav2 is up"
else fail "Nav2 never came up — run again"; exit 1; fi

step "the Brain, the tap, and the gateway"
start bun "$HERE/wiretap.ts" "$TAP_PORT" "ws://127.0.0.1:$BRAIN_PORT/ws" "$TAP" >"$OUT/tap.log" 2>&1
(cd "$BRAIN_DIR" && PORT=$BRAIN_PORT exec setsid bun run src/index.ts) >"$OUT/brain.log" 2>&1 & pids+=($!)
sleep 3
start "$GATEWAY" --ros-args -p regions_file:="$REGIONS" -p outbox_dir:="$OUT/outbox" >"$OUT/gateway.log" 2>&1
wait_for 30 grep -q '"driving":{"state":"available"}' "$TAP" && pass "gateway let in, driving available" || { fail "the robot never said it can drive"; exit 1; }

step "a goal through the Brain"
goto gym

step "a goal the gateway did not send"
timeout 150 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.5, y: -4.0}, orientation: {w: 1.0}}}}" \
  >"$OUT/foreign.log" 2>&1
grep -q "SUCCEEDED" "$OUT/foreign.log" && pass "the foreign goal succeeded" || fail "the foreign goal did not succeed (see foreign.log)"
sleep 2

step "the gateway after it"
params_answer && pass "the gateway's parameter service answers" || fail "the gateway's parameter service is silent"
goto gym
t=$(now_ms)
gz service -s /world/small_house/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "mio", position: {z: 0.3}, orientation: {x: 0.5646, w: 0.8253}' >/dev/null
wait_for 20 tapped_since "$t" diag.fault && pass "diag.fault for the tip-over" || fail "no diag.fault for the tip-over"

echo
[ $failed = 0 ] && echo "FOREIGN GOAL: ALL CHECKS PASSED — output in $OUT" || echo "FOREIGN GOAL: SOME CHECKS FAILED — output in $OUT"
exit $failed
