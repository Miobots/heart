#!/usr/bin/env bash
# S4 in simulation — the battery, docking with its failure ladder, the low-battery return, patrol.
#
# Headless Gazebo (small_house) + Nav2 + the supervisor + mio_power + mio_patrol, on their own ROS
# domain and Gazebo partition. Needs the workspace built (./build.sh) and the house's models fetched
# (HANDOFF.md, "The small house").
#
#   src/mio_docking/scripts/sim_checks.sh [output dir]
#   CHECKS="low" src/mio_docking/scripts/sim_checks.sh    # only some: early patrol stop dock low blocked critical
#
# Every check prints PASS or FAIL; exits non-zero on any FAIL. Logs stay in the output dir.
# It needs a quiet machine: with Gazebo below real time the supervisor (rightly) calls a late IMU
# silent and holds the wheels, and every drive here fails with it.

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../../.." && pwd)"
WORKSPACE="${WORKSPACE:-$REPO}"
OUT="${1:-$(mktemp -d /tmp/s4-checks.XXXX)}"
mkdir -p "$OUT"; OUT="$(cd "$OUT" && pwd)"

source /opt/ros/lyrical/setup.bash
[ -n "${UNDERLAY:-}" ] && source "$UNDERLAY/install/setup.bash"   # e.g. the checkout with Nav2 built
source "$WORKSPACE/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-43}" GZ_PARTITION="${GZ_PARTITION:-s4-checks-$$}"
export PYTHONUNBUFFERED=1   # the topic echoes below write to files: every line as it comes
rm -f "$OUT"/*.log

failed=0
pass() { echo "PASS  $*"; }
fail() { echo "FAIL  $*"; failed=1; }
step() { echo; echo "== $(date +%T) $*"; }
want() { [[ " ${CHECKS:-early patrol stop dock low blocked critical} " == *" $1 "* ]]; }
wait_for() { local t=$1; shift; for ((i = 0; i < t; i++)); do "$@" && return 0; sleep 1; done; return 1; }

pids=()
start() { setsid "$@" & pids+=($!); }               # each in its own group, so Ctrl-C reaches all of it
stop() { kill -INT -- "-$1" 2>/dev/null; for _ in $(seq 15); do kill -0 "$1" 2>/dev/null || return; sleep 1; done; kill -KILL -- "-$1" 2>/dev/null; }
cleanup() { for p in "${pids[@]}"; do stop "$p"; done; wait 2>/dev/null; }
trap cleanup EXIT

latched=(--qos-durability transient_local --qos-reliability reliable)
dock_state() { tail -n 1 "$OUT/dock_state.log" 2>/dev/null; }
patrol_state() { tail -n 1 "$OUT/patrol_state.log" 2>/dev/null; }
is_dock() { [ "$(dock_state)" = "$1" ]; }
patrol_is() { patrol_state | grep -q "\"state\":\"$1\""; }
# The latest /battery_state and ground-truth pose, from echoes started once (a fresh `ros2 topic echo`
# each time can miss discovery and print a warning instead of a value). --csv field order:
# BatteryState: 6 current, 10 percentage, 11 power_supply_status; PoseStamped: 4 x, 5 y.
field() { tail -n 1 "$OUT/$1.log" 2>/dev/null | cut -d, -f"$2"; }
battery() { case $1 in current) field battery 6 ;; percentage) field battery 10 ;; power_supply_status) field battery 11 ;; esac; }
pct() { python3 -c "print(round(float('$(battery percentage)') * 100, 2))"; }
truth() { echo "$(field truth 4) $(field truth 5)"; }
call() { timeout 20 ros2 service call "$1" std_srvs/srv/Trigger 2>&1 | grep -oE "message=(\"[^\"]*\"|'[^']*')"; }
place() { python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))[sys.argv[2]])' "$REGIONS" "$1"; }
goto() {  # goto <place>: NavigateToPose there, true on success
  read -r x y yaw < <(place "$1")
  timeout 180 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $x, y: $y}, orientation: {z: $(python3 -c "import math; print(math.sin($yaw/2))"), w: $(python3 -c "import math; print(math.cos($yaw/2))")}}}}" \
    2>&1 | grep -q SUCCEEDED
}
dock() {  # dock and wait; prints how long it took and where the robot really stopped
  local t0=$SECONDS
  echo "      /mio/dock → $(call /mio/dock)"; sleep 2
  wait_for 300 bash -c "s=\$(tail -n1 '$OUT/dock_state.log'); [ \"\$s\" = docked ] || [ \"\$s\" = failed ]"
  read -r x y < <(truth)
  DOCK_OFF=$(python3 -c "import math; print(round(math.hypot($x - $DOCK_X, $y - $DOCK_Y), 3))")
  echo "      $(dock_state) after $((SECONDS - t0)) s; really at ($x, $y), $DOCK_OFF m from the docked pose"
  is_dock docked
}
undock() {
  local r; r=$(call /mio/undock); echo "      /mio/undock → $r"
  [ "$r" = "message='not docked'" ] || wait_for 60 is_dock idle
}

REGIONS="$(ros2 pkg prefix mio_nav)/share/mio_nav/maps/small_house.regions.json"
read -r DOCK_X DOCK_Y _ < <(python3 -c 'import re,sys; print(*re.search(r"pose: \[([^\]]*)\]", open(sys.argv[1]).read()).group(1).split(","))' \
  "$(ros2 pkg prefix mio_docking)/share/mio_docking/config/docks/small_house.yaml")

step "simulation, Nav2, the supervisor, mio_power and mio_patrol (headless, small_house)"
start ros2 launch mio_sim sim.launch.py world:=small_house headless:=true camera:=false battery:=80.0 >"$OUT/sim.log" 2>&1
sleep 8
start ros2 launch mio_nav navigation.launch.py world:=small_house use_rviz:=false >"$OUT/nav.log" 2>&1
if want early; then
step "a patrol asked for before Nav2 is active is refused as navigation_unavailable"
# bt_navigator's action server answers (and refuses every goal) before it is active: a patrol let
# through then used to "miss" every place.
if wait_for 60 bash -c 'ros2 service list 2>/dev/null | grep -q "^/mio/patrol/start$"'; then
  nav_was=$(ros2 lifecycle get /bt_navigator 2>/dev/null)
  r=$(call /mio/patrol/start)
  echo "      bt_navigator: ${nav_was:-no answer}; /mio/patrol/start → $r"
  if [[ "$r" == *navigation_unavailable* ]]; then pass "refused before Nav2 was active: $r"
  elif [[ "$r" == "message='running'" ]]; then
    echo "SKIP  Nav2 was active before the call: nothing shown"; call /mio/patrol/stop >/dev/null
  else fail "patrol start before Nav2 was active: $r"; fi
else fail "mio_patrol never offered /mio/patrol/start"; fi
fi
if wait_for 120 bash -c 'ros2 lifecycle get /docking_server 2>/dev/null | grep -q "^active" && ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active"'
then pass "Nav2 and the docking server are up"
else fail "Nav2 never came up — run again"; exit 1; fi
echo "      real-time factor: $(timeout 5 gz topic -e -n1 -t /stats | grep -m1 real_time_factor)"
listen() { start bash -c "ros2 topic echo --field data $2 std_msgs/msg/String | grep --line-buffered -v '^---$'" >"$OUT/$1.log" 2>&1; }
listen dock_state "${latched[*]} /mio/dock/state"
listen patrol_state "${latched[*]} /mio/patrol/state"
listen say /mio/say
start bash -c "ros2 topic echo --csv /battery_state sensor_msgs/msg/BatteryState" >"$OUT/battery.log" 2>&1
start bash -c "ros2 topic echo --csv /mio_sim/ground_truth geometry_msgs/msg/PoseStamped" >"$OUT/truth.log" 2>&1
start bash -c "ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray | grep --line-buffered -A2 'name: mio_docking'" >"$OUT/diagnostics.log" 2>&1
sleep 5

if want patrol; then
step "patrol a 3-place route; the battery drains while it drives"
p0=$(pct); t0=$SECONDS
started=$(call /mio/patrol/start); echo "      battery $p0 %; /mio/patrol/start → $started"
if [ "$started" = "message='running'" ] && wait_for 400 bash -c "tail -n1 '$OUT/patrol_state.log' | grep -qE '\"state\":\"(done|stopped|preempted)\"'" && patrol_is done; then
  patrol_state | grep -q '"missed":\[\]' && pass "patrol done, all 3 places reached in $((SECONDS - t0)) s: $(patrol_state)" \
    || fail "patrol done but missed places: $(patrol_state)"
else fail "patrol did not complete: $(patrol_state)"; fi
p1=$(pct)
python3 -c "import sys; sys.exit(0 if $p1 < $p0 else 1)" && pass "battery drained while driving: $p0 % → $p1 % in $((SECONDS - t0)) s" \
  || fail "battery did not drain: $p0 % → $p1 %"

fi

if want stop; then
step "patrol stops on request"
echo "      /mio/patrol/start → $(call /mio/patrol/start)"
wait_for 20 patrol_is running && sleep 8
echo "      /mio/patrol/stop → $(call /mio/patrol/stop)"
if wait_for 10 patrol_is stopped; then
  sleep 2; read -r ax ay < <(truth); sleep 3; read -r bx by < <(truth)
  moved=$(python3 -c "import math; print(round(math.hypot($bx - $ax, $by - $ay), 3))")
  python3 -c "import sys; sys.exit(0 if $moved < 0.02 else 1)" && pass "patrol stopped and the robot stands still (moved $moved m in 3 s)" \
    || fail "patrol says stopped but the robot moved $moved m in 3 s"
else fail "patrol did not stop: $(patrol_state)"; fi

fi

if want dock; then
step "dock from three start poses; charging is current on /battery_state"
for start_place in "living room" "kitchen" "bedroom"; do
  goto "$start_place" || echo "      (could not reach $start_place; docking from where it stopped)"
  read -r sx sy < <(truth)
  echo "      from $start_place ($sx, $sy)"
  if dock; then
    current=$(battery current); status=$(battery power_supply_status)
    python3 -c "import sys; sys.exit(0 if $current > 0 and $status in (1, 4) else 1)" \
      && pass "docked from $start_place and charging (current $current A, status $status, $DOCK_OFF m off the pose)" \
      || fail "docked from $start_place but not charging (current $current A, status $status)"
  else fail "could not dock from $start_place: $(grep -E 'giving up' "$OUT/nav.log" | tail -1)"; fi
  undock || fail "undock from $start_place"
done

fi

if want low; then
step "low battery in the middle of a patrol: WARN at 25 %, then at 15 % it says so and docks (HEART_DECISIONS 26)"
ros2 param set /sim_battery level 27.0 >/dev/null
ros2 param set /sim_battery drain_per_second 0.25 >/dev/null   # ~8 s to 25 %, ~48 s to 15 %
said_before=$(wc -l <"$OUT/say.log")
echo "      battery $(pct) %; /mio/patrol/start → $(call /mio/patrol/start)"
if wait_for 30 bash -c "tail -n 3 '$OUT/diagnostics.log' | grep -q BATTERY_LOW"; then
  at=$(pct)
  [ "$(tail -n +$((said_before + 1)) "$OUT/say.log" | wc -l)" = 0 ] && patrol_is running \
    && pass "/diagnostics: mio_docking WARN BATTERY_LOW at $at %, nothing said, still patrolling" \
    || fail "BATTERY_LOW at $at %, but it already spoke or stopped patrolling: $(patrol_state)"
else fail "no BATTERY_LOW on /diagnostics"; fi
wait_for 90 bash -c "tail -n +$((said_before + 1)) '$OUT/say.log' | grep -q 'need to charge'" \
  && pass "said: \"$(tail -n +$((said_before + 1)) "$OUT/say.log" | grep -m1 'need to charge')\" at $(pct) %" \
  || fail "the low-battery line was never said"
wait_for 10 patrol_is preempted && pass "patrol pre-empted: $(patrol_state)" || fail "patrol not pre-empted: $(patrol_state)"
ros2 param set /sim_battery drain_per_second 0.002 >/dev/null
if wait_for 300 bash -c "s=\$(tail -n1 '$OUT/dock_state.log'); [ \"\$s\" = docked ] || [ \"\$s\" = failed ]" && is_dock docked; then
  sleep 3
  pass "docked on its own and charging: $(battery current) A, battery $(pct) % and rising"
else fail "did not dock on low battery: $(dock_state)"; fi
ros2 param set /sim_battery level 80.0 >/dev/null
undock || fail "undock after the low-battery return"

fi

if want blocked; then
step "a blocked dock: the ladder runs out and it gives up aloud"
undock >/dev/null || true
goto "gym" || true
# ros_gz_sim create gives up after a few seconds when Gazebo is slow to list its worlds: try again.
if ! wait_for 3 bash -c "timeout 30 ros2 run ros_gz_sim create -name dock_block -x -1.85 -y 0.95 -z 0.25 \
    -file '$(ros2 pkg prefix mio_sim)/share/mio_sim/models/obstacle_box.sdf' >>'$OUT/block.log' 2>&1"; then
  fail "could not drop the box in front of the dock: $(tail -n 1 "$OUT/block.log")"
else
said_before=$(wc -l <"$OUT/say.log")
dock && fail "docked through a blocked dock?"
is_dock failed && pass "docking failed after the whole ladder: $(grep -E 'giving up' "$OUT/nav.log" | tail -1 | sed 's/.*giving up/giving up/')" \
  || fail "dock state is $(dock_state), not failed"
wait_for 10 bash -c "tail -n +$((said_before + 1)) '$OUT/say.log' | grep -q 'help'" \
  && pass "said: \"$(tail -n +$((said_before + 1)) "$OUT/say.log" | grep -m1 help)\"" || fail "no spoken give-up"
wait_for 10 bash -c "tail -n 3 '$OUT/diagnostics.log' | grep -q 'message: DOCK_FAILED'" \
  && pass "/diagnostics: mio_docking ERROR DOCK_FAILED" || fail "no DOCK_FAILED on /diagnostics"
last=$(awk '/mio_power.*docking \(asked\)/ {n = NR} END {print n}' "$OUT/nav.log")
echo "      the ladder: $(tail -n +"$last" "$OUT/nav.log" | grep -c 'Docking failed, will retry') server retries, $(tail -n +"$last" "$OUT/nav.log" | grep -c 'docking failed after') dock_robot calls failed, then the give-up"
fi

fi

if want critical; then
step "under 5 % it stops: says so, ERROR BATTERY_CRITICAL, every Nav2 goal cancelled (HEART_DECISIONS 26)"
undock >/dev/null || true   # a patrol does not start on the dock, and the dock would charge it
said_before=$(wc -l <"$OUT/say.log")
echo "      /mio/patrol/start → $(call /mio/patrol/start)"
wait_for 20 patrol_is running && sleep 5
ros2 param set /sim_battery level 4.0 >/dev/null
wait_for 15 bash -c "tail -n +$((said_before + 1)) '$OUT/say.log' | grep -q 'almost empty'" \
  && pass "said: \"$(tail -n +$((said_before + 1)) "$OUT/say.log" | grep -m1 'almost empty')\" at $(pct) %" \
  || fail "the shutdown line was never said"
wait_for 10 bash -c "tail -n 3 '$OUT/diagnostics.log' | grep -q 'message: BATTERY_CRITICAL'" \
  && pass "/diagnostics: mio_docking ERROR BATTERY_CRITICAL" || fail "no BATTERY_CRITICAL on /diagnostics"
wait_for 15 patrol_is preempted && pass "patrol ended: $(patrol_state)" || fail "patrol still going: $(patrol_state)"
sleep 2; read -r ax ay < <(truth); sleep 3; read -r bx by < <(truth)
moved=$(python3 -c "import math; print(round(math.hypot($bx - $ax, $by - $ay), 3))")
python3 -c "import sys; sys.exit(0 if $moved < 0.02 else 1)" && pass "standing still (moved $moved m in 3 s)" \
  || fail "still moving under 5 %: $moved m in 3 s"
goto kitchen && fail "a new goal under 5 % reached the kitchen" || pass "a new goal under 5 % was cancelled"
echo "      /mio/dock → $(call /mio/dock)"
ros2 param set /sim_battery level 80.0 >/dev/null

fi
echo
[ $failed = 0 ] && echo "S4: ALL CHECKS PASSED — output in $OUT" || echo "S4: SOME CHECKS FAILED — output in $OUT"
exit $failed
