#!/usr/bin/env bash
# The live view's exit check without Gazebo (SIM.H7): the stream refuses without a ticket, serves
# pictures with one, and closes the stream itself when the ticket expires; a grant without the
# gateway's key is refused; a re-grant extends an open stream; and a slow-loris flood of trickling
# connections does not lock a ticket holder out.
#
#   source install/setup.bash
#   ROS_DOMAIN_ID=41 src/mio_media/scripts/stream_proof.sh [out.jpg]
#
# A test pattern from image_tools' cam2image stands in for the camera. Exits non-zero on the first
# check that fails.
set -euo pipefail
PORT=${PORT:-18081}
OUT=${1:-$(mktemp --suffix=.jpg)}
LOG=$(mktemp -d)
URL="http://127.0.0.1:$PORT/view"
KEY_FILE="$LOG/grant.key"
new_ticket() { head -c 24 /dev/urandom | base64 | tr '+/' '-_'; }   # 32 base64url characters
TICKET=$(new_ticket)
# As the launch files run the robot: its ROS graph stays on this machine (HEART_DECISIONS 54).
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; wait 2>/dev/null || true; }
trap cleanup EXIT
fail() { echo "FAIL: $*"; echo "logs in $LOG"; exit 1; }
ok() { echo "ok:   $*"; }
status() { curl -s -o /dev/null -w '%{http_code}' --max-time 3 "$@" || true; }

ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p frequency:=30.0 \
  -r image:=/camera/image_raw >"$LOG/cam.log" 2>&1 &
pids+=($!)
ros2 run mio_media mjpeg_server --ros-args -p port:="$PORT" -p max_viewers:=1 \
  -p max_fps:=10.0 -p grant_key_file:="$KEY_FILE" >"$LOG/server.log" 2>&1 &
pids+=($!)
for _ in $(seq 30); do
  ros2 service list 2>/dev/null | grep -q '^/mio/view/grant$' && break
  sleep 1
done
sleep 2  # a few pictures, so the grant is not refused for a silent camera

[ "$(stat -c %a "$KEY_FILE")" = 600 ] || fail "the grant key is not 0600"
ok "the grant key is written 0600"

# Prints the service's answer whole. Callers match on the captured text: `grant | grep -q` let grep
# exit at the first match and ros2 die of SIGPIPE, which pipefail counted as a failed check.
grant() {  # ticket, seconds to live[, key]
  local at=$(( $(date +%s%3N) + $2 * 1000 ))
  ros2 service call /mio/view/grant mio_msgs/srv/GrantView \
    "{secret: '${3-$(cat "$KEY_FILE")}', ticket: '$1', app_id: 'stream-proof', expires_at_ms: $at}" 2>&1 || true
}
answer=""
granted() { answer=$(grant "$@"); [[ "$answer" == *accepted=True* ]]; }

[ "$(status "$URL")" = 401 ] || fail "no ticket should be 401"; ok "no ticket: 401"
[ "$(status "$URL?ticket=$TICKET")" = 401 ] || fail "an ungranted ticket should be 401"
ok "ungranted ticket: 401"
granted short 10 && fail "a short ticket should be refused"
[[ "$answer" == *invalid_ticket* ]] || fail "a short ticket: $answer"
ok "a ticket under 32 characters is refused by the service"
for key in "" "$(head -c 32 /dev/urandom | od -An -tx1 | tr -d ' \n')"; do
  granted "$TICKET" 10 "$key" && fail "a grant without the gateway's key was accepted"
  [[ "$answer" == *unauthorized* ]] || fail "a grant without the key: $answer"
done
[ "$(status "$URL?ticket=$TICKET")" = 401 ] || fail "a ticket granted without the key streams"
ok "ros2 service call without the key, or with a wrong one: refused (unauthorized), still 401"

granted "$TICKET" 10 || fail "the grant was refused: $answer"
ok "granted for 10 s"
WRONG="${TICKET:0:31}x"; [ "$WRONG" = "$TICKET" ] && WRONG="${TICKET:0:31}y"
[ "$(status "$URL?ticket=$WRONG")" = 401 ] || fail "a ticket one character off should be 401"
ok "one character off: 401"

curl -s --max-time 2 -o "$LOG/two_seconds.mjpeg" -D "$LOG/headers" "$URL?ticket=$TICKET" || true
grep -qi 'multipart/x-mixed-replace' "$LOG/headers" || fail "not an MJPEG stream"
frames=$(grep -ac 'Content-Type: image/jpeg' "$LOG/two_seconds.mjpeg" || true)
[ "$frames" -ge 5 ] && [ "$frames" -le 25 ] || fail "$frames frames in 2 s (want 5-25 at a 10 fps cap)"
ok "$frames frames in 2 s at a 10 fps cap"
python3 -I - "$LOG/two_seconds.mjpeg" "$OUT" <<'PY'
import sys
data = open(sys.argv[1], 'rb').read()
start = data.index(b'\xff\xd8')
open(sys.argv[2], 'wb').write(data[start:data.index(b'\xff\xd9', start) + 2])
PY
file "$OUT" | grep -q 'JPEG image' || fail "the saved frame is not a JPEG"
ok "one frame saved: $OUT ($(file -b "$OUT" | grep -o '[0-9]*x[0-9]*' | tail -1))"

# One stream per ticket: re-opening (a Wi-Fi blip) replaces the old one, even at max_viewers=1.
t0=$(date +%s%N)
curl -s --max-time 6 -o /dev/null "$URL?ticket=$TICKET" & first=$!
sleep 1
curl -s --max-time 1 -o "$LOG/second.mjpeg" "$URL?ticket=$TICKET" || true
wait "$first" || true
first_ms=$(( ($(date +%s%N) - t0) / 1000000 ))
grep -aq 'Content-Type: image/jpeg' "$LOG/second.mjpeg" || fail "the re-opened stream got no frames"
[ "$first_ms" -lt 4000 ] || fail "the replaced stream stayed open (${first_ms} ms)"
ok "re-opening replaced the first stream (it ended after ${first_ms} ms)"

# Left open, the stream must end on its own when the ticket does — not when curl gives up.
started=$(date +%s)
curl -s --max-time 20 -o /dev/null "$URL?ticket=$TICKET" || true
lasted=$(( $(date +%s) - started ))
[ "$lasted" -lt 15 ] || fail "the stream outlived its ticket (${lasted} s)"
ok "the stream closed itself at expiry, after ${lasted} s"
[ "$(status "$URL?ticket=$TICKET")" = 401 ] || fail "an expired ticket should be 401"
ok "expired ticket: 401"

# A re-grant of the same ticket moves the expiry of the stream already open on it.
T2=$(new_ticket)
granted "$T2" 6 || fail "the grant was refused: $answer"
started=$(date +%s)
curl -s --max-time 25 -o /dev/null "$URL?ticket=$T2" & viewer=$!
sleep 1
granted "$T2" 12 || fail "the re-grant was refused: $answer"
wait "$viewer" || true
lasted=$(( $(date +%s) - started ))
[ "$lasted" -ge 9 ] && [ "$lasted" -lt 17 ] || fail "a re-granted stream lasted ${lasted} s, want ~12 (6 without the re-grant)"
ok "a re-grant extended the open stream to ${lasted} s"

# Slow loris: 24 sockets that never finish asking, each sending a byte every 1.5 s and redialled
# when dropped. A ticket holder must still get pictures while they run.
T3=$(new_ticket)
granted "$T3" 60 || fail "the grant was refused: $answer"
python3 -I - "$PORT" 24 1.5 14 <<'PY' &
import socket, sys, time
port, n, every, lasting = int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
socks, end = [], time.time() + lasting
while time.time() < end:
    while len(socks) < n:
        try:
            s = socket.create_connection(('127.0.0.1', port), timeout=1)
            s.sendall(b'G')
            s.setblocking(False)
            socks.append(s)
        except OSError:
            break
    time.sleep(every)
    alive = []
    for s in socks:
        try:
            if s.recv(1) == b'':
                raise OSError
        except BlockingIOError:
            try:
                s.send(b'E')
                alive.append(s)
                continue
            except OSError:
                pass
        except OSError:
            pass
        s.close()
    socks = alive
PY
pids+=($!)
sleep 4  # long enough that every socket has trickled past one 2 s receive timeout
for round in 1 2 3; do
  code=$(curl -s --max-time 2 -o "$LOG/loris.mjpeg" -w '%{http_code}' "$URL?ticket=$T3" || true)
  frames=$(grep -ac 'Content-Type: image/jpeg' "$LOG/loris.mjpeg" || true)
  [ "$code" = 200 ] && [ "$frames" -ge 5 ] ||
    fail "under a slow-loris flood a ticket holder got $code with ${frames:-0} frames"
  ok "under a 24-socket slow-loris flood, round $round: 200 and $frames frames in 2 s"
  sleep 1
done
echo "PASS"
