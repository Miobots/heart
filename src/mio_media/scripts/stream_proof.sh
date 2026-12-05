#!/usr/bin/env bash
# The live view's exit check without Gazebo (SIM.H7): the stream refuses without a ticket, serves
# pictures with one, and closes the stream itself when the ticket expires.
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
TICKET=$(head -c 24 /dev/urandom | base64 | tr '+/' '-_')   # 32 base64url characters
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
  -p max_fps:=10.0 >"$LOG/server.log" 2>&1 &
pids+=($!)
for _ in $(seq 30); do
  ros2 service list 2>/dev/null | grep -q '^/mio/view/grant$' && break
  sleep 1
done
sleep 2  # a few pictures, so the grant is not refused for a silent camera

grant() {  # ticket, seconds to live
  local at=$(( $(date +%s%3N) + $2 * 1000 ))
  ros2 service call /mio/view/grant mio_msgs/srv/GrantView \
    "{ticket: '$1', app_id: 'stream-proof', expires_at_ms: $at}" 2>&1
}

[ "$(status "$URL")" = 401 ] || fail "no ticket should be 401"; ok "no ticket: 401"
[ "$(status "$URL?ticket=$TICKET")" = 401 ] || fail "an ungranted ticket should be 401"
ok "ungranted ticket: 401"
grant short 10 | grep -q 'accepted=False' || fail "a short ticket should be refused"
ok "a ticket under 32 characters is refused by the service"

grant "$TICKET" 10 | grep -q 'accepted=True' || fail "the grant was refused"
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
echo "PASS"
