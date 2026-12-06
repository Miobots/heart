# Changelog — miobots-heart

Newest first. One entry per working session. Records what changed and, where it matters, what was
found to be wrong. See `HANDOFF.md` for the current state and the next step.

---

## 2026-12-06 — Second review: a spotter hit needs the opening words within one edit, not two

Two edits let everyday openers through whenever the spotter fired: "hey you", "ok so", "hello my",
"hey mom", "hey man", "hey mike", "a demo", "amigo" and more, now negative cases in `test_core`.
`wakes` allows one edit, on spellings of five letters or more; "hemiho" is gone (no `dev` clip, and
"he might" is within two edits of it). `dev` woken 59 / 81 (was 67), `test` 51 / 82 (was 63),
woken and answered right 37 / 82 (was 44); background false wakes still 0 in 3.3 h — in-sample,
narrated speech, not conversation. `fetch_background.sh` now checks every download and the
measured WAVs against `scripts/background.sums`. VOICE_EVAL §4b, HEART_DECISIONS 53.

---

## 2026-12-06 — The keyword spotter no longer wakes the voice pipeline alone

At threshold 0.0003 the spotter woke it about 30 times an hour on speech that never says "Hey Mio"
(VOICE_EVAL §4a). A stretch of speech now wakes it when its opening words are a `wake` spelling, or
when the spotter fires and those words are within two edits of one (`wakes` in `core.cpp`,
HEART_DECISIONS 53); `--wake either` keeps the old rule. Three more spellings from `dev` ("emu",
"hey mew", "hemiho"). On the same 3.3 h: 0 false wakes, from 101. On `test`: woken 63 / 82, from 78;
woken and answered right 44 / 82, from 53. Every number is in the vault's `VOICE_EVAL.md` §4b.

---

## 2026-12-06 — Dock, battery and patrol: second-review fixes (PR #20)

- **A fault before a goal is accepted no longer leaves it running.** `mio_power` cancels a dock,
  back-off or undock goal that arrives after the state has moved on (a supervisor fault sets idle
  while the goal is in flight), cancels the undock on a fault too, forgets cancelled goals and
  ignores their late results, so one cannot end a docking started after it.
- **An undock failure is its own failure:** ERROR `UNDOCK_FAILED` with its own `last_failure`, not
  `DOCK_FAILED` with the previous docking's reason.
- **Patrol and Nav2 not taking goals.** bt_navigator's action server answers, and refuses every goal,
  before it is active, so `action_server_is_ready()` let a patrol through that then "missed" every
  place. `mio_patrol` now asks `/bt_navigator/get_state` every 2 s and refuses to start
  (`navigation_unavailable: Nav2 is not active`) until it is active; a goal Nav2 refuses ends the
  patrol `failed`, reason `navigation_unavailable`, instead of skipping places. An ended patrol has a
  `reason` (asked, docking, fault, cancelled, navigation_unavailable). A supervisor fault ends it
  `preempted`, reason `fault`, rather than marking the rest missed. It does not start while the
  supervisor holds the wheels, or while docking, docked or undocking: undock first. Refusing is
  simpler than undocking by itself, and keeps the undock's failure where it is reported.
- **5 % (HEART_DECISIONS 26's safe shutdown), as a stop.** Below `shutdown_battery` (5 %), not
  charging, `mio_power` says "My battery is almost empty. I am stopping here; please put me on my
  charger.", reports ERROR `BATTERY_CRITICAL`, cancels every Nav2 goal (anyone's, for as long as it
  stays there) and starts no docking or undocking. It does not power anything off: that is the power
  board's job, and there is no power board yet.
- `sim_checks.sh`: `grep -q active` also matched `inactive`; now `^active`. `DOCK_FAILED` also matched
  `UNDOCK_FAILED`; now `message: DOCK_FAILED`. New checks `early` (a patrol asked for before Nav2 is
  active) and `critical` (5 %). `blocked` retries dropping the box (`ros_gz_sim create` timed out
  listing worlds once) and says so if it cannot.

**Measured** (headless small_house, its own ROS domain and Gazebo partition, final build):
`CHECKS="patrol low"` at real-time factor 1.0: patrol done, nothing missed, 52 s; BATTERY_LOW at
24.91 % with nothing said; the line at 14.87 %; patrol `preempted`, reason `docking`; docked and
charging. `CHECKS="early blocked critical"` at real-time factor 0.58: start refused while
bt_navigator was `inactive [2]`; blocked dock: six server retries over two `dock_robot` calls, then
the give-up line and `DOCK_FAILED`, 136 s; at 3.99 % the shutdown line, `BATTERY_CRITICAL`, the
patrol `preempted` (reason `cancelled`), 0.0 m moved in 3 s, a new goal cancelled and `/mio/dock`
answered "battery critical: not moving".

**Deferred, not implemented:** HEART_DECISIONS 26's "refuse a new long goal below the margin needed
to reach the dock". Nothing refuses a goal on the battery level yet; the 15 % return cancels it
instead. It needs an estimate of the energy to reach the dock from the goal, which nothing has.

---

## 2026-12-06 — The live view, after the second review (SIM.H7, HEART_DECISIONS 54)

A slow loris no longer locks a viewer out: a request has 2.5 s in all, at most 16 connections wait
to finish asking (a new one evicts the oldest), and they never hold a viewer's slot —
`stream_proof.sh` runs 24 trickling sockets and still streams. `mio/view/grant` takes a `secret`:
the stream writes a random key to a 0600 `grant_key_file` at start and refuses a grant without it,
and the gateway reads it per grant (`view_grant_key_file`). `sim.launch.py` and `navigation.launch.py`
keep ROS discovery on the machine (`discovery_range`, default `LOCALHOST`). `navigation.launch.py
gateway:=true` now starts `mjpeg_server` too, with a `view_host` argument; a loopback link address is
no address for a phone, so grants are refused `no_lan_address` until it is set, and set, the stream
binds to it. A re-grant extends an open stream; a new session never shows the last one's frame;
shutdown waits for every connection; a bad `bind_address` says so.

---

## 2026-12-05 — The live view: the camera on the LAN, to a ticket (SIM.H7)

`mio_media`'s `mjpeg_server` (C++) serves `/camera/image_raw` as MJPEG at `GET /view?ticket=…`
(parameter `port`, default 8081). It answers `401` without a valid, unexpired ticket (compared in
constant time), at most `max_viewers` streams (default 2) at `max_fps` (default 10), encodes only
while someone watches, holds one stream per ticket (a new one replaces the old), and closes the
stream itself at `expires_at`. It refuses a grant while the camera is silent, and ends a stream
whose pictures stop — the hook for the H7.3 cut-line, which will stop them in hardware. It never
speaks the protocol: `mio_gateway` takes `view.grant`, hands the ticket over on `mio/view/grant`
(`mio_msgs/srv/GrantView`, the first interface in `mio_msgs`), and ACKs with
`stream_url = http://<view_host>:<port>/view` once the stream has it. `view_host` defaults to the
address the gateway reaches the Brain from; set it when that is not the address the phone can reach.
The manifest says `camera-view` only while the stream's service is up. `src/mio_media/scripts/
stream_proof.sh` checks it without Gazebo; `src/mio_gateway/scripts/app_view.ts` plays the app.

---

## 2026-12-05 — A dock, a battery, docking with a failure ladder, low-battery return and patrol (sim)

S4's robot side, in simulation (vault `SIM_PLAN.md`: SIM.H5, SIM.H8, H6.1/H6.3, SIM.H9, H9.1). No
gateway, Brain or protocol change: everything is a ROS interface the gateway can be wired to later.

**The dock (SIM.H8).** `small_house.sdf` has `mio_dock` on the hall's west wall (face at x = −2.35,
1.7 m clear in front and 0.45 m either side on the saved map): a 0.15 m plate under the LiDAR's
plane, a black-on-white fiducial placeholder, and a green contact pad. Docked means base_link at
(−2.15, 0.95), heading −x — `mio_docking/config/docks/small_house.yaml`, the one file the docking
server and the sim battery both read (`home_arena.yaml` is empty: no dock there).

**The battery (SIM.H5).** `mio_sim sim_battery` (C++) publishes `sensor_msgs/BatteryState` on
`/battery_state` — the topic the real ADC driver should use, and the one Nav2's docking server reads.
It drains with distance (0.05 %/m) and time (0.002 %/s) and charges (0.05 %/s, +1.5 A) only while
base_link is within 8 cm and 20° of the docked pose — measured on Gazebo's ground truth (a
`PosePublisher` in `mio_gazebo.xacro`, bridged to `/mio_sim/ground_truth`), not on AMCL, so a robot
that only believes it is docked does not charge. Current is negative while discharging, positive on
the contacts (0.2 A trickle when full). `sim.launch.py battery:=` sets the start level;
`ros2 param set /sim_battery level 21.0` sets it during a run; the rates are parameters too.

**Docking (H6.1/H6.3).** Nav2's own docking server (`opennav_docking`, already in the source build
and already started by `nav2_bringup`), configured in `nav2_params.yaml` (`# mio:`): one dock type
`mio_dock`, `SimpleChargingDock` on the dock's **known map pose** (`use_external_detection_pose:
false`) and charging confirmed by **current on `/battery_state`** (`use_battery_status: true`,
`charging_threshold: 0.1`). `navigation.launch.py` adds the world's dock database. On top,
`mio_docking mio_power` (C++) runs the failure ladder: (1) the server's three retries from the
staging pose; (2) back off 1.2 m and 0.4 m to one side and dock again; (3) give up — the give-up
line on `/mio/say` and `DOCK_FAILED` (ERROR, name `mio_docking`) on `/diagnostics` — and no more
tries until someone asks again. `/mio/dock` and `/mio/undock` (`std_srvs/Trigger`) start it from
the command line; `/mio/dock/state` (latched `std_msgs/String`) says idle / docking / backing_off /
docked / undocking / failed.

**Low battery (SIM.H9).** The thresholds are HEART_DECISIONS 26's, as parameters (the decision
wins over SIM_PLAN's 20 %): under `warn_battery` (25 %), not charging, `/diagnostics` says
`BATTERY_LOW` (WARN) and nothing else changes; under `low_battery` (15 %) `mio_power` **cancels**
every Nav2 goal (cancel, not finish: a goal can be long, and the threshold is the margin to reach the
dock), says "Excuse me, I need to charge." and docks. Once per discharge: it re-arms above 30 % or on
charging. It never fights the safety supervisor: no
docking starts while the supervisor reports a fault, one in progress is cancelled, and a
low-battery return waits for the fault to clear.

**Patrol (H9.1).** `mio_docking mio_patrol` (C++) drives the `route` parameter (default kitchen →
dining room → living room) through the named places of the map's regions file — the same file the
gateway reads — one `NavigateToPose` at a time. `/mio/patrol/start`, `/mio/patrol/stop`
(`std_srvs/Trigger`); progress on `/mio/patrol/state` (latched JSON: state, index, of, place,
missed). A place it cannot reach is skipped and listed; docking pre-empts it ("preempted"). No
schedule yet — the scheduler that fires reminders should start it.

**Measured** (`src/mio_docking/scripts/sim_checks.sh`, headless small_house, its own ROS domain and
Gazebo partition; the run that passed every check, with other simulations sharing the machine — the
real-time factor read 0.38 at the start):
- patrol kitchen → dining room → living room: done, nothing missed, 79 s; the battery 79.98 % →
  78.96 % over it. Started again and stopped on `/mio/patrol/stop` mid-route: stood still (0.0 m in
  3 s after).
- docked from the living room, the kitchen and the bedroom: 42 s, 94 s, 32 s; charging each time
  (+1.5 A, status CHARGING); base_link really 0.05, 0.08 and 0.04 m from the docked pose (ground
  truth). The kitchen one was at the edge of the 8 cm contacts — known-pose docking is AMCL-limited.
  Earlier runs: 0.04–0.06 m, and one first approach stopped short and was saved by the server's
  retries (before the pad was widened).
- low battery mid-patrol, re-run alone after the thresholds became decision 26's (`CHECKS=low`; 27 %,
  drain raised to 0.25 %/s, real-time factor 0.55): `BATTERY_LOW` on `/diagnostics` at 24.99 % with
  nothing said and the patrol still running; at 14.96 % "Excuse me, I need to charge.", the patrol
  ended "preempted", and it was docked and charging 142 s after the line (from beyond the dining
  room, at about half real time). With the earlier 20 % threshold: docked 20 s after the line.
- a box dropped between the staging pose and the dock: six server retries over two `dock_robot`
  calls (the back-off re-approach between them), then the give-up line on `/mio/say` and
  `DOCK_FAILED` on `/diagnostics`, 132 s after the request.

**Found on the way.** (1) A cancel is answered before the goal ends: docking straight after
cancelling a patrol's goal was refused by Nav2 ("another navigator is processing"). `mio_power` now
waits for `navigate_to_pose` to report no active goal (up to 10 s) before docking. (2) The docking
server's own "undock" fails when the robot is not on a dock; `/mio/undock` now answers "not docked"
instead of reporting a failure. (3) gz-sim's `PosePublisher` publishes the model's pose on `/mio/pose`,
not `/model/mio/pose`. (4) nlohmann's `items()` on a temporary dangles — the patrol read no places
until the parsed file was given a name.

**Not done / pending:**
- **No AprilTag detector.** `ros-lyrical-apriltag-ros` and `-apriltag-detector` are in the ROS apt
  repo but not installed here (needs `sudo apt install`). Until then the dock is found by its known
  pose, so docking is only as good as AMCL; the dock's face is a plain placeholder, not a tag.
- No photo with the give-up (the camera exists; the gateway wiring comes later).
- Patrol does not undock first: since the second review it refuses to start while docked or
  undocking ("undock first").
- The gateway does not yet expose any of this (dock, battery, patrol) on the wire.

---

## 2026-12-05 — The gateway survives a Nav2 goal it did not send

A Nav2 goal from any other client (`ros2 action send_goal`, RViz's Nav2 Goal, mio_power, mio_patrol)
silenced the gateway's robot side for good: its parameter services stopped answering and the next
`nav.goto` timed out at the Brain, with nothing logged. **Cause:** rclrs 0.8.0 knows
`RCL_RET_ACTION_CLIENT_TAKE_FAILED` as 2103; Lyrical returns 4103 (ros2/rcl#1191 moved the action
codes to 4XXX from Kilted on). The unknown code is not treated as "nothing to take", so it ends the
wait set that holds the action client. **Fix:** `mio_gateway` uses rclrs 0.8.0 with upstream's
unreleased fix (ros2-rust/ros2_rust#730), vendored at `third_party/rclrs-0.8.0-patched` through
`[patch.crates-io]`. The supervisor is not affected — it has no action client or server, and its
codes (401, 601, 801) always matched. `src/mio_gateway/scripts/foreign_goal_proof.sh` is the
regression check: it failed on main (parameter service silent, second `nav.goto` not accepted) and
passes with the fix.

---

## 2026-12-05 — H4.0 accepted for one speaker; review fixes

`H4.0` is done for one speaker, measured on that person's recordings (HEART_DECISIONS 52). What its
exit check also asked for — false triggers per hour (before `H4.1`), a live-microphone session, a
second speaker, the transcript audit, the voices' listening check, `base` against `small`, and
recognition — is in the vault's backlog, `03 Engineering/Backlog/H4.0_VOICE_FOLLOWUPS.md`. Review
fixes on the way: the VAD's sample count wrapping after ~37 h no longer breaks the lead-in, pipes are
closed when a child fails to start, the whole capture pipeline is stopped on exit, and
`MIO_VOICE_CORE_ONLY` lets CI run `test_core`.

---

## 2026-11-25 — The robot keeps and fires its own reminders (SIM.H1)

`mio_gateway` takes `sched.window` — the next 72 h of reminders, already expanded by the Brain — and
replaces whatever it held. It fires each occurrence on the robot's own wall clock, **connected or
not**: the text goes out on `/mio/say` (`std_msgs/String`, for the voice node to speak) and a
`sched.fired` event goes through the outbox like any other fact, stamped at the announcement. The
window and what has fired are written to `schedule_file` (default
`$XDG_STATE_HOME/mio_gateway/schedule.json`, written whole and renamed), so a restart neither forgets a
reminder nor repeats one. A moment that passed while the robot was off is announced up to 15 min late
and not after (`LATE_GRACE_MS`; a missed one is not reported yet — no topic for it). The manifest now
says `reminders: available`.

The logic is in `session.rs` (`clock()`, `restore_schedule()`); `main.rs` calls `clock()` every
second, and `offline()` now keeps calling it while a dial hangs or the link is down.

Run in Gazebo against Brain `feat/reminders` (vault STATUS has it): "remind me to check the oven in one
minute" → window saved on the robot → Brain killed → `/mio/say` "Check the oven" 0.64 s after it was
due, the firing waiting on disk → Brain back → recorded once, outbox empty → gateway restarted → the
schedule restored and nothing announced again. `cargo test`: 28 + 3 conformance.

**The Brain is heard aloud.** `voice.speak` is now said on `/mio/say` too — but only while a speaker
is subscribed there (`mio_voice`'s `mio_say`, branch `feat/voice-say`); with none, it is refused as
before, at once. The manifest's `local-voice` follows the same check: `degraded`, "speaks, but does
not listen yet", while a speaker is up, `unavailable` otherwise. Run in Gazebo: "say salam in urdu"
→ heard in Urdu ("سلام", 103 ms to synthesise), then English; a one-minute reminder spoken 0.8 s after
it was due and recorded once by the Brain.

**Fixed after review.** (1) A reminder due in the same second the link was declared dead was marked
fired but never said nor stored: `talk()` dropped every output after `Close`, and after a failed send.
It now runs `clock()` before `tick()` and handles every output that is not for the wire (disk, robot)
before it sends anything or closes. (2) An occurrence stayed in the schedule after it was handled, so
once `fired` forgot it (4 days) it came due again and the schedule file was rewritten every second;
`clock()` now drops each moment from the schedule once handled. (3) A `voice.speak` with empty text
is refused as `invalid_speak_payload` (as the Fake Heart does), not `local_voice_unavailable`. (4)
`schedule_file` is fsynced before the rename. `cargo test`: 30 + 3 conformance.

---

## 2026-11-25 — A face camera, a whole house to drive in, and its map

The robot has a forward camera (`mio_description/urdf/sensors/camera.xacro`: 640×480, 15 Hz, ~70°,
under the LiDAR's scan plane, tilted up 0.2 rad), bridged to `/camera/image_raw` and
`/camera/camera_info` in `camera_optical_frame`. Its numbers are placeholders until the camera is
chosen (HARDWARE.md C3). RViz's `sim.rviz` shows it in a Camera panel.

`world:=small_house` is AWS RoboMaker's Small House (MIT-0): bedroom, living room, dining, kitchen,
87 pieces of furniture. The models are fetched by `sim-assets.repos` into `sim_assets/` (gitignored,
~82 MB) and installed by `mio_sim`; the world file is ours. `build.sh` builds only `src/`, so the
house's Gazebo Classic package is never built.

**Breaking: `sim.launch.py world:=` now takes a name, not a path** — `world:=small_house`, resolved
to `mio_sim/worlds/<name>.sdf`. The old form `world:=/full/path/home_arena.sdf` is not rejected: `.sdf`
is appended, it silently resolves to `/full/path/home_arena.sdf.sdf` (a relative path to
`worlds/<path>.sdf.sdf`), and Gazebo fails to find it. A run that left `world` at its default
(`home_arena`) is unchanged, and so is the saved map.

```bash
mkdir -p sim_assets && vcs import sim_assets < sim-assets.repos && ./build.sh
ros2 launch mio_sim sim_rviz.launch.py world:=small_house     # Gazebo 3D window + RViz with the camera
```

Measured headless, small_house: real-time factor 1.00, camera 14.8 Hz, LiDAR 9.2–9.7 Hz, Gazebo
~360 MB; 0.3 m/s for ~2 s drove `/odom` to x = 0.63.

**Found:** upstream's world loads in Gazebo Classic only. gz-sim 10 refused it for invalid inertia
(46 models give a mass with no inertia; the shoe rack lists `ixx` twice and `izz` never), so
`mio_sim` drops those blocks when installing (every piece is static). And gz-sim does not pass a
wrapping model's `<static>` down to the model it includes, so the furniture was loose and the house
ran at 0.4× real time; the world now includes each piece as static.

**Found:** on this hybrid laptop Gazebo rendered on the Intel iGPU, and the LiDAR fell to ~8.4 Hz in
the house. `sim.launch.py` now renders on the NVIDIA GPU when its EGL vendor file exists.

**The house is mapped** (`mio_nav/maps/small_house.{pgm,yaml}`, 18.75 × 11.2 m at 5 cm). Mapped
with `mapping.launch.py` and Nav2's `navigation_launch.py` (no AMCL) driving the robot through 12
stops in every room, planning into unknown space: all 12 succeeded, ~5 min. Its walls match the
house's reference map to within 5 cm, so the map frame is the world frame and the robot's spawn at
the origin is AMCL's initial pose, as for `home_arena`.

`navigation.launch.py world:=small_house` picks that map and `small_house.regions.json` (kitchen,
dining room, living room, bedroom, gym, front door — each checked to have 0.35 m clear on the map);
`world` defaults to `home_arena`, and `map:=` / `regions_file:=` still override. With AMCL on the
saved map, the robot reached all six places in turn (18–35 s each). At the front door AMCL put it
0.24 m from where Gazebo had it — inside Nav2's 0.25 m goal tolerance, one sample, not yet measured
properly.

**I3b ran here** (vault `STATUS.md` has the run): the real Brain, through gateway `main`, drove the
robot to the house's kitchen, cancelled a drive on "stop", and explained an `active_fault` refusal.

**Found — a righted robot doesn't know where it is.** For the refusal the robot was tipped and set
upright with Gazebo's `set_pose`, which also turned it round. AMCL never noticed: after `~/clear` the
next goal "succeeded" with AMCL putting the robot in the kitchen and Gazebo 4.8 m away, having driven
the opposite way. Teleporting exaggerates it, but a person standing a fallen robot up does the same.
Clearing the tip-over lock should probably make the robot relocalize (or at least spread AMCL's
particles) before it accepts a goal — open question for HEART_DECISIONS.

**Fixed after review.** `sim.launch.py` forces the NVIDIA renderer only when its kernel module is
loaded too (`/proc/driver/nvidia/version`), not on the userspace files alone, which broke sensor
rendering. `mio_sim` reconfigures when `sim-assets.repos` or the fetched models change, so a later
`vcs import` or a bumped pin is picked up by the next build; the first fetch into a workspace that
had no `sim_assets/` still needs `./build.sh --packages-select mio_sim --cmake-force-configure`,
which the missing-models warning now says. An `<inertial>` with no closing tag after it stops the
configure with an error instead of hanging it. `camera:=false` on `sim.launch.py` (and
`rsp.launch.py`) leaves the face camera out of the robot, for headless runs that don't need it;
the default is unchanged.

**Not done:** the camera renders in every world, including the headless proofs — one more load on a
machine that H3.3 found can fall behind. Picture frames in the house render blank (upstream's
texture paths point outside the package).

---

## 2026-11-23 — H4.0: it wakes for a person now, and answers in seconds

One speaker recorded the 163-clip corpus. The first pass over it found that `mio_voice` woke on 18
of the 82 held-out clips and took about 14 s to answer. Tuned on the other half only, it now wakes
on 78 and answers a listed command in 4 s; 53 of the 82 get the right answer, where 15 did.

**Found:** the wake check had no limit on how much it wrote. It is meant to read the first two or
three words; instead the decoder ran on, repeating itself to fill its window, and a check costed at
a third of a second took several. Capped at eight tokens.

**Found:** the keyword spotter's threshold, 0.15, was right for the synthetic voice and useless for
a person: 1 clip in 81. At 0.0003 with a higher boost and nine more spellings it fires on 65.

**Found, late, by replaying recordings into `listen`:** `eval` was scoring something `listen`
never hears. A recording has a second of quiet room before the speech; a live stretch of speech
starts on its first sound. Cut that way the spotter fired on 6 clips in 81, not 63, and the
recogniser got 36 of 46 listed requests where it had got 40. Every stretch now comes with the
0.4 s the microphone heard before it (`kLeadIn`, `--lead-in`) — real audio, because zeros in front
do not work — and `eval` cuts each recording the way `listen` would. `scripts/replay.sh` is the
check that found it.

**Found:** this speaker's "Hey Mio" reaches the recogniser as "Amio" — 19 times in 81 — and as
"Emio", "Hey Miu", "And my", "Hey my", "Emil". Six spellings were added; the ones ordinary speech
also opens with were not.

**Decided:** either detector wakes it (`--wake both`, the default). They miss different clips.

**Decided:** the phrase is removed from the transcript, never cut from the audio. The spotter's
"it ended here" is late often enough to take the first word of the request: 23 of 46 listed
requests right when cut, 38 when stripped.

**Decided:** the speech model's window is 15 s, not 30. A stretch of speech is at most 12 s, and on
recordings the shorter window was no less accurate and twice as fast. The closed-list match is
0.30, from 0.25: two more listed requests answered, none let in that should not be.

**Rejected:** giving the recogniser the spelling as a hint. It looked like the best result of the
day until the leading silence was trimmed from the recordings; then it fell from 63 to 5, because
with the hint the recogniser treats the phrase as already said and skips it.

**Not done, and it matters more now:** how often it wakes when nobody called it. Both detectors
were loosened, and these recordings cannot answer it — every one contains the phrase. A third of
listed requests are still heard wrongly. One voice, one microphone, and nobody has yet spoken to
`listen` live. The held-out half was run twice, once before the scoring was corrected; both runs
are in the vault's `VOICE_EVAL.md`.

---

## 2026-11-23 — H3.3: the outbox, proven in Gazebo across an outage

`src/mio_gateway/scripts/outbox_proof.sh` runs the whole thing headless and checks it: Gazebo, Nav2,
the supervisor, this gateway and the real Brain, on their own ROS domain and Gazebo partition, with
`wiretap.ts` (Bun, no dependencies) between gateway and Brain writing down every message and
`app_goal.ts` playing the app. The Brain is killed while the robot drives to the living room; the
drive ends (`success: true`) and the robot is tipped over with no Brain; the gateway is `kill -9`ed
and restarted; and when the Brain returns, every stored event crosses once, in order, with the time
it happened, and is confirmed before it leaves the disk. All checks passed.

**Found:** a loaded machine fails it. With another process on four cores, Gazebo fell behind real
time, the supervisor called the IMU silent, and Nav2's answer missed the gateway's 5 s.

**Found (Brain):** a goal started from the app is not one the Brain tracks; its progress and result
are logged as "unmatched" and dropped.

---

## 2026-11-23 — H3.2: the durable outbox

`mio_gateway` keeps every event on disk until the Brain confirms it. An event — `nav.result`,
`diag.fault`, whatever `queues_in_outbox` names — is a file in `outbox_dir` before it is on the wire,
and leaves only when an `ACK sys.receipt` names its `msg_id` (ENVELOPE §8). Whatever the Brain has
not confirmed goes out again, oldest first, after every welcome, with its `msg_id` and both clocks
and a fresh `seq`. This replaces the hundred facts held in memory since H3.1.

`src/outbox.rs` is the disk: one file per event, numbered rather than named by `msg_id` (whose time
half follows a wall clock that can jump back), written beside its name, flushed, renamed into place
and the directory flushed. `session.rs` still decides everything and does no I/O: it says
`Out::Store` before the `Out::Send` of the same event and `Out::Forget` on a receipt, and `main.rs`
does both — including during an outage, where it used to drop what the session said.

Verified with the real node and the real Brain (`feat/event-receipts`): with no Brain and no
supervisor the gateway raised `SAFETY_SUPERVISOR_NO_DATA` and stored it; `kill -9`; the file was
still there; Brain up, gateway restarted — "1 event(s) still waiting", let in, sent, and deleted on
the receipt. `cargo test`: 25 library tests and 3 conformance tests.

**Decided:** progress (`nav.feedback`) never waits, nor do heartbeats or the manifest — stale a
moment later, and a fsynced write a second while driving would wear the card for nothing. The
protocol said progress queues; it now agrees (`miobots-protocol` `conformance/outbox.json`, which
the conformance test holds this side to).

**Found:** the Brain never sent `sys.receipt`, so an outbox could never have been trimmed. It does
now (brain `feat/event-receipts`), and acts on a re-sent copy once.

**Found:** the gateway does not stop on SIGINT, before this change as well as after; SIGTERM stops
it. With the outbox that costs a slow shutdown, not events.

---

## 2026-11-18 — H3.1: the gateway dials the Brain and drives the simulated robot

`src/mio_gateway` is no longer a scaffold. It dials the Brain over WebSocket, says hello, and turns
`nav.goto` into a Nav2 goal — by coordinates, or by a name looked up in
`mio_nav/maps/home_arena.regions.json` — then sends the ACK Nav2 gave, progress once a second and
the result. It also sends a heartbeat every 5 s, the robot's half of the capability manifest, and
the supervisor's faults as `diag.fault`. `navigation.launch.py gateway:=true` starts it.

`src/session.rs` holds every decision and has no socket and no ROS in it; `src/main.rs` moves
messages between the socket, Nav2 and the supervisor. The library needs no ROS, so CI keeps testing
it with plain `cargo test`; the node is behind the `ros` feature.

Verified headless against the real Brain on a spare port: an app-role client asked for `(1.0, 0)`
and for `"Living Room"`, the Brain relayed both, the robot drove to x = 0.79 and then x = −1.42,
and the Brain logged 13 valid `nav.feedback` and 2 valid `nav.result`. And against a scripted
Brain, 35 checks: retry, cancel, refusals, a 20 s outage, a tip-over.

**Found:** the Brain does not do what ENVELOPE.md says in several places, and the gateway follows
the Brain. It cancels on a new `corr_id` and names the goal in the payload. It sends a room's name
and no coordinates. It never retries a command, never sends `sys.error` or `sys.receipt`, and
ignores an `ERR` — so an unsupported command is refused with an ACK, which it hears at once. Its
check on `nav.result` needs a `final_pose`, always. The list is in HEART_DECISIONS 49.

**Found:** Nav2 reports 0 m remaining until it has planned a path. Passed on, the first progress
message said "arrived" a second after the robot was asked to leave. Not forwarded now.

**Found:** an event held while the link was still connecting used up a `seq`, leaving a gap on the
wire. The stand-in Brain's check for gaps caught it; a held event is numbered when it is sent.

**Found:** a goal stamped with the gateway's clock would be in Nav2's future in simulation. Goals
go out unstamped, which Nav2 reads as "now".

**Found:** the simulated house's bedroom has no door.

**Not explained:** Nav2 failed to finish starting twice in about two dozen bring-ups. See HANDOFF.

---

## 2026-11-18 — H2.4: the tip-over lock, and 10 ms more room for the 400 ms stop

`mio_safety_supervisor` now reads tilt off `/imu`. Past 30° for 100 ms it stops the wheels, **then**
reports `TIP_OVER` on `/diagnostics`, and stays locked until `~/clear` (`std_srvs/Trigger`) is
called with the robot upright for a second. Halt first, report second: the stop goes out in the
IMU callback, the report on the watchdog's next tick.

Verified headless in Gazebo, three times, with drive commands arriving the whole time: dropped on
its side → stop published 80–120 ms after the tilt passed 30°, report 13–15 ms after the stop; set upright
→ 0 of 210 messages on `/cmd_vel_safe` non-zero and 0 mm on `/odom`; `~/clear` on its side refused,
upright accepted, and it drove on.

**Decided:** no usable IMU data means no motion. A silent IMU is its own fault (`IMU_NO_DATA`) and
clears itself when the IMU has been back for 100 ms; so is an orientation marked unknown (REP 145,
covariance `-1`). A subsystem that stops reporting is failed, not quiet (HEART_SPEC R9).

**Decided:** faults go out as `diagnostic_msgs` on `/diagnostics`, once a second and at once on a
change — ROS's own mechanism, not a new message. `mio_msgs` stays empty.

**Found:** the 400 ms stop had less room than the first measurement said. "Still" was read off the
speed on `/odom`, which is a 20 ms average and reads zero one sample late; a later top-speed run
read 409 ms, 389 by position. `brake_ms` is now 160 and silence 240 ms — the floor — and ten runs
measured by position stood still at **283–357 ms**.

---

## 2026-11-18 — H2.3: the safety supervisor, and Rust nodes without ros2_rust

`src/mio_safety_supervisor` is no longer a scaffold. It subscribes `/cmd_vel`, clamps it, and is
the only publisher of `/cmd_vel_safe`; the Gazebo bridge now forwards `/cmd_vel_safe` and nothing
else. When commands go silent it publishes stop, on a monotonic clock, early enough that the robot
is **standing still within 400 ms of the last command**: 250 ms of silence, then up to 150 ms of
braking. `src/lib.rs` holds the decisions and has no ROS in it — that is what `cargo test` covers;
`src/main.rs` is the glue. `sim.launch.py` starts the node, with `respawn`.

Verified headless in Gazebo: a publisher killed mid-drive, ten runs across ±0.5 and ±0.3 m/s,
±2.0 rad/s, and 0.5 m/s with −1.0 rad/s — robot standing still **308–382 ms** after the last
command (stop out at 232–249 ms, braking 74–134 ms). A Nav2 goal driven through the supervisor
still `SUCCEEDED`, and a supervisor killed with `kill -9` came back publishing stop.

**Found:** `ros2_rust`'s colcon tooling (decision 31) is not needed. Lyrical ships its message
types as Rust, and `rclrs` 0.8.0 + `ros-env` 0.3.0 build against it with plain cargo. A small
`CMakeLists.txt` has cargo build the node inside `./build.sh`, so the package lost its
`COLCON_IGNORE`. `cargo` is now needed to build the workspace.

**Found:** waiting 400 ms and then stopping is not "stopped within 400 ms". The first version did
that and the robot stood still at 590–613 ms, because the simulated drive (1.5 m/s², 3.0 rad/s²)
needed 200 ms to brake from 0.30 m/s — and 333 and 667 ms from its limits, more than the whole
promise. The 400 ms is now split: `stop_within_ms` 400 less `brake_ms` 150 leaves 250 ms of
silence. The simulated drive brakes at 4.5 m/s² and 20 rad/s², and `max_linear` is 0.5 m/s. The
supervisor refuses to start if braking leaves under 240 ms — two 100 ms teleop frames, so one lost
frame is still never a stop.

**Found:** braking that hard has a price. The drive's acceleration limits are also its brake
limits, so a step command or a stop at full speed *while turning* can slip the wheels: heading
from `/odom` was off by 0.0–1.8° against Gazebo over four such runs. Straight lines and spins on
the spot stayed exact, and the old limits never slipped. Nav2 ramps its own commands; a keyboard
does not. Ramping speed *increases* — in the supervisor or the MCU — would remove it.

**Found:** `teleop_twist_keyboard` publishes once per key press, so with a deadman in the path
keyboard driving is hold-to-drive, and a tap is a quarter-second nudge.

**Found:** `ros2 launch` killed with SIGTERM exits and leaves every child running (4 of 4 here). A
supervisor left over from an earlier run is a second publisher on `/cmd_vel_safe`. Stop launches
with Ctrl-C; that was checked and leaves nothing behind.

---

## 2026-10-12 — H4.0: the offline voice pipeline, standalone on a laptop (built, not yet measured on a voice)

`src/mio_voice` is no longer a scaffold. It is a C++ program, `mio_voice`, that runs the whole
offline chain with no robot, no ROS and no network: wake phrase → whisper.cpp → the four named
stages → a Piper voice. Plain CMake with `COLCON_IGNORE`; engines and models live in
`~/.cache/mio_voice`, fetched by `scripts/fetch_deps.sh` with pinned checksums. `README.md` in the
package has the build, the commands and how to measure.

`src/core.cpp` holds every decision and links no engine, so the stage order and the rule that
cannot bend are tested without one: **if local search returns nothing, the model is never
started.** The model is a child process (`llama-completion`), so that is a process count, and it
may only emit `{"row": N, "ask": "where"|"when"|"none"}` — a template speaks the reply.

**Not done.** H4.0's exit check needs real recordings and there are none yet. Everything measured
so far is on text or on synthetic speech; the numbers and what is still missing are in the vault's
`VOICE_EVAL.md`. Record with `src/mio_voice/scripts/record.sh`.

**Found:** an English wake phrase in front of Urdu speech makes whisper's language detector call
the whole thing English and transcribe the Urdu as nonsense. The language is now judged on the
audio after the first 0.9 s, and the phrase is stripped from the transcript.

**Found:** left to choose among all its languages, the detector often hears Urdu as Hindi and
writes Devanagari. Only English or Urdu is allowed; Hindi counts as Urdu.

**Found:** a vocabulary prompt (a list of room and object names) made the recogniser echo the list
back instead of the speech. Removed.

**Found:** Qwen3.5's chat template aborts `llama-completion` on a lone system message ("No user
query found"), so the instructions go in the user turn. With the model's default context a 1.1 GB
model peaked at 2.7 GB; `-c 1024` brings a 0.5 GB model to under 0.9 GB.

**Found:** the keyword spotter misses a good share of synthetic "Hey Mio"s, fewer with the
full-precision model files and a wider search than with its defaults. A second detector — the
first 2.5 s transcribed as English — exists alongside it; which one ships is decided on recordings.

**Found:** `unshare -rn` is blocked by AppArmor on Ubuntu 26.04. `bwrap --unshare-net` is not, and
is how "runs with no network" is shown.

---

## 2026-10-01 — H2.2: routing around an unmapped box, and odometry that is honest in turns

`mio_sim/models/obstacle_box.sdf` is a static 0.3 × 0.3 × 0.5 m box to drop in the robot's path
mid-run. H2.2 needed **no Nav2 change**: the stock costmaps already mark `/scan` obstacles, and the
robot replans and goes round. Verified three times against Gazebo ground truth — closest approach
0.20–0.31 m, every goal `SUCCEEDED`.

**Found:** odometry was wrong whenever the robot turned. Cylinder wheel collisions contacted the
ground at their rims (effective track ~0.176 m against the 0.20 m odometry uses), so spins
overshot by ~12% and a 3 m run drifted 0.7 m. H1.3 drove straight only. Wheel collisions are now
spheres, and odometry matches ground truth in spins, arcs and zigzags.

---

## 2026-10-01 — H2.1: AMCL and Nav2 goals in simulation

`mio_nav/launch/navigation.launch.py` wraps `nav2_bringup`'s `bringup_launch.py` with the saved map
and `mio_nav/config/nav2_params.yaml` — the stock file with the robot radius (0.12 m) and AMCL's
initial pose changed, each marked `# mio:`. Keepout and speed zones are off; there are no masks.

**Found:** Nav2 on Lyrical publishes `TwistStamped` on `/cmd_vel` (`enable_stamped_cmd_vel`
defaults to true), and the bridge carried plain `Twist`, so Nav2 would plan and the wheels would
never turn. The bridge is now `TwistStamped`; teleop needs `-p stamped:=true`.

**Found:** the saved `home_arena` map covers ~2 m around the spawn point, not the house. See
`HANDOFF.md`.

---

## 2026-09-27 — Documentation caught up with Phase 1

Docs only. `README.md` and `CLAUDE.md` still said *scaffold only, nothing is implemented*, and
`HANDOFF.md`'s "next step" still debated whether to start Phase 1. They now record Phase 0.1 and
Phase 1 as done and name Phase 2 (`H2.1`, AMCL and Nav2 goals) as next. `ANTIGRAVITY.md` told you to
run `mio_bringup real.launch.py`, which does not exist yet; it now shows `mapping.launch.py` and
marks the hardware launch as Phase 5. `HANDOFF.md`'s simulator version is corrected to gz-sim 10.5.0.

---

## 2026-09-20 — Wheel geometry has one home, and H1.3 finally has a number

### Summary

`mio_gazebo.xacro` hard-coded `wheel_separation` as `0.20` and `wheel_radius` as `0.033` inside the
DiffDrive plugin, while `mio_core.xacro` declared the same two values as xacro properties and built
the wheels from them. Both files agreed, so nothing was broken — but these two numbers are what
converts wheel rotation into distance. A copy that drifts from the model does not fail loudly; it
makes `/odom` quietly wrong, which is precisely the failure `H1.3`'s *"1 m driven ≈ 1.0 m"* check
exists to catch. They are both included from `mio.urdf.xacro`, so the properties were already in
scope and this is a two-token fix.

While verifying it, ran `H1.3`'s exit check and **wrote the number down**. `HEART_TASKS.md` records
the check as *"Passed on 2026-08-19"* but no measured value appears anywhere in the repo or the
vault, so the claim could not be re-checked by anyone.

### Changed

- **`mio_description/urdf/mio_gazebo.xacro`**: the DiffDrive plugin's `<wheel_separation>` and
  `<wheel_radius>` now read `${wheel_separation}` and `${wheel_radius}` from `mio_core.xacro`.

### Verified

- `xacro` output is **semantically identical** before and after — same tree, same numbers, only the
  comment and `0.20` rendering as `0.2` differ. `check_urdf` parses the tree cleanly.
- **`H1.3` measured**, headless (`ros2 launch mio_sim sim.launch.py headless:=true`), driving
  `/cmd_vel` at 0.2 m/s for 5 s:

  | | |
  |---|---|
  | commanded | 1.00 m |
  | reported on `/odom` | **1.0002 m** |
  | error | +0.2 mm (100.0% of commanded) |

- Simulator on this machine is **gz-sim 10.5.0** (Jetty). `STATUS.md` still records 10.4.0.

---

## 2026-08-19 — slam_toolbox mapping pipeline and the saved home_arena map

*Recorded late: this session landed as `b624ea4` and was never written up, which broke this file's
own "one entry per working session" rule.*

### Added

- **`mio_nav/launch/mapping.launch.py`** — brings up `slam_toolbox` in async mapping mode against
  the simulated `/scan`.
- **`mio_nav/config/slam_toolbox.yaml`** — mapper parameters for the `home_arena` world.
- **`mio_nav/config/mapping.rviz`** — RViz profile showing the live occupancy grid while driving.
- **`mio_nav/maps/home_arena.pgm` / `.yaml`** — the saved 2D map. 5 cm resolution, origin
  `[-3.952, -2.949, 0]`. This is the artefact `H1.5` — the Gazebo SLAM deliverable — produces.

---

## 2026-08-16 06:55 PKT — Phase 1: URDF / Xacro Robot Model & Gazebo Jetty Simulation Environment

### Summary Description

Implemented the complete kinematic robot model and Gazebo Jetty (`gz-sim` 10) simulation environment across `mio_description` and `mio_sim`. This delivers the foundational differential-drive mobile base required for simulation-driven SLAM mapping, odometry tracking, and autonomous Nav2 path planning.

The URDF was designed modularly using Xacro macros in `mio_description/urdf/`: `common_properties.xacro` (colors and box/cylinder/sphere inertia macros), `mio_core.xacro` (240mm diameter cylindrical chassis, 66mm drive wheels on a 200mm track, and dual low-friction front/rear casters), `sensors/lidar.xacro` (2D LiDAR at `laser_frame` with 360 rays, 12m range, 10Hz), `sensors/imu.xacro` (`imu_frame` with 50Hz sensor plugin), and `mio_gazebo.xacro` (Gazebo Jetty `DiffDrive` and `JointStatePublisher` system plugins with odometry and transform publishing).

In `mio_sim`, built the multi-room simulation world `worlds/home_arena.sdf` ($8\text{m} \times 6\text{m}$ walled environment with living room, kitchen, bedroom, doorways, and furniture obstacles). Configured `config/ros_gz_bridge.yaml` to establish bidirectional communication between ROS 2 DDS and Gazebo Transport for `/clock`, `/cmd_vel`, `/odom`, `/tf`, `/scan`, `/imu`, and `/joint_states`. Created master simulation launch files (`sim.launch.py` and `sim_rviz.launch.py`) along with pre-configured RViz display profiles (`sim.rviz`).

### Added

- **`mio_description`:**
  - `urdf/common_properties.xacro`: Materials and mathematical inertia macros.
  - `urdf/mio_core.xacro`: Differential drive base footprint, chassis, drive wheels, and casters.
  - `urdf/sensors/lidar.xacro`: 2D LiDAR mount and GPU LiDAR Gazebo plugin.
  - `urdf/sensors/imu.xacro`: 6-DOF IMU sensor link and Gazebo plugin.
  - `urdf/mio_gazebo.xacro`: Gazebo Jetty DiffDrive system plugin and friction tags.
  - `urdf/mio.urdf.xacro`: Master assembled Xacro robot model.
  - `launch/rsp.launch.py`: Robot State Publisher node.
  - `launch/view_robot.launch.py`: Joint State Publisher GUI + RViz2 visualizer.
  - `config/view_robot.rviz`: RViz configuration for robot inspection.
- **`mio_sim`:**
  - `worlds/home_arena.sdf`: Multi-room house simulation arena.
  - `config/ros_gz_bridge.yaml`: Bidirectional ROS 2 $\leftrightarrow$ Gazebo Jetty topic bridge.
  - `launch/sim.launch.py`: Master simulation launcher (Gazebo + RSP + Spawner + Bridge).
  - `launch/sim_rviz.launch.py`: Simulation + RViz2 inspector.
  - `config/sim.rviz`: Simulation RViz configuration displaying LaserScan, Odometry, and TF.

---

## 2026-08-16 06:10 PKT — Phase 1 Initialization: Architecture Alignment & Robotics Masterclass Documentation

### Summary Description

Initiated Phase 1 (Simulated Robot Base) following the completion and verification of the Nav2 / `slam_toolbox` source build on ROS 2 Lyrical. Analyzed all 9 internal `mio_*` packages (`mio_description`, `mio_sim`, `mio_bringup`, `mio_nav`, `mio_safety_supervisor`, `mio_gateway`, `mio_msgs`, `mio_docking`, `mio_perception`, `mio_voice`) to establish the simulation and kinematic pipeline.

Authored a comprehensive pedagogical reference manual in `TEACHER.md` breaking down the entire Heart subsystem for beginner-to-advanced developers. The guide covers ROS 2 Lyrical source compilation rationale, CMake interpreter pinning in `build.sh`, TF2 coordinate frames (`base_footprint` $\to$ `base_link` $\to$ `laser_frame`), differential drive kinematics, center-of-mass inertia tensors, Gazebo Jetty simulation bridges (`ros_gz_bridge`), the 2-tier safety hierarchy (MCU hardware cutoff + Rust 400ms deadman supervisor), and durable outbox reconciliation on Wi-Fi recovery.

Configured `.gitignore` to keep local educational study notes isolated from Git commits, prepared `ANTIGRAVITY.md` safety invariants, and aligned the simulation roadmap to implement the URDF / Xacro differential drive model (`mio.urdf.xacro`) and Gazebo Jetty launch environments.

### Added

- **`TEACHER.md`:** Deep-dive robotics engineering masterclass document explaining robot kinematics, TF2 tree, Gazebo Jetty simulation, and safety watchdogs.
- Updated `.gitignore` to prevent tracking local study guides.

---

## 2026-08-13

**Phase 0.1 complete.** Nav2 and slam_toolbox build from source against ROS 2 Lyrical, and the
working commits are pinned. The task's one-week time-box was not needed.

### Added

- **`nav2-lyrical.repos`** — the deliverable. Pins `navigation2` at `1639b9f4` and `slam_toolbox`
  at `6953058`, both from their maintained `lyrical` branches, in vcstool format. Restore a machine
  with `vcs import src < nav2-lyrical.repos`.

### Verified

- `./build.sh --symlink-install --parallel-workers 4 --packages-up-to nav2_bringup slam_toolbox`
  → **46 packages, 17 min 43 s, exit 0, zero failures.** The 37 packages with stderr are CMake
  `PYTHON_EXECUTABLE was not used` warnings and upstream deprecation notices.
- Exit check passes: `ros2 pkg list` returns both `nav2_bringup` and `slam_toolbox`. 36 `nav2_*`
  packages installed alongside the 8 `mio_*`.
- `--parallel-workers 4` is safe at ~10 GB available RAM; peak usage left ~5 GB headroom. It is a
  memory cap, not a preference — drop to 2 below ~5 GB available.

### Found wrong

- **`ros-lyrical-ompl` was never a blocker.** The 2026-08-11 handoff stopped on it waiting for a
  sudo password. Only `nav2_route` and `nav2_smac_planner` need OMPL; system `libompl-dev` 1.6.0 has
  been installed since 2026-07-20 and ships `omplConfig.cmake`, so `find_package(ompl)` resolves
  without the ROS-keyed package. Both compiled with no sudo involved. `rosdep` asks for the ROS
  package; CMake does not care.

### Changed

- `HEART_DECISIONS.md` — decision 32 written, recording all four plan-vs-reality findings, the
  Release and `--parallel-workers` rationale, and the OMPL correction.
- `HEART_TASKS.md` 0.1 — dead `ros-planning` URL and the "no `lyrical` branch exists" instruction
  replaced with the correct clones; `colcon build` replaced with `./build.sh`.
- `.claude/skills/nav2-source-build/SKILL.md` — the same two stale facts corrected, the
  `--cmake-args` trap documented, API-drift downgraded as a likely failure class.
- `HANDOFF.md` rewritten for the post-0.1 state. Both it and this file were sitting under stray
  `.tmp.84611.*` filenames from an interrupted write; renamed.
