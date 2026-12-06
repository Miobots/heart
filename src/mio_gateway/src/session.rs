//! What the gateway says to the Brain and what it makes of the answers, with no socket and no ROS
//! in sight. `main.rs` owns the socket and the robot and feeds this.
//!
//! ENVELOPE.md is the contract and the Brain's code is what it actually does; where they differ
//! the difference is noted at the line that follows the Brain. Where this file and a conformance
//! vector disagree, the vector is the bug report.

use crate::{decode, known_topic, queues_in_outbox, whole};
use serde_json::{json, Map, Value};
use std::collections::{HashMap, HashSet, VecDeque};
use std::time::Duration;

pub const PROTOCOL_VERSION: u64 = 1;
/// Both directions, every 5 s (ENVELOPE §8). The Brain drops a Heart it has not had a valid
/// heartbeat from for 15 s.
pub const HEARTBEAT_EVERY: Duration = Duration::from_secs(5);
/// Three missed heartbeats and the link is treated as dead.
pub const DEAD_AFTER: Duration = Duration::from_secs(15);
/// The capability manifest is re-published on a timer, and at once when it changes.
pub const MANIFEST_EVERY: Duration = Duration::from_secs(10);
/// How long an executed command key is remembered, so a retry replays its answer (ENVELOPE §4).
pub const IDEM_WINDOW: Duration = Duration::from_secs(600);
/// How long Nav2 has to say yes or no to a goal. The Brain stops waiting for the ACK after 5 s;
/// past that the goal is given up on, so it cannot hold the one slot for ever.
pub const ANSWER_WITHIN: Duration = Duration::from_secs(5);
/// Only coarse, infrequent messages cross (ENVELOPE §1): Nav2 reports progress at ~50 Hz, the
/// Brain hears it once a second.
pub const FEEDBACK_EVERY: Duration = Duration::from_secs(1);
/// A reminder whose moment passed while the robot was off is still announced within this long of
/// it, and not after: "take your medicine" two hours late is worse than not at all.
/// ponytail: a missed occurrence is only logged, not reported; it needs a topic to say so.
pub const LATE_GRACE_MS: u64 = 15 * 60 * 1000;
/// What has fired is remembered this long, so a window sent again never announces it twice.
pub const FIRED_KEEP_MS: u64 = 4 * 24 * 60 * 60 * 1000;
/// Events waiting for the Brain to confirm them (H3.2). At the cap the oldest is dropped, loudly.
/// ponytail: a count, not bytes. Events are a few hundred bytes, so 10 000 is a few MB of card and
/// days of a robot with no link; pictures get their own byte cap at H7.2 (HEART_DECISIONS 46).
pub const OUTBOX_MAX: usize = 10_000;
/// The battery crosses at most this often, and at once when charging starts or stops: telemetry
/// describes now, and the app needs no more than that.
pub const BATTERY_EVERY: Duration = Duration::from_secs(5);
/// A dock that failed is reported with mio_power's reason, which arrives on /diagnostics just
/// after the state turns `failed`. Past this, it is reported without one.
pub const FAILURE_REASON_WITHIN: Duration = Duration::from_secs(3);
/// The longest wait between two tries of one picture's upload. The wait doubles from a second.
pub const UPLOAD_BACKOFF_MAX: Duration = Duration::from_secs(60);
/// A Brain that answers `404` to this many tries of a confirmed capture never had it.
pub const UPLOAD_404_GIVE_UP: u32 = 10;
/// Pictures going up at once. After an outage the backlog drains this many at a time, oldest first,
/// so the bulk channel never starves the link of the Wi-Fi it shares.
pub const UPLOADS_IN_FLIGHT: usize = 2;

/// The two clocks every envelope carries (ENVELOPE §7), read by the caller so this stays testable.
#[derive(Clone, Copy, Debug)]
pub struct Now {
    /// Monotonic: for durations and timeouts, immune to clock adjustments.
    pub mono: Duration,
    /// Wall clock, milliseconds since the epoch: for human time, and for `expires_at`.
    pub wall_ms: u64,
}

/// A place and a heading in the map frame: metres, metres, radians.
pub type Pose = (f64, f64, f64);

/// What the gateway asks the robot to do. The only two things in v1.
#[derive(Clone, Debug, PartialEq)]
pub enum Robot {
    Goto {
        corr_id: String,
        pose: Pose,
    },
    Cancel {
        corr_id: String,
    },
    /// Say this aloud: a reminder whose moment has come.
    Say {
        text: String,
    },
    /// Dock now (mio_power's `/mio/dock`, with its failure ladder).
    Dock {
        corr_id: String,
    },
    /// Leave the dock (`/mio/undock`).
    Undock {
        corr_id: String,
    },
    /// Walk this route of named places, replacing any patrol running (mio_patrol).
    Patrol {
        corr_id: String,
        route: Vec<String>,
    },
    StopPatrol,
    /// Hand the camera stream a ticket the Brain granted (`view.grant`, SIM.H7). The answer comes
    /// back as `view_granted` on the same `corr_id`. The ticket goes nowhere else, and is never logged.
    GrantView {
        corr_id: String,
        ticket: String,
        app_id: String,
        expires_at: u64,
    },
}

/// What a step produces.
#[derive(Clone, Debug, PartialEq)]
pub enum Out {
    /// An envelope to put on the wire.
    Send(Value),
    /// Something for the robot to do.
    Robot(Robot),
    /// Give up on this connection, and why. The caller closes and dials again.
    Close(String),
    /// An event to put on disk. It comes before the `Send` of the same event: the outbox holds it
    /// before it is ever on the wire (H3.2).
    Store(Value),
    /// Events to delete from disk. `confirmed` is false when a full outbox dropped its oldest —
    /// that loses history, and is said loudly.
    Forget {
        msg_ids: Vec<String>,
        confirmed: bool,
    },
    /// The robot's schedule changed: write it to disk, so a restart neither forgets a reminder nor
    /// announces one twice. Its shape is what `restore_schedule` reads.
    Schedule(Value),
    /// PUT this capture's picture to the Brain (B0.7). Its announcement has been confirmed. The
    /// answer comes back through `uploaded`.
    Upload(String),
    /// Delete this capture's picture from disk: the Brain has it, or will never take it.
    DropPicture(String),
}

/// One moment of one reminder, as the Brain sent it in `sched.window`.
#[derive(Clone, Debug, PartialEq)]
struct Occurrence {
    id: String,
    text: String,
    due_ms: u64,
}

/// The occurrences of a `sched.window`, or `None` if any of them is malformed.
fn occurrences(payload: &Value) -> Option<Vec<Occurrence>> {
    payload["occurrences"]
        .as_array()?
        .iter()
        .map(|o| {
            Some(Occurrence {
                id: o["occurrence_id"]
                    .as_str()
                    .filter(|s| !s.is_empty())?
                    .to_owned(),
                text: o["text"].as_str()?.to_owned(),
                due_ms: o["due_time_ms"]
                    .as_f64()
                    .filter(|n| n.is_finite() && *n >= 0.0)? as u64,
            })
        })
        .collect()
}

/// How a navigation goal ended, as the robot reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ended {
    Succeeded,
    Cancelled,
    Aborted,
}

struct Goal {
    corr_id: String, // of the nav.goto: feedback and the result travel on it
    key: String,     // the idem_key of that nav.goto
    goal_id: String, // the Brain's name for it: a cancel names the goal by this
    answered: bool,  // Nav2 has taken it
    started: Duration,
    feedback_at: Option<Duration>,
}

/// A docking run: one the Brain asked for, or one the robot started on its own at low battery.
struct DockRun {
    corr_id: String,
    key: Option<String>, // the command's idem_key until the robot answers it; never for its own
    action: &'static str,
    trigger: &'static str,
    started: Duration,
    attempt: u32,
    phase: Option<&'static str>,
    told: Option<(&'static str, u32)>, // the last feedback sent
    under_way: bool,                   // mio_power has said it is running
    failed_at: Option<Duration>,       // `failed` seen; the reason is on its way
}

impl DockRun {
    fn new(
        corr_id: String,
        key: Option<String>,
        action: &'static str,
        trigger: &'static str,
        now: Now,
    ) -> Self {
        Self {
            corr_id,
            key,
            action,
            trigger,
            started: now.mono,
            attempt: 0,
            phase: None,
            told: None,
            under_way: false,
            failed_at: None,
        }
    }

    fn command(&self) -> &'static str {
        if self.action == "dock" {
            "dock.start"
        } else {
            "dock.undock"
        }
    }
}

/// A patrol the Brain asked for. mio_patrol walks `laps` copies of the route as one list.
struct PatrolRun {
    patrol_id: String,
    corr_id: String,
    key: Option<String>,
    started: Duration,
    per_lap: usize,
    done: usize, // waypoints behind the robot, reached or missed
    reached: usize,
    missed: usize,
    under_way: bool, // mio_patrol has said it is running this one
}

/// What mio_power's give-up reason means, as `dock.result` names it.
fn dock_failure(why: &str) -> &'static str {
    // Nav2's DockRobot error codes: 901/902 no such dock, 903 could not reach the staging pose,
    // 904 dock not detected, 905 could not control the approach, 906 no charge.
    if ["901", "902", "904"].iter().any(|code| why.contains(code)) {
        "DOCK_NOT_FOUND"
    } else if why.contains("906") {
        "NO_CHARGE_CURRENT"
    } else if why.contains("903") || why.contains("905") || why.contains("back off") {
        "DOCK_BLOCKED"
    } else {
        "DOCK_FAILED"
    }
}

/// mio_power's or mio_patrol's answer to a Trigger, as a refusal reason.
fn robot_refusal(message: &str) -> &'static str {
    match message {
        m if m.starts_with("busy") => "dock_busy",
        m if m.starts_with("the safety supervisor") => "active_fault",
        "not docked" => "not_docked",
        "no dock in this world" => "no_dock",
        "already patrolling" => "patrol_active",
        "docking first" => "docking",
        m if m.starts_with("on the dock") => "docked",
        m if m.starts_with("battery critical") => "battery_critical",
        "navigation not ready" => "navigation_unavailable",
        m if m.starts_with("navigation_unavailable") => "navigation_unavailable",
        m if m.starts_with("no place called") => "unknown_region",
        m if m.contains("not ready") => "unavailable",
        _ => "refused",
    }
}

enum Seen {
    /// Handed to the robot; its answer has not come back yet.
    Pending,
    /// Answered: the payload of the ACK, to be replayed on a retry.
    Answered(Value),
}

/// A place name as it is looked up: the Brain's model writes "Living Room", "living_room" and
/// "living-room" for the same room.
pub fn place(name: &str) -> String {
    name.trim().to_lowercase().replace(['_', '-'], " ")
}

/// The `msg_id` of an envelope this side built: an event's name in the outbox and in a receipt.
fn msg_id(envelope: &Value) -> String {
    envelope["msg_id"].as_str().unwrap_or_default().to_owned()
}

/// The payload of an ACK that says no. A refusal is an answer, not an error (ENVELOPE §3).
fn refusal(reason: &str) -> Value {
    json!({ "accepted": false, "reason": reason, "exec_status": "rejected" })
}

pub struct Session {
    device_id: String,
    token: String,
    /// Where a named place is. The Brain usually sends a name and no coordinates.
    regions: HashMap<String, Pose>,
    /// A place as looked up -> as the regions file spells it, which is what mio_patrol takes.
    names: HashMap<String, String>,

    // This connection.
    seq: u32,
    hello: String, // the corr_id of our sys.hello
    welcomed: bool,
    heard_at: Duration,
    heartbeat_at: Duration,
    manifest_at: Duration,
    manifest: Value, // the last one sent on this connection

    // The robot, across connections.
    goal: Option<Goal>,
    fault: Option<String>, // a fault standing on the robot (`TIP_OVER`, ...)
    nav_ready: bool,       // Nav2 is there to take a goal
    voice_ready: bool,     // a speaker is listening on /mio/say
    view_ready: bool,      // the camera stream is up to take a ticket
    view_host: String,     // the robot's LAN address, as the app will dial it
    view_host_set: String, // `view_host` as configured, which wins over the link's own address
    views: HashMap<String, (String, Duration)>, // view.grant corr_id -> (its key, when asked)
    pose: Option<Pose>,    // the last place the robot reported being
    seen: HashMap<String, (Seen, Duration)>,
    outbox: VecDeque<Value>, // events the Brain has not confirmed, oldest first
    schedule: Vec<Occurrence>, // the last sched.window: it replaces, it never merges
    fired: HashMap<String, u64>, // occurrence id -> when it was due, for FIRED_KEEP_MS
    docking_ready: bool,     // mio_power is there to dock
    patrol_ready: bool,      // mio_patrol is there to walk a route
    dock_state: String,      // mio_power's last /mio/dock/state
    battery_low: bool,       // mio_power says BATTERY_LOW (or worse)
    battery_critical: bool,  // mio_power says BATTERY_CRITICAL: it holds every goal
    charging: bool,
    battery_sent: Option<(Duration, bool)>, // when state.battery last crossed, charging then
    dock: Option<DockRun>,
    patrol: Option<PatrolRun>,
    uploads: HashMap<String, Upload>, // capture id -> its upload's state, while its picture waits
}

/// One picture waiting to go up.
#[derive(Clone, Copy, Debug, Default)]
struct Upload {
    in_flight: bool,
    /// Every failed try, for the backoff.
    tries: u32,
    /// Only the `404`s: an outage is not the Brain forgetting the capture.
    not_found: u32,
    next_at: Duration,
}

impl Session {
    pub fn new(device_id: &str, token: &str, regions: HashMap<String, Pose>) -> Self {
        Self {
            device_id: device_id.into(),
            token: token.into(),
            names: regions
                .keys()
                .map(|name| (place(name), name.clone()))
                .collect(),
            regions: regions
                .into_iter()
                .map(|(name, pose)| (place(&name), pose))
                .collect(),
            seq: 0,
            hello: String::new(),
            welcomed: false,
            heard_at: Duration::ZERO,
            heartbeat_at: Duration::ZERO,
            manifest_at: Duration::ZERO,
            manifest: Value::Null,
            goal: None,
            fault: None,
            nav_ready: false,
            voice_ready: false,
            view_ready: false,
            view_host: String::new(),
            view_host_set: String::new(),
            views: HashMap::new(),
            pose: None,
            seen: HashMap::new(),
            outbox: VecDeque::new(),
            schedule: Vec::new(),
            fired: HashMap::new(),
            docking_ready: false,
            patrol_ready: false,
            dock_state: String::new(),
            battery_low: false,
            battery_critical: false,
            charging: false,
            battery_sent: None,
            dock: None,
            patrol: None,
            uploads: HashMap::new(),
        }
    }

    /// The schedule a previous run wrote (`Out::Schedule`). Anything unreadable is skipped: the
    /// Brain sends a fresh window on the next welcome.
    pub fn restore_schedule(&mut self, saved: &Value) {
        self.schedule = occurrences(saved).unwrap_or_default();
        self.fired = saved["fired"]
            .as_object()
            .map(|fired| {
                fired
                    .iter()
                    .filter_map(|(id, due)| Some((id.clone(), due.as_u64()?)))
                    .collect()
            })
            .unwrap_or_default();
    }

    fn schedule_state(&self) -> Out {
        let occurrences: Vec<Value> = self
            .schedule
            .iter()
            .map(|o| json!({ "occurrence_id": o.id, "text": o.text, "due_time_ms": o.due_ms }))
            .collect();
        Out::Schedule(json!({ "occurrences": occurrences, "fired": self.fired }))
    }

    /// Call about once a second, connected or not: the robot's own clock announces what is due,
    /// whether or not anyone is listening (UC-9). Each announcement is a `sched.fired` event,
    /// stamped now and kept on disk until the Brain confirms it.
    /// A moment leaves the schedule once handled — said, skipped as late, or already in `fired` —
    /// so forgetting it from `fired` after FIRED_KEEP_MS can never bring it round again.
    pub fn clock(&mut self, now: Now) -> Vec<Out> {
        let (due, later): (Vec<Occurrence>, Vec<Occurrence>) = std::mem::take(&mut self.schedule)
            .into_iter()
            .partition(|o| o.due_ms <= now.wall_ms);
        self.schedule = later;
        if due.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::new();
        for o in due {
            if self.fired.insert(o.id.clone(), o.due_ms).is_some() {
                continue; // a window sent again: announced already
            }
            if now.wall_ms - o.due_ms > LATE_GRACE_MS {
                continue;
            }
            out.push(Out::Robot(Robot::Say {
                text: o.text.clone(),
            }));
            out.extend(self.event("sched.fired", None, json!({ "occurrence_id": o.id }), now));
        }
        self.fired
            .retain(|_, due| now.wall_ms.saturating_sub(*due) < FIRED_KEEP_MS);
        out.push(self.schedule_state());
        out
    }

    /// A socket has just opened: the `sys.hello` to send first. `seq` starts again with every
    /// connection; what is known about the robot does not.
    pub fn connect(&mut self, now: Now) -> Value {
        (self.seq, self.welcomed, self.manifest) = (0, false, Value::Null);
        (self.heard_at, self.heartbeat_at) = (now.mono, now.mono);
        let payload = json!({
            "device_id": self.device_id,
            "token": self.token,
            "protocol_version": PROTOCOL_VERSION,
            "role": "heart",
            "client_wall_ms": now.wall_ms,
            "capabilities": [
                "nav.goto", "nav.cancel", "sched.window", "view.grant", "dock.start", "dock.undock",
                "patrol.start", "patrol.stop",
            ],
        });
        let mut hello = self.envelope("CMD", "sys.hello", None, payload, now);
        self.hello = hello["corr_id"].as_str().unwrap_or_default().into();
        hello["idem_key"] = json!(format!("hello-{}", self.hello));
        hello
    }

    /// Events a previous run stored and the Brain never confirmed, oldest first. They go out after
    /// the next welcome, like everything else still waiting.
    pub fn restore(&mut self, events: Vec<Value>) {
        self.outbox.extend(events);
    }

    /// The socket is gone. Until the next welcome, events wait in the outbox and everything else is
    /// dropped.
    pub fn disconnected(&mut self) {
        self.welcomed = false;
    }

    pub fn welcomed(&self) -> bool {
        self.welcomed
    }

    /// Builds an envelope (ENVELOPE §11). `corr_id` ties a reply to what it answers; a message
    /// that starts an interaction is its own correlation.
    fn envelope(
        &mut self,
        kind: &str,
        topic: &str,
        corr_id: Option<&str>,
        payload: Value,
        now: Now,
    ) -> Value {
        self.seq = self.seq.wrapping_add(1);
        let msg_id = ulid::Ulid::new().to_string();
        json!({
            "msg_id": msg_id,
            "corr_id": corr_id.unwrap_or(&msg_id),
            "t_mono_ns": now.mono.as_nanos().to_string(),
            "t_wall_ms": now.wall_ms,
            "kind": kind,
            "topic": topic,
            "seq": self.seq,
            "payload": payload,
        })
    }

    /// Something that describes now — an ACK, progress, a heartbeat. With no link it is worth
    /// nothing later, so it is dropped (ENVELOPE §5).
    fn say(
        &mut self,
        kind: &str,
        topic: &str,
        corr_id: Option<&str>,
        payload: Value,
        now: Now,
    ) -> Vec<Out> {
        if !self.welcomed {
            return Vec::new();
        }
        vec![Out::Send(self.envelope(kind, topic, corr_id, payload, now))]
    }

    /// An event. A fact (`queues_in_outbox`) is stored before it is sent, and stays stored until
    /// the Brain confirms it; until then it goes out again after every welcome, keeping its
    /// `msg_id` and both clocks, with a fresh `seq` (ENVELOPE §8). Anything else describes now, and
    /// is said now or not at all.
    fn event(&mut self, topic: &str, corr_id: Option<&str>, payload: Value, now: Now) -> Vec<Out> {
        if !queues_in_outbox("EVT", topic) {
            return self.say("EVT", topic, corr_id, payload, now);
        }
        let seq = self.seq;
        let envelope = self.envelope("EVT", topic, corr_id, payload, now);
        let mut out = Vec::new();
        if self.outbox.len() >= OUTBOX_MAX {
            if let Some(oldest) = self.outbox.pop_front() {
                let msg_ids = vec![msg_id(&oldest)];
                out.push(Out::Forget {
                    msg_ids,
                    confirmed: false,
                });
            }
        }
        self.outbox.push_back(envelope.clone());
        out.push(Out::Store(envelope.clone()));
        if self.welcomed {
            out.push(Out::Send(envelope));
        } else {
            // Not sent, so not numbered: a `seq` used up here would be a gap on the wire, and a
            // gap means a lost message to whoever is counting (ENVELOPE §6).
            self.seq = seq;
        }
        out
    }

    /// The Brain confirms it holds these events (`ACK sys.receipt`): only now do they leave the
    /// outbox. Never on send — a link can drop with a message still in flight.
    fn confirmed(&mut self, payload: &Value) -> Vec<Out> {
        let named: Vec<&str> = payload["msg_ids"]
            .as_array()
            .map(|ids| ids.iter().filter_map(Value::as_str).collect())
            .unwrap_or_default();
        let mut msg_ids = Vec::new();
        self.outbox.retain(|event| {
            let id = msg_id(event);
            let keep = !named.contains(&id.as_str());
            if !keep {
                msg_ids.push(id);
            }
            keep
        });
        if msg_ids.is_empty() {
            return Vec::new();
        }
        vec![Out::Forget {
            msg_ids,
            confirmed: true,
        }]
    }

    /// Sends an ACK and remembers it against the command's key, so a retry gets the same answer.
    fn answer(
        &mut self,
        key: &str,
        topic: &str,
        corr_id: &str,
        payload: Value,
        now: Now,
    ) -> Vec<Out> {
        self.seen
            .insert(key.into(), (Seen::Answered(payload.clone()), now.mono));
        self.say("ACK", topic, Some(corr_id), payload, now)
    }

    fn error(
        &mut self,
        reason: &str,
        field: Option<&str>,
        about: Option<&Value>,
        now: Now,
    ) -> Vec<Out> {
        let mut payload = Map::new();
        payload.insert("reason".into(), json!(reason));
        if let Some(field) = field {
            payload.insert("field".into(), json!(field));
        }
        if let Some(msg_id) = about.and_then(|m| m["msg_id"].as_str()) {
            payload.insert("msg_id".into(), json!(msg_id));
        }
        // Nothing here disconnects the peer (ENVELOPE §9): say what was wrong and carry on.
        self.say("ERR", "sys.error", None, Value::Object(payload), now)
    }

    /// One message off the wire.
    pub fn inbound(&mut self, raw: &[u8], now: Now) -> Vec<Out> {
        self.heard_at = now.mono;
        let message = match decode(raw) {
            Ok(message) => message,
            // Expired by the sender's own two clocks. That is a refusal, not a bad message.
            Err(e) if e.reason == "expired" => {
                let message: Value = serde_json::from_slice(raw).unwrap_or_default();
                let field = |name: &str| message[name].as_str().unwrap_or_default().to_owned();
                let (topic, corr_id, key) = (field("topic"), field("corr_id"), field("idem_key"));
                return self.answer(&key, &topic, &corr_id, refusal("expired"), now);
            }
            Err(e) => return self.error(e.reason, e.field, None, now),
        };
        let text = |name: &str| message[name].as_str().unwrap_or_default().to_owned();
        let (kind, topic, corr_id) = (text("kind"), text("topic"), text("corr_id"));
        let payload = &message["payload"];

        if !self.welcomed {
            // Until the Brain has let us in, the only message that means anything is its answer.
            if kind != "ACK" || topic != "sys.welcome" || corr_id != self.hello {
                return Vec::new();
            }
            if payload["accepted"] != json!(true) {
                let reason = payload["reason"].as_str().unwrap_or("no reason given");
                return vec![Out::Close(format!("the Brain refused sys.hello: {reason}"))];
            }
            self.welcomed = true;
            // First what the robot can do now, then every event the Brain has not confirmed — what
            // happened while nobody was listening, and anything whose receipt was lost with the
            // last link. They stay in the outbox until confirmed.
            let mut out = self.publish_manifest(now);
            let waiting: Vec<Value> = self.outbox.iter().cloned().collect();
            for mut event in waiting {
                self.seq = self.seq.wrapping_add(1);
                event["seq"] = json!(self.seq);
                out.push(Out::Send(event));
            }
            return out;
        }

        if !known_topic(&topic) {
            return self.error("unknown_topic", Some("topic"), Some(&message), now);
        }
        if kind == "ACK" && topic == "sys.receipt" {
            return self.confirmed(payload);
        }
        if kind != "CMD" {
            // Heartbeats: being heard from is all they are for.
            return Vec::new();
        }

        // A command. Never execute the same key twice: a retry gets the original answer (§4).
        let key = text("idem_key");
        self.seen
            .retain(|_, (_, at)| now.mono.saturating_sub(*at) < IDEM_WINDOW);
        match self.seen.get(&key) {
            Some((Seen::Answered(answer), _)) => {
                let answer = answer.clone();
                return self.say("ACK", &topic, Some(&corr_id), answer, now);
            }
            Some((Seen::Pending, _)) => return Vec::new(),
            None => {}
        }
        // Expired by this side's clock: `decode` can only compare the sender's two with each other.
        if message["expires_at"]
            .as_f64()
            .is_some_and(|at| at <= now.wall_ms as f64)
        {
            return self.answer(&key, &topic, &corr_id, refusal("expired"), now);
        }

        let goal_id = payload["goal_id"].as_str().filter(|id| !id.is_empty());
        let answer = match (topic.as_str(), goal_id) {
            ("nav.goto", Some(goal_id)) => match self.goto(payload) {
                Err(answer) => answer,
                Ok(pose) => {
                    self.goal = Some(Goal {
                        corr_id: corr_id.clone(),
                        key: key.clone(),
                        goal_id: goal_id.into(),
                        answered: false,
                        started: now.mono,
                        feedback_at: None,
                    });
                    self.seen.insert(key, (Seen::Pending, now.mono));
                    // No ACK yet: it says what Nav2 said, and Nav2 has not been asked.
                    return vec![Out::Robot(Robot::Goto { corr_id, pose })];
                }
            },
            // The Brain cancels on a corr_id of its own and names the goal in the payload, so
            // that — not ENVELOPE §3's shared corr_id — is what a cancel is matched by.
            ("nav.cancel", Some(goal_id)) => {
                match self.goal.as_ref().filter(|g| g.goal_id == goal_id) {
                    None => refusal("goal_not_found"),
                    Some(goal) => {
                        let cancel = Out::Robot(Robot::Cancel {
                            corr_id: goal.corr_id.clone(),
                        });
                        let done = json!({ "accepted": true, "exec_status": "completed" });
                        let mut out = self.answer(&key, &topic, &corr_id, done, now);
                        out.push(cancel);
                        return out;
                    }
                }
            }
            ("nav.goto" | "nav.cancel", None) => refusal("invalid_navigation_payload"),
            // The next 72 h, replacing what was held (ENVELOPE §5). Accepted only whole.
            ("sched.window", _) => match occurrences(payload) {
                None => refusal("invalid_schedule_payload"),
                Some(window) => {
                    self.schedule = window;
                    let done = json!({ "accepted": true, "exec_status": "completed" });
                    let mut out = self.answer(&key, &topic, &corr_id, done, now);
                    out.push(self.schedule_state());
                    return out;
                }
            },
            // Said by the robot's own speaker, if one is listening; otherwise refused at once — an
            // ACK that says no, since an error would leave the Brain waiting out its timeout.
            ("voice.speak", _) => match payload["text"].as_str().map(str::trim) {
                None | Some("") => refusal("invalid_speak_payload"),
                Some(text) if self.voice_ready => {
                    let say = Out::Robot(Robot::Say { text: text.into() });
                    let done = json!({ "accepted": true, "exec_status": "completed" });
                    let mut out = self.answer(&key, &topic, &corr_id, done, now);
                    out.push(say);
                    return out;
                }
                _ => refusal("local_voice_unavailable"),
            },
            ("dock.start" | "dock.undock", _) => match self.dock_refusal(&topic) {
                Some(answer) => answer,
                None => {
                    let action = if topic == "dock.start" {
                        "dock"
                    } else {
                        "undock"
                    };
                    let run =
                        DockRun::new(corr_id.clone(), Some(key.clone()), action, "command", now);
                    self.dock = Some(run);
                    self.seen.insert(key, (Seen::Pending, now.mono));
                    // No ACK yet: it says what mio_power said, and it has not been asked.
                    let robot = if action == "dock" {
                        Robot::Dock { corr_id }
                    } else {
                        Robot::Undock { corr_id }
                    };
                    return vec![Out::Robot(robot)];
                }
            },
            ("patrol.start", _) => match self.patrol_route(payload) {
                Err(answer) => answer,
                Ok((route, per_lap)) => {
                    // A second start replaces the running patrol (protocol #29): that one ends here.
                    let mut out = self.end_patrol(false, Some("replaced"), now);
                    self.patrol = Some(PatrolRun {
                        patrol_id: payload["patrol_id"].as_str().unwrap_or_default().into(),
                        corr_id: corr_id.clone(),
                        key: Some(key.clone()),
                        started: now.mono,
                        per_lap,
                        done: 0,
                        reached: 0,
                        missed: 0,
                        under_way: false,
                    });
                    self.seen.insert(key, (Seen::Pending, now.mono));
                    out.push(Out::Robot(Robot::Patrol { corr_id, route }));
                    return out;
                }
            },
            ("patrol.stop", _) => {
                let id = payload["patrol_id"].as_str();
                if self
                    .patrol
                    .as_ref()
                    .is_some_and(|p| Some(p.patrol_id.as_str()) == id)
                {
                    // Ends with a patrol.result, `stopped`, when mio_patrol says it has.
                    let done = json!({ "accepted": true, "exec_status": "completed" });
                    let mut out = self.answer(&key, &topic, &corr_id, done, now);
                    out.push(Out::Robot(Robot::StopPatrol));
                    return out;
                }
                refusal("patrol_not_found")
            }
            // The live view (SIM.H7): the ticket goes to the stream, and the ACK waits for the
            // stream to have taken it. The shape was checked by `decode`; what is left is time.
            ("view.grant", _) => match payload["expires_at"].as_f64() {
                Some(at) if at <= now.wall_ms as f64 => refusal("ticket_expired"),
                _ if !self.view_ready => refusal("camera_unavailable"),
                _ if self.view_host.is_empty() => refusal("no_lan_address"),
                expires_at => {
                    self.views.insert(corr_id.clone(), (key.clone(), now.mono));
                    self.seen.insert(key, (Seen::Pending, now.mono));
                    let field = |name: &str| payload[name].as_str().unwrap_or_default().to_owned();
                    return vec![Out::Robot(Robot::GrantView {
                        corr_id,
                        ticket: field("ticket"),
                        app_id: field("app_id"),
                        expires_at: expires_at.unwrap_or_default() as u64,
                    })];
                }
            },
            _ => refusal("unsupported"),
        };
        self.answer(&key, &topic, &corr_id, answer, now)
    }

    /// Why a dock or undock cannot start now, if it cannot. mio_power checks again, and its
    /// answer is the one that counts; these are the reasons the gateway already knows.
    fn dock_refusal(&self, topic: &str) -> Option<Value> {
        if let Some(code) = &self.fault {
            let mut answer = refusal("active_fault");
            answer["details"] = json!({ "code": code });
            return Some(answer);
        }
        if self.battery_critical {
            return Some(refusal("battery_critical"));
        }
        let busy = matches!(
            self.dock_state.as_str(),
            "docking" | "backing_off" | "undocking"
        );
        match (topic, self.dock_state.as_str()) {
            _ if !self.docking_ready => Some(refusal("docking_unavailable")),
            _ if busy || self.dock.is_some() => Some(refusal("dock_busy")),
            ("dock.start", "docked") => Some(refusal("already_docked")),
            ("dock.undock", state) if state != "docked" && !self.charging => {
                Some(refusal("not_docked"))
            }
            _ => None,
        }
    }

    /// The route a `patrol.start` asks for, as mio_patrol's list of place names with the laps
    /// laid end to end, and how many places make a lap; or the refusal it gets instead.
    fn patrol_route(&self, payload: &Value) -> Result<(Vec<String>, usize), Value> {
        let mut route = Vec::new();
        for waypoint in payload["waypoints"].as_array().into_iter().flatten() {
            // ponytail: named places only; mio_patrol walks names. A pose needs a route of poses there.
            let Some(region) = waypoint["region"].as_str() else {
                return Err(refusal("pose_waypoints_unsupported"));
            };
            match self.names.get(&place(region)) {
                Some(name) => route.push(name.clone()),
                None => {
                    let mut answer = refusal("unknown_region");
                    answer["details"] = json!({ "region": region });
                    return Err(answer);
                }
            }
        }
        let laps = crate::whole(payload.get("laps")).unwrap_or(1).max(1) as usize;
        let why = if let Some(code) = &self.fault {
            let mut answer = refusal("active_fault");
            answer["details"] = json!({ "code": code });
            return Err(answer);
        } else if route.is_empty() {
            "invalid_patrol_payload"
        } else if !self.patrol_ready {
            "patrol_unavailable"
        } else if !self.nav_ready {
            "navigation_unavailable"
        } else if self.battery_critical {
            "battery_critical"
        } else if let Some(why) = self.on_the_dock() {
            why
        } else if self.battery_low {
            "low_battery"
        } else if self.goal.is_some() {
            "navigation_goal_active"
        } else {
            let per_lap = route.len();
            return Ok((
                route.iter().cycle().take(per_lap * laps).cloned().collect(),
                per_lap,
            ));
        };
        Err(refusal(why))
    }

    /// Why nothing else may drive now: a dock run has the wheels (`docking`), or the robot is on
    /// its contacts (`docked`). Two goals at once would interleave on /cmd_vel; leaving the dock is
    /// `dock.undock`'s, which backs off the contacts the way a goal would not.
    fn on_the_dock(&self) -> Option<&'static str> {
        let running = matches!(
            self.dock_state.as_str(),
            "docking" | "backing_off" | "undocking"
        );
        if self.dock.is_some() || running {
            Some("docking")
        } else if self.dock_state == "docked" || self.charging {
            Some("docked")
        } else {
            None
        }
    }

    /// Where a `nav.goto` wants the robot, or the refusal it gets instead.
    fn goto(&self, payload: &Value) -> Result<Pose, Value> {
        let number = |name: &str| payload[name].as_f64().filter(|n| n.is_finite());
        let pose = match (number("x"), number("y"), payload["region"].as_str()) {
            (Some(x), Some(y), _) => (x, y, number("yaw").unwrap_or(0.0)),
            (_, _, Some(region)) => match self.regions.get(&place(region)) {
                Some(pose) => *pose,
                None => {
                    let mut answer = refusal("unknown_region");
                    answer["details"] = json!({ "region": region });
                    return Err(answer);
                }
            },
            _ => return Err(refusal("invalid_navigation_payload")),
        };
        if let Some(code) = &self.fault {
            let mut answer = refusal("active_fault");
            answer["details"] = json!({ "code": code });
            return Err(answer);
        }
        if !self.nav_ready {
            return Err(refusal("navigation_unavailable"));
        }
        if self.battery_critical {
            return Err(refusal("battery_critical"));
        }
        if let Some(why) = self.on_the_dock() {
            return Err(refusal(why));
        }
        if self.goal.is_some() {
            return Err(refusal("navigation_goal_active"));
        }
        if self.patrol.is_some() {
            return Err(refusal("patrol_active"));
        }
        Ok(pose)
    }

    /// Nav2 took the goal, or would not.
    pub fn goal_answered(&mut self, corr_id: &str, accepted: bool, now: Now) -> Vec<Out> {
        let Some(goal) = self.goal.as_mut().filter(|g| g.corr_id == corr_id) else {
            return Vec::new();
        };
        goal.answered = accepted;
        let key = goal.key.clone();
        let answer = if accepted {
            json!({ "accepted": true, "exec_status": "executing", "goal_id": goal.goal_id })
        } else {
            self.goal = None;
            refusal("navigation_rejected")
        };
        self.answer(&key, "nav.goto", corr_id, answer, now)
    }

    /// Progress from Nav2. Sent at most once a second.
    pub fn progress(
        &mut self,
        corr_id: &str,
        remaining_m: f64,
        remaining_s: f64,
        now: Now,
    ) -> Vec<Out> {
        let Some(goal) = self.goal.as_mut().filter(|g| g.corr_id == corr_id) else {
            return Vec::new();
        };
        // Nav2 reports 0 m to go until it has planned a path. Passed on, that reads as "arrived"
        // to whoever is watching, a second after the robot was asked to leave.
        if remaining_m <= 0.0 {
            return Vec::new();
        }
        if goal
            .feedback_at
            .is_some_and(|at| now.mono.saturating_sub(at) < FEEDBACK_EVERY)
        {
            return Vec::new();
        }
        goal.feedback_at = Some(now.mono);
        let payload = json!({
            "distance_remaining_m": remaining_m,
            "estimated_time_remaining_s": remaining_s,
        });
        self.event("nav.feedback", Some(corr_id), payload, now)
    }

    /// The goal is over, one way or another. Always said: the Brain takes no new goal while it
    /// believes one is running, so a result that goes missing wedges it.
    pub fn goal_ended(&mut self, corr_id: &str, ended: Ended, now: Now) -> Vec<Out> {
        let Some(goal) = self.goal.take_if(|g| g.corr_id == corr_id) else {
            return Vec::new();
        };
        // The Brain's check wants a pose with numbers in it; before the robot has ever said where
        // it is, that is the map's origin.
        let (x, y, yaw) = self.pose.unwrap_or_default();
        let mut payload = json!({
            "success": ended == Ended::Succeeded,
            "total_time_s": now.mono.saturating_sub(goal.started).as_secs_f64(),
            "final_pose": { "x": x, "y": y, "yaw": yaw },
        });
        // mio_power cancels whatever Nav2 was doing to go and charge (protocol #29: "low_battery").
        let for_battery = self.battery_low
            || self
                .dock
                .as_ref()
                .is_some_and(|d| d.trigger == "low_battery");
        match ended {
            Ended::Succeeded => {}
            Ended::Cancelled if for_battery => payload["reason"] = json!("low_battery"),
            Ended::Cancelled => payload["reason"] = json!("cancelled"),
            Ended::Aborted => payload["reason"] = json!("aborted"),
        }
        self.event("nav.result", Some(&goal.corr_id), payload, now)
    }

    /// Where the robot says it is.
    pub fn pose(&mut self, pose: Pose) {
        self.pose = Some(pose);
    }

    /// The robot's fault state changed (`None` = healthy). A new fault is reported upward.
    pub fn fault(&mut self, fault: Option<String>, now: Now) -> Vec<Out> {
        if self.fault == fault {
            return Vec::new();
        }
        self.fault = fault;
        let mut out = Vec::new();
        if let Some(code) = self.fault.clone() {
            let payload =
                json!({ "subsystem": "safety_supervisor", "code": code, "severity": "error" });
            out = self.event("diag.fault", None, payload, now);
        }
        out.extend(self.publish_manifest(now));
        out
    }

    /// A speaker started or stopped listening on /mio/say.
    pub fn voice_ready(&mut self, ready: bool, now: Now) -> Vec<Out> {
        self.voice_ready = ready;
        self.publish_manifest(now)
    }

    /// The stream took the ticket and serves on `port`, or refused it and says why.
    pub fn view_granted(
        &mut self,
        corr_id: &str,
        answer: Result<u16, String>,
        now: Now,
    ) -> Vec<Out> {
        let Some((key, _)) = self.views.remove(corr_id) else {
            return Vec::new();
        };
        let payload = match answer {
            Ok(port) => {
                // An IPv6 address goes in brackets in a URL.
                let host = if self.view_host.contains(':') {
                    format!("[{}]", self.view_host)
                } else {
                    self.view_host.clone()
                };
                let stream_url = format!("http://{host}:{port}/view");
                json!({ "accepted": true, "exec_status": "completed", "stream_url": stream_url })
            }
            Err(reason) => refusal(&reason),
        };
        self.answer(&key, "view.grant", corr_id, payload, now)
    }

    /// The address the app reaches the robot's stream on, when set (`view_host`): it then wins
    /// over whatever `link_from` sees.
    pub fn configure_view_host(&mut self, host: &str) {
        self.view_host_set = host.into();
        self.view_host = host.into();
    }

    /// A link to the Brain left from `local`. Unless configured, that is the address the app
    /// reaches the stream on — but not loopback (the Brain on the robot's own machine) or unknown,
    /// which no phone can dial: grants are then refused with `no_lan_address`. Says whether there
    /// is an address.
    pub fn link_from(&mut self, local: Option<std::net::IpAddr>) -> bool {
        self.view_host = match local {
            _ if !self.view_host_set.is_empty() => self.view_host_set.clone(),
            Some(ip) if !ip.is_loopback() && !ip.is_unspecified() => ip.to_string(),
            _ => String::new(),
        };
        !self.view_host.is_empty()
    }

    /// The camera stream came up, or went away.
    pub fn view_ready(&mut self, ready: bool, now: Now) -> Vec<Out> {
        self.view_ready = ready;
        self.publish_manifest(now)
    }

    /// bt_navigator became active (it takes goals), or stopped being.
    pub fn nav_ready(&mut self, ready: bool, now: Now) -> Vec<Out> {
        self.nav_ready = ready;
        self.publish_manifest(now)
    }

    /// mio_power (`/mio/dock`) is up and the docking server active, or one of them no longer is.
    pub fn docking_ready(&mut self, ready: bool, now: Now) -> Vec<Out> {
        self.docking_ready = ready;
        self.publish_manifest(now)
    }

    /// mio_patrol (`/mio/patrol/start`) came up, or went away.
    pub fn patrol_ready(&mut self, ready: bool, now: Now) -> Vec<Out> {
        self.patrol_ready = ready;
        self.publish_manifest(now)
    }

    /// `/battery_state`: percent 0–100. Crosses as `state.battery` telemetry, at most every
    /// BATTERY_EVERY and at once when charging starts or stops; never stored (ENVELOPE §5).
    pub fn battery(&mut self, percentage: f64, voltage: f64, charging: bool, now: Now) -> Vec<Out> {
        if !percentage.is_finite() {
            return Vec::new(); // BatteryState says "unknown" with NaN
        }
        self.charging = charging;
        let due = self.battery_sent.is_none_or(|(at, was)| {
            was != charging || now.mono.saturating_sub(at) >= BATTERY_EVERY
        });
        if !self.welcomed || !due {
            return Vec::new();
        }
        self.battery_sent = Some((now.mono, charging));
        let payload = json!({
            "percentage": (percentage.clamp(0.0, 100.0) * 10.0).round() / 10.0,
            "voltage": if voltage.is_finite() { voltage.max(0.0) } else { 0.0 },
            "is_charging": charging,
        });
        self.say("TELEM", "state.battery", None, payload, now)
    }

    /// mio_power answered `/mio/dock` or `/mio/undock`.
    pub fn dock_answered(&mut self, corr_id: &str, ok: bool, message: &str, now: Now) -> Vec<Out> {
        let Some(run) = self
            .dock
            .as_mut()
            .filter(|r| r.corr_id == corr_id && r.key.is_some())
        else {
            return Vec::new();
        };
        let (key, topic) = (run.key.take().unwrap_or_default(), run.command());
        if ok {
            let taken = json!({ "accepted": true, "exec_status": "executing" });
            let mut out = self.answer(&key, topic, corr_id, taken, now);
            out.extend(self.dock_feedback(now)); // held until the ACK, so it never comes first
            return out;
        }
        self.dock = None;
        let mut answer = refusal(robot_refusal(message));
        answer["details"] = json!({ "message": message });
        self.answer(&key, topic, corr_id, answer, now)
    }

    /// mio_power's `/mio/dock/state`: idle, docking, backing_off, docked, undocking or failed.
    pub fn dock_state(&mut self, state: &str, now: Now) -> Vec<Out> {
        let before = std::mem::replace(&mut self.dock_state, state.to_owned());
        if before == state {
            return Vec::new();
        }
        if self.dock.is_none() {
            // Not the Brain's: the robot docking on its own at low battery (UC-2), or a dock or
            // undock from the command line. mio_power does not say which, so it is `low_battery`
            // only while mio_power says BATTERY_LOW (always so under its dock threshold, which is
            // below its warning one). Right after a gateway restart that is not heard yet, and a
            // latched run reads `command`: a dock reported as asked for, never one invented.
            let fresh = ulid::Ulid::new().to_string();
            let trigger = if self.battery_low {
                "low_battery"
            } else {
                "command"
            };
            self.dock = Some(match state {
                "docking" => DockRun::new(fresh, None, "dock", trigger, now),
                "undocking" => DockRun::new(fresh, None, "undock", "command", now),
                _ => return Vec::new(),
            });
        }
        let Some(run) = self.dock.as_mut() else {
            return Vec::new();
        };
        match (state, run.action) {
            ("docking", _) if before == "backing_off" => run.phase = Some("approaching"),
            ("docking", _) => {
                run.phase = Some("navigating");
                run.attempt = run.attempt.max(1);
            }
            ("backing_off", _) => {
                run.attempt += 1;
                run.phase = Some("retrying");
            }
            ("undocking", _) => {
                run.attempt = 1;
                run.phase = Some("undocking");
            }
            ("docked", "dock") => return self.end_dock(true, None, now),
            ("idle", "undock") if run.under_way => return self.end_dock(true, None, now),
            ("idle", _) if run.under_way => return self.end_dock(false, Some("CANCELLED"), now),
            ("failed", "undock") if run.under_way => {
                return self.end_dock(false, Some("UNDOCK_FAILED"), now)
            }
            ("failed", _) if run.under_way => {
                run.failed_at = Some(now.mono);
                return Vec::new();
            }
            _ => return Vec::new(),
        }
        run.under_way = true;
        self.dock_feedback(now)
    }

    /// mio_power's status on /diagnostics: OK, BATTERY_LOW, or DOCK_FAILED with its reason.
    pub fn docking_diag(&mut self, message: &str, last_failure: &str, now: Now) -> Vec<Out> {
        if !matches!(message, "DOCK_FAILED" | "UNDOCK_FAILED") {
            // The robot's own thresholds, each reported once per crossing; the Brain raises
            // LOW_BATTERY from them. Under BATTERY_CRITICAL mio_power holds every goal.
            let (was_low, was_critical) = (self.battery_low, self.battery_critical);
            self.battery_critical = message == "BATTERY_CRITICAL";
            self.battery_low = message == "BATTERY_LOW" || self.battery_critical;
            let crossed = if self.battery_critical && !was_critical {
                Some(("BATTERY_CRITICAL", "error"))
            } else if self.battery_low && !was_low {
                Some(("BATTERY_LOW", "warning"))
            } else {
                None
            };
            let mut out = Vec::new();
            if let Some((code, severity)) = crossed {
                let payload = json!({ "subsystem": "power", "code": code, "severity": severity });
                out = self.event("diag.fault", None, payload, now);
            }
            if self.battery_critical != was_critical {
                out.extend(self.publish_manifest(now));
            }
            return out;
        }
        if message == "UNDOCK_FAILED" {
            return Vec::new(); // the undock run ended on /mio/dock/state already
        }
        if self
            .dock
            .as_ref()
            .is_some_and(|run| run.failed_at.is_some())
        {
            return self.end_dock(false, Some(dock_failure(last_failure)), now);
        }
        Vec::new()
    }

    /// Progress, only when it changes and never before the command's ACK.
    fn dock_feedback(&mut self, now: Now) -> Vec<Out> {
        let Some(run) = self.dock.as_mut() else {
            return Vec::new();
        };
        let Some(phase) = run.phase else {
            return Vec::new();
        };
        if run.key.is_some() || run.told == Some((phase, run.attempt)) {
            return Vec::new();
        }
        run.told = Some((phase, run.attempt));
        let payload = json!({
            "action": run.action, "trigger": run.trigger, "phase": phase, "attempt": run.attempt.max(1),
        });
        let corr_id = run.corr_id.clone();
        self.event("dock.feedback", Some(&corr_id), payload, now)
    }

    /// The run is over. Always said, and stored until the Brain confirms it.
    fn end_dock(&mut self, success: bool, reason: Option<&str>, now: Now) -> Vec<Out> {
        let Some(mut run) = self.dock.take() else {
            return Vec::new();
        };
        let mut out = Vec::new();
        if let Some(key) = run.key.take() {
            // Over before mio_power's answer came back: it was taken.
            let taken = json!({ "accepted": true, "exec_status": "executing" });
            out.extend(self.answer(&key, run.command(), &run.corr_id, taken, now));
        }
        let (x, y, yaw) = self.pose.unwrap_or_default();
        let mut payload = json!({
            "action": run.action, "trigger": run.trigger, "success": success,
            "attempts": run.attempt, "pose": [x, y, yaw],
        });
        if let Some(reason) = reason {
            payload["reason"] = json!(reason);
        }
        out.extend(self.event("dock.result", Some(&run.corr_id), payload, now));
        out
    }

    /// mio_patrol answered `/mio/patrol/start`.
    pub fn patrol_answered(
        &mut self,
        corr_id: &str,
        ok: bool,
        message: &str,
        now: Now,
    ) -> Vec<Out> {
        let Some(run) = self
            .patrol
            .as_mut()
            .filter(|r| r.corr_id == corr_id && r.key.is_some())
        else {
            return Vec::new();
        };
        let key = run.key.take().unwrap_or_default();
        if ok {
            let taken = json!({ "accepted": true, "exec_status": "executing" });
            return self.answer(&key, "patrol.start", corr_id, taken, now);
        }
        self.patrol = None;
        let mut answer = refusal(robot_refusal(message));
        answer["details"] = json!({ "message": message });
        self.answer(&key, "patrol.start", corr_id, answer, now)
    }

    /// mio_patrol's `/mio/patrol/state`, its JSON as published: state, index (from 1), of, missed.
    pub fn patrol_state(&mut self, raw: &str, now: Now) -> Vec<Out> {
        let state: Value = serde_json::from_str(raw).unwrap_or_default();
        let Some(run) = self.patrol.as_mut() else {
            return Vec::new(); // a patrol started at the command line is not the Brain's to hear of
        };
        let name = state["state"].as_str().unwrap_or_default();
        // A terminal state before this patrol has run belongs to the one it replaced.
        let behind = match name {
            "running" => {
                run.under_way = true;
                state["index"].as_u64().unwrap_or(1).saturating_sub(1) as usize
            }
            "done" if run.under_way => state["of"].as_u64().unwrap_or(0) as usize,
            "stopped" | "preempted" | "failed" if run.under_way => run.done,
            _ => return Vec::new(),
        };
        let missed = state["missed"].as_array().map_or(0, Vec::len);
        // Every waypoint now behind the robot was reached, unless the missed list grew by it.
        let passed = behind.saturating_sub(run.done);
        let reached = passed.saturating_sub(missed.saturating_sub(run.missed));
        let feedback: Vec<Value> = (run.done..run.done + reached)
            .map(|k| json!({ "patrol_id": run.patrol_id, "lap": k / run.per_lap + 1, "waypoint_index": k % run.per_lap }))
            .collect();
        (run.done, run.missed, run.reached) = (run.done.max(behind), missed, run.reached + reached);
        let corr_id = run.corr_id.clone();
        let mut out = Vec::new();
        for payload in feedback {
            out.extend(self.event("patrol.feedback", Some(&corr_id), payload, now));
        }
        // mio_patrol's reason: asked, docking, fault, cancelled or navigation_unavailable. A dock
        // or a cancel the battery caused is said as `low_battery`.
        let reason = state["reason"].as_str().unwrap_or_default();
        let for_battery = self.battery_low
            || self
                .dock
                .as_ref()
                .is_some_and(|d| d.trigger == "low_battery");
        let gave_up_for = match reason {
            "fault" => "fault",
            "docking" | "cancelled" | "" if for_battery => "low_battery",
            "docking" | "cancelled" => reason,
            _ if self.fault.is_some() => "fault",
            _ => "docking",
        };
        let failed_for = if reason.is_empty() {
            "navigation_unavailable"
        } else {
            reason
        };
        out.extend(match name {
            "done" if missed == 0 => self.end_patrol(true, None, now),
            "done" => self.end_patrol(false, Some("blocked"), now),
            "stopped" => self.end_patrol(false, Some("stopped"), now),
            "preempted" => self.end_patrol(false, Some(gave_up_for), now),
            "failed" => self.end_patrol(false, Some(failed_for), now),
            _ => Vec::new(),
        });
        out
    }

    fn end_patrol(&mut self, success: bool, reason: Option<&str>, now: Now) -> Vec<Out> {
        let Some(mut run) = self.patrol.take() else {
            return Vec::new();
        };
        let mut out = Vec::new();
        if let Some(key) = run.key.take() {
            let taken = json!({ "accepted": true, "exec_status": "executing" });
            out.extend(self.answer(&key, "patrol.start", &run.corr_id, taken, now));
        }
        let mut payload = json!({
            "patrol_id": run.patrol_id, "success": success,
            "laps_done": run.done / run.per_lap.max(1), "waypoints_reached": run.reached,
        });
        if let Some(reason) = reason {
            payload["reason"] = json!(reason);
        }
        out.extend(self.event("patrol.result", Some(&run.corr_id), payload, now));
        out
    }

    /// What the robot can do right now, and why not: only what the robot itself can verify
    /// (HEART_DECISIONS 19). Sent when it differs from the last one sent on this connection.
    fn publish_manifest(&mut self, now: Now) -> Vec<Out> {
        let unavailable = |reason: String| json!({ "state": "unavailable", "reason": reason });
        let fault = self
            .fault
            .as_ref()
            .map(|code| format!("the robot has a fault: {code}"));
        let health = fault.clone();
        // Nothing moves below the critical level, whoever asks (mio_power cancels every goal).
        let fault = fault.or_else(|| {
            self.battery_critical
                .then(|| "the battery is critically low".to_string())
        });
        let driving = match (&fault, self.nav_ready) {
            (Some(why), _) => unavailable(why.clone()),
            (None, false) => unavailable("navigation is not running".into()),
            (None, true) => json!({ "state": "available" }),
        };
        let manifest = json!({ "capabilities": {
            "driving": driving,
            "docking": match (&fault, self.docking_ready) {
                (Some(why), _) => unavailable(why.clone()),
                (None, false) => unavailable("the docking stack is not running".into()),
                (None, true) => json!({ "state": "available" }),
            },
            "patrol": match (&fault, self.patrol_ready && self.nav_ready) {
                (Some(why), _) => unavailable(why.clone()),
                (None, false) => unavailable("patrol or navigation is not running".into()),
                (None, true) => json!({ "state": "available" }),
            },
            "recording": unavailable("recording is not built yet".into()),
            // A speaker alone is not the offline voice: it says, it does not yet hear.
            "local-voice": if self.voice_ready {
                json!({ "state": "degraded", "note": "speaks, but does not listen yet" })
            } else {
                unavailable("no speaker is running on the robot".into())
            },
            // LAN only in v1: the app has to be on the robot's network to see the picture.
            "camera-view": if self.view_ready {
                json!({ "state": "available", "note": "on the home network only" })
            } else {
                unavailable("the camera stream is not running".into())
            },
            // The robot keeps its own copy of the next 72 h and fires it on its own clock.
            "reminders": json!({ "state": "available" }),
            "robot-health": health.map_or(json!({ "state": "available" }), unavailable),
        }});
        if !self.welcomed || manifest == self.manifest {
            return Vec::new();
        }
        (self.manifest, self.manifest_at) = (manifest.clone(), now.mono);
        self.event("cap.manifest", None, manifest, now)
    }

    /// A keyframe `mio_perception` kept (P3.4, HEART_DECISIONS 46): `{capture_id, pose, region_id?,
    /// image, t_wall_ms}`, the picture already on disk. It becomes an `obs.capture` event stamped
    /// with the shutter's time, kept in the outbox until the Brain confirms it. Anything the shared
    /// contract would refuse is refused here, before it is stored.
    pub fn capture(&mut self, shot: &Value, now: Now) -> Result<Vec<Out>, String> {
        let mut payload = json!({
            "capture_id": shot["capture_id"],
            "pose": shot["pose"],
            "image": shot["image"],
        });
        if let Some(region) = shot["region_id"].as_str() {
            payload["region_id"] = json!(region);
        }
        let shutter = Now {
            mono: now.mono,
            wall_ms: whole(Some(&shot["t_wall_ms"])).unwrap_or(now.wall_ms),
        };
        let probe = json!({
            "msg_id": "probe", "corr_id": "probe", "t_mono_ns": "1", "t_wall_ms": shutter.wall_ms,
            "kind": "EVT", "topic": "obs.capture", "seq": 1, "payload": payload,
        });
        if let Err(e) = decode(probe.to_string().as_bytes()) {
            return Err(format!("{} ({})", e.reason, e.field.unwrap_or("payload")));
        }
        Ok(self.event("obs.capture", None, payload, shutter))
    }

    /// Which waiting pictures to upload now. `on_disk` is every capture id with a picture still on
    /// the robot. A picture goes up only once its announcement has left the outbox — the Brain's
    /// receipt is what makes it expect the bytes — one try at a time per picture, with the wait
    /// doubling after each failure up to UPLOAD_BACKOFF_MAX, and at most UPLOADS_IN_FLIGHT at once,
    /// oldest (lowest ULID) first.
    pub fn uploads(&mut self, on_disk: &[String], now: Now) -> Vec<Out> {
        let disk: HashSet<&str> = on_disk.iter().map(String::as_str).collect();
        self.uploads.retain(|id, _| disk.contains(id.as_str()));
        if !self.welcomed {
            return Vec::new();
        }
        let waiting: HashSet<&str> = self
            .outbox
            .iter()
            .filter(|e| e["topic"] == "obs.capture")
            .filter_map(|e| e["payload"]["capture_id"].as_str())
            .collect();
        let mut free =
            UPLOADS_IN_FLIGHT.saturating_sub(self.uploads.values().filter(|u| u.in_flight).count());
        let mut ids: Vec<&String> = on_disk
            .iter()
            .filter(|id| !waiting.contains(id.as_str()))
            .collect();
        ids.sort();
        let mut out = Vec::new();
        for id in ids {
            if free == 0 {
                break;
            }
            let upload = self.uploads.entry(id.clone()).or_default();
            if upload.in_flight || now.mono < upload.next_at {
                continue;
            }
            upload.in_flight = true;
            free -= 1;
            out.push(Out::Upload(id.clone()));
        }
        out
    }

    /// What the Brain answered to a picture's PUT (`None`: no answer at all). `201` and `200` mean
    /// it has the picture; `409` and `413` mean it never will take these bytes. Either way the
    /// file goes. Anything else — `401`, a 5xx, a dead link — is tried again later, and the picture
    /// stays on disk. So is `404`, but not for ever: the picture goes up only after its receipt, so
    /// a Brain still saying it never heard of it after UPLOAD_404_GIVE_UP tries has lost it.
    pub fn uploaded(&mut self, capture_id: &str, status: Option<u16>, now: Now) -> Vec<Out> {
        let not_found = self.uploads.get(capture_id).map_or(0, |u| u.not_found);
        if matches!(status, Some(200 | 201 | 409 | 413))
            || (status == Some(404) && not_found + 1 >= UPLOAD_404_GIVE_UP)
        {
            self.uploads.remove(capture_id);
            return vec![Out::DropPicture(capture_id.into())];
        }
        if let Some(upload) = self.uploads.get_mut(capture_id) {
            upload.in_flight = false;
            let wait = Duration::from_secs(1u64 << upload.tries.min(6)).min(UPLOAD_BACKOFF_MAX);
            upload.tries += 1;
            upload.not_found += u32::from(status == Some(404));
            upload.next_at = now.mono + wait;
        }
        Vec::new()
    }

    /// Call about once a second: heartbeat and manifest when they are due, and gives up on a link
    /// that has been silent for three heartbeats.
    pub fn tick(&mut self, now: Now) -> Vec<Out> {
        if now.mono.saturating_sub(self.heard_at) >= DEAD_AFTER {
            return vec![Out::Close("nothing heard from the Brain for 15 s".into())];
        }
        let mut out = Vec::new();
        if let Some(goal) = self
            .goal
            .take_if(|g| !g.answered && now.mono.saturating_sub(g.started) >= ANSWER_WITHIN)
        {
            out.push(Out::Robot(Robot::Cancel {
                corr_id: goal.corr_id.clone(),
            }));
            let unanswered = refusal("navigation_unavailable");
            out.extend(self.answer(&goal.key, "nav.goto", &goal.corr_id, unanswered, now));
        }
        if self
            .dock
            .as_ref()
            .and_then(|run| run.failed_at)
            .is_some_and(|at| now.mono.saturating_sub(at) >= FAILURE_REASON_WITHIN)
        {
            out.extend(self.end_dock(false, Some("DOCK_FAILED"), now));
        }
        // A service that never answers: the command is refused, as for a goal Nav2 never answers.
        if let Some(run) = self.dock.take_if(|r| {
            r.key.is_some() && !r.under_way && now.mono.saturating_sub(r.started) >= ANSWER_WITHIN
        }) {
            let key = run.key.clone().unwrap_or_default();
            out.extend(self.answer(
                &key,
                run.command(),
                &run.corr_id,
                refusal("docking_unavailable"),
                now,
            ));
        }
        if let Some(run) = self.patrol.take_if(|r| {
            r.key.is_some() && !r.under_way && now.mono.saturating_sub(r.started) >= ANSWER_WITHIN
        }) {
            let key = run.key.clone().unwrap_or_default();
            out.extend(self.answer(
                &key,
                "patrol.start",
                &run.corr_id,
                refusal("patrol_unavailable"),
                now,
            ));
        }
        // A stream that never answered: the Brain stops waiting at 5 s, so say no before then.
        let late: Vec<String> = self
            .views
            .iter()
            .filter(|(_, (_, at))| now.mono.saturating_sub(*at) >= ANSWER_WITHIN)
            .map(|(corr_id, _)| corr_id.clone())
            .collect();
        for corr_id in late {
            out.extend(self.view_granted(&corr_id, Err("camera_unavailable".into()), now));
        }
        if self.welcomed && now.mono.saturating_sub(self.heartbeat_at) >= HEARTBEAT_EVERY {
            self.heartbeat_at = now.mono;
            // The Brain's watchdog only counts a heartbeat whose status is one of ok, degraded
            // and fault, and that carries a wall-clock time.
            let status = if self.fault.is_some() { "fault" } else { "ok" };
            let payload = json!({ "status": status, "t_wall_ms": now.wall_ms });
            out.extend(self.event("sys.heartbeat", None, payload, now));
        }
        if self.welcomed && now.mono.saturating_sub(self.manifest_at) >= MANIFEST_EVERY {
            self.manifest = Value::Null; // due again, changed or not
            out.extend(self.publish_manifest(now));
        }
        out
    }
}

/// Where the bulk channel PUTs: the Brain's origin, `ws`→`http`, `wss`→`https` (`CaptureUpload`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UploadTarget {
    /// `https`: the same TLS the link has. On plain `http` the bearer token crosses the network in
    /// the clear, exactly as it does in the `ws://` link's `sys.hello` — fine on a home LAN only.
    pub tls: bool,
    pub host: String,
    pub port: u16,
}

impl UploadTarget {
    /// `host:port`, for the `Host` header and the connect.
    pub fn authority(&self) -> String {
        format!("{}:{}", self.host, self.port)
    }
}

/// `ws://host:port/path` or `wss://…` → the upload's target. `None` for any other scheme.
pub fn upload_target(brain_url: &str) -> Option<UploadTarget> {
    let (tls, rest) = match brain_url.split_once("://")? {
        ("ws", rest) => (false, rest),
        ("wss", rest) => (true, rest),
        _ => return None,
    };
    let authority = rest.split(['/', '?']).next().filter(|h| !h.is_empty())?;
    let (host, port) = match authority.rsplit_once(':') {
        Some((host, port)) => (host, port.parse().ok()?),
        None => (authority, if tls { 443 } else { 80 }),
    };
    Some(UploadTarget {
        tls,
        host: host.into(),
        port,
    })
}

/// The head of a picture's PUT. The body that follows is exactly `length` bytes.
pub fn upload_head(host: &str, capture_id: &str, token: &str, mime: &str, length: u64) -> String {
    format!(
        "PUT /v1/captures/{capture_id} HTTP/1.1\r\nHost: {host}\r\nAuthorization: Bearer {token}\r\n\
         Content-Type: {mime}\r\nContent-Length: {length}\r\nConnection: close\r\n\r\n"
    )
}

/// The status code of an HTTP response, from its first line.
pub fn http_status(response: &[u8]) -> Option<u16> {
    let line = std::str::from_utf8(response).ok()?.lines().next()?;
    let mut parts = line.split(' ');
    parts.next().filter(|v| v.starts_with("HTTP/"))?;
    parts.next()?.parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    const WALL: u64 = 1_786_412_400_000;

    fn at(ms: u64) -> Now {
        Now {
            mono: Duration::from_millis(ms),
            wall_ms: WALL + ms,
        }
    }

    /// A command as the Brain sends it: a UUID for the correlation, another for the key.
    fn cmd(topic: &str, corr_id: &str, key: &str, payload: Value) -> Vec<u8> {
        json!({
            "msg_id": format!("01BRAIN{corr_id}"), "corr_id": corr_id, "t_mono_ns": "1",
            "t_wall_ms": WALL, "kind": "CMD", "topic": topic, "seq": 1, "idem_key": key,
            "payload": payload,
        })
        .to_string()
        .into_bytes()
    }

    fn goto(corr_id: &str, key: &str, goal_id: &str) -> Vec<u8> {
        let payload = json!({ "x": 3.2, "y": -1.1, "yaw": 1.57, "goal_id": goal_id });
        cmd("nav.goto", corr_id, key, payload)
    }

    /// The envelopes in `outs`, each checked against the shared contract on the way out: what
    /// this gateway sends has to be something the conformance decoder accepts.
    fn sent(outs: &[Out]) -> Vec<Value> {
        outs.iter()
            .filter_map(|out| match out {
                Out::Send(envelope) => {
                    decode(envelope.to_string().as_bytes())
                        .unwrap_or_else(|e| panic!("sent an invalid envelope: {e:?}\n{envelope}"));
                    Some(envelope.clone())
                }
                _ => None,
            })
            .collect()
    }

    /// The events in `outs` put on disk, in order.
    fn stored(outs: &[Out]) -> Vec<Value> {
        outs.iter()
            .filter_map(|out| match out {
                Out::Store(envelope) => Some(envelope.clone()),
                _ => None,
            })
            .collect()
    }

    /// The Brain confirming events by `msg_id` (ENVELOPE §8).
    fn receipt(msg_ids: &[&Value]) -> Vec<u8> {
        json!({
            "msg_id": "01BRAINRECEIPT", "corr_id": "01BRAINRECEIPT", "t_mono_ns": "1",
            "t_wall_ms": WALL, "kind": "ACK", "topic": "sys.receipt", "seq": 7,
            "payload": { "msg_ids": msg_ids },
        })
        .to_string()
        .into_bytes()
    }

    fn robot(outs: &[Out]) -> Vec<Robot> {
        outs.iter()
            .filter_map(|out| match out {
                Out::Robot(robot) => Some(robot.clone()),
                _ => None,
            })
            .collect()
    }

    fn on(topic: &str, envelopes: &[Value]) -> Vec<Value> {
        envelopes
            .iter()
            .filter(|e| e["topic"] == topic)
            .cloned()
            .collect()
    }

    fn welcome(session: &mut Session, hello: &Value, now: Now) -> Vec<Out> {
        let welcome = json!({
            "msg_id": "01BRAINWELCOME", "corr_id": hello["corr_id"], "t_mono_ns": "1",
            "t_wall_ms": WALL, "kind": "ACK", "topic": "sys.welcome", "seq": 1,
            "payload": { "accepted": true, "session_id": "sess-1", "server_wall_ms": WALL },
        });
        session.inbound(welcome.to_string().as_bytes(), now)
    }

    fn beat() -> Vec<u8> {
        json!({
            "msg_id": "01BRAINBEAT", "corr_id": "01BRAINBEAT", "t_mono_ns": "1",
            "t_wall_ms": WALL, "kind": "EVT", "topic": "sys.heartbeat", "seq": 9,
            "payload": { "status": "ok", "t_wall_ms": WALL },
        })
        .to_string()
        .into_bytes()
    }

    fn regions() -> HashMap<String, Pose> {
        HashMap::from([
            ("kitchen".to_owned(), (2.5, -0.3, 0.0)),
            ("Living Room".to_owned(), (-1.6, 0.0, 3.0)),
        ])
    }

    /// A session the Brain has let in, on a robot with Nav2 running.
    fn welcomed() -> Session {
        let mut session = Session::new("heart-test", "token", regions());
        session.nav_ready(true, at(0));
        let hello = session.connect(at(0));
        welcome(&mut session, &hello, at(10));
        assert!(session.welcomed());
        session
    }

    #[test]
    fn hello_is_a_valid_command_that_names_a_heart() {
        let hello = Session::new("heart-test", "secret", regions()).connect(at(0));
        decode(hello.to_string().as_bytes()).expect("sys.hello must pass the shared decoder");
        assert_eq!(hello["kind"], "CMD");
        assert_eq!(hello["topic"], "sys.hello");
        assert_eq!(hello["corr_id"], hello["msg_id"]);
        assert_eq!(hello["seq"], 1);
        assert!(hello["idem_key"].as_str().is_some_and(|k| !k.is_empty()));
        let payload = &hello["payload"];
        assert_eq!(payload["role"], "heart");
        assert_eq!(payload["device_id"], "heart-test");
        assert_eq!(payload["token"], "secret");
        assert_eq!(payload["protocol_version"], PROTOCOL_VERSION);
        assert_eq!(hello["t_mono_ns"], "0", "a string of digits, not a number");
    }

    #[test]
    fn nothing_is_acted_on_before_the_welcome() {
        let mut session = Session::new("heart-test", "token", regions());
        session.nav_ready(true, at(0));
        session.connect(at(0));
        assert!(session.inbound(&goto("C1", "k1", "g-1"), at(5)).is_empty());
        assert!(!session.welcomed());
    }

    #[test]
    fn a_refused_hello_closes_the_connection() {
        let mut session = Session::new("heart-test", "wrong", regions());
        let hello = session.connect(at(0));
        let refused = json!({
            "msg_id": "01BRAINWELCOME", "corr_id": hello["corr_id"], "t_mono_ns": "1",
            "t_wall_ms": WALL, "kind": "ACK", "topic": "sys.welcome", "seq": 1,
            "payload": { "accepted": false, "session_id": "", "reason": "Unauthenticated token" },
        });
        let outs = session.inbound(refused.to_string().as_bytes(), at(10));
        assert!(matches!(&outs[..], [Out::Close(why)] if why.contains("Unauthenticated token")));
    }

    #[test]
    fn the_welcome_is_answered_with_what_the_robot_can_do() {
        let mut session = Session::new("heart-test", "token", regions());
        let hello = session.connect(at(0));
        let manifests = on(
            "cap.manifest",
            &sent(&welcome(&mut session, &hello, at(10))),
        );
        assert_eq!(manifests[0]["kind"], "EVT");
        let capabilities = &manifests[0]["payload"]["capabilities"];
        // Nav2 has not come up yet, and the robot says so rather than claiming it can drive.
        assert_eq!(capabilities["driving"]["state"], "unavailable");
        assert_eq!(
            capabilities["driving"]["reason"],
            "navigation is not running"
        );
        assert_eq!(capabilities["robot-health"]["state"], "available");
        for id in ["docking", "recording", "local-voice"] {
            assert_eq!(capabilities[id]["state"], "unavailable", "{id}");
            assert!(capabilities[id]["reason"].is_string(), "{id}");
        }

        // It changes the moment the robot does, and is repeated every ten seconds regardless.
        let changed = sent(&session.nav_ready(true, at(500)));
        assert_eq!(
            changed[0]["payload"]["capabilities"]["driving"]["state"],
            "available"
        );
        assert!(on("cap.manifest", &sent(&session.tick(at(5_000)))).is_empty());
        assert_eq!(
            on("cap.manifest", &sent(&session.tick(at(10_500)))).len(),
            1
        );
    }

    #[test]
    fn a_goal_goes_to_the_robot_and_is_acked_when_nav2_answers() {
        let mut session = welcomed();
        let outs = session.inbound(&goto("C7", "key-C7", "g-88"), at(100));
        let expected = Robot::Goto {
            corr_id: "C7".into(),
            pose: (3.2, -1.1, 1.57),
        };
        assert_eq!(robot(&outs), [expected]);
        assert!(
            sent(&outs).is_empty(),
            "no ACK until Nav2 has said yes or no"
        );

        let acks = sent(&session.goal_answered("C7", true, at(130)));
        assert_eq!(acks[0]["kind"], "ACK");
        assert_eq!(acks[0]["topic"], "nav.goto");
        assert_eq!(acks[0]["corr_id"], "C7");
        assert_eq!(
            acks[0]["payload"],
            json!({ "accepted": true, "exec_status": "executing", "goal_id": "g-88" })
        );
    }

    #[test]
    fn a_named_place_is_looked_up_and_an_unknown_one_refused() {
        let mut session = welcomed();
        let named = |region: &str, n: u32| {
            let payload = json!({ "region": region, "goal_id": format!("g-{n}") });
            cmd("nav.goto", &format!("C{n}"), &format!("k{n}"), payload)
        };
        let outs = session.inbound(&named("attic", 1), at(100));
        assert!(robot(&outs).is_empty());
        let ack = &sent(&outs)[0]["payload"];
        assert_eq!(ack["accepted"], false);
        assert_eq!(ack["reason"], "unknown_region");
        assert_eq!(ack["details"]["region"], "attic");

        let outs = session.inbound(&named("kitchen", 2), at(200));
        let expected = Robot::Goto {
            corr_id: "C2".into(),
            pose: (2.5, -0.3, 0.0),
        };
        assert_eq!(robot(&outs), [expected]);
        session.goal_ended("C2", Ended::Succeeded, at(300));

        // However the model spells it.
        for (n, spelling) in ["living_room", " Living-Room ", "LIVING ROOM"]
            .iter()
            .enumerate()
        {
            let n = n as u32 + 3;
            let outs = session.inbound(&named(spelling, n), at(400));
            assert_eq!(robot(&outs).len(), 1, "{spelling}");
            session.goal_ended(&format!("C{n}"), Ended::Succeeded, at(500));
        }
    }

    #[test]
    fn a_goal_nav2_never_answers_is_given_up_on() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        assert!(robot(&session.tick(at(4_000))).is_empty());
        let outs = session.tick(at(5_000));
        assert_eq!(
            robot(&outs),
            [Robot::Cancel {
                corr_id: "C7".into()
            }]
        );
        let acks = on("nav.goto", &sent(&outs));
        assert_eq!(acks[0]["payload"]["reason"], "navigation_unavailable");
        // The slot is free again, and a late answer from Nav2 changes nothing.
        assert!(session.goal_answered("C7", true, at(5_500)).is_empty());
        assert_eq!(
            robot(&session.inbound(&goto("C8", "key-C8", "g-89"), at(6_000))).len(),
            1
        );
        // One that was answered is left alone however long it runs.
        session.goal_answered("C8", true, at(6_100));
        assert!(robot(&session.tick(at(60_000 - 45_500))).is_empty());
    }

    #[test]
    fn a_goal_is_refused_with_the_reason_it_cannot_be_taken() {
        fn refused(session: &mut Session, payload: Value) -> Value {
            let key = ulid::Ulid::new().to_string();
            let outs = session.inbound(&cmd("nav.goto", "C1", &key, payload), at(100));
            assert!(robot(&outs).is_empty());
            sent(&outs)[0]["payload"].clone()
        }
        let good = || json!({ "x": 1.0, "y": 0.0, "goal_id": "g-1" });
        let invalid = "invalid_navigation_payload";

        let mut session = welcomed();
        assert_eq!(
            refused(&mut session, json!({ "x": 1.0, "y": 0.0 }))["reason"],
            invalid
        );
        assert_eq!(
            refused(&mut session, json!({ "goal_id": "g-1" }))["reason"],
            invalid
        );
        assert_eq!(
            refused(&mut session, json!({ "x": 1.0, "goal_id": "g-1" }))["reason"],
            invalid
        );

        session.nav_ready(false, at(50));
        assert_eq!(
            refused(&mut session, good())["reason"],
            "navigation_unavailable"
        );
        session.nav_ready(true, at(60));

        session.fault(Some("TIP_OVER".into()), at(70));
        let ack = refused(&mut session, good());
        assert_eq!(ack["reason"], "active_fault");
        assert_eq!(ack["details"]["code"], "TIP_OVER");
        assert_eq!(ack["exec_status"], "rejected");
        session.fault(None, at(80));

        assert_eq!(
            robot(&session.inbound(&goto("C7", "key-C7", "g-88"), at(90))).len(),
            1
        );
        assert_eq!(
            refused(&mut session, good())["reason"],
            "navigation_goal_active"
        );
    }

    #[test]
    fn a_goal_nav2_will_not_take_is_refused_and_forgotten() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(100));
        let acks = sent(&session.goal_answered("C7", false, at(130)));
        assert_eq!(acks[0]["payload"]["accepted"], false);
        assert_eq!(acks[0]["payload"]["reason"], "navigation_rejected");
        assert!(session.goal_ended("C7", Ended::Aborted, at(200)).is_empty());
        // And the next goal is free to run.
        assert_eq!(
            robot(&session.inbound(&goto("C8", "key-C8", "g-89"), at(300))).len(),
            1
        );
    }

    #[test]
    fn a_retried_command_gets_its_original_answer_and_the_robot_moves_once() {
        let mut session = welcomed();
        assert_eq!(
            robot(&session.inbound(&goto("C7", "key-C7", "g-88"), at(100))).len(),
            1
        );
        // The retry arrives before Nav2 has answered: nothing new happens.
        assert!(session
            .inbound(&goto("C7", "key-C7", "g-88"), at(110))
            .is_empty());
        let first = sent(&session.goal_answered("C7", true, at(130)));
        // And again afterwards: the same answer, and still no second trip.
        let outs = session.inbound(&goto("C7", "key-C7", "g-88"), at(2_000));
        assert!(robot(&outs).is_empty());
        assert_eq!(sent(&outs)[0]["payload"], first[0]["payload"]);
        // The key outlives the connection it arrived on.
        session.disconnected();
        let hello = session.connect(at(3_000));
        welcome(&mut session, &hello, at(3_010));
        let outs = session.inbound(&goto("C7", "key-C7", "g-88"), at(3_100));
        assert!(robot(&outs).is_empty());
        assert_eq!(sent(&outs)[0]["payload"], first[0]["payload"]);
    }

    #[test]
    fn a_key_is_forgotten_ten_minutes_after_its_answer() {
        let mut session = welcomed();
        let speak = cmd(
            "voice.speak",
            "S1",
            "speak-1",
            json!({ "text": "hi", "lang": "en" }),
        );
        session.inbound(&speak, at(1_000));
        session.inbound(&beat(), at(600_000));
        assert!(
            session.seen.contains_key("speak-1"),
            "599 s on, still remembered"
        );
        // The cache is swept when the next command arrives.
        let other = cmd("nav.cancel", "X", "other-key", json!({ "goal_id": "g-0" }));
        session.inbound(&other, at(601_600));
        assert!(
            !session.seen.contains_key("speak-1"),
            "forgotten after the window"
        );
    }

    #[test]
    fn an_expired_command_is_refused_by_either_clock() {
        let mut session = welcomed();
        let mut late: Value = serde_json::from_slice(&goto("C7", "key-C7", "g-88")).unwrap();
        // Already past by the sender's own clock: the decoder says so.
        late["expires_at"] = json!(WALL - 1);
        let outs = session.inbound(late.to_string().as_bytes(), at(100));
        assert!(robot(&outs).is_empty());
        assert_eq!(sent(&outs)[0]["payload"]["reason"], "expired");
        assert_eq!(sent(&outs)[0]["corr_id"], "C7");
        // Fine when it was sent, past by the time it arrived: only this side can know.
        let mut late: Value = serde_json::from_slice(&goto("C9", "key-C9", "g-90")).unwrap();
        late["expires_at"] = json!(WALL + 1_000);
        let outs = session.inbound(late.to_string().as_bytes(), at(5_000));
        assert!(robot(&outs).is_empty());
        assert_eq!(sent(&outs)[0]["payload"]["reason"], "expired");
        // And one with time left goes through.
        let mut fresh: Value = serde_json::from_slice(&goto("C10", "key-C10", "g-91")).unwrap();
        fresh["expires_at"] = json!(WALL + 30_000);
        assert_eq!(
            robot(&session.inbound(fresh.to_string().as_bytes(), at(5_100))).len(),
            1
        );
    }

    #[test]
    fn a_fault_is_reported_once_and_changes_what_the_robot_says_it_can_do() {
        let mut session = welcomed();
        let out = sent(&session.fault(Some("TIP_OVER".into()), at(50)));
        let faults = on("diag.fault", &out);
        assert_eq!(faults[0]["kind"], "EVT");
        assert_eq!(
            faults[0]["payload"],
            json!({ "subsystem": "safety_supervisor", "code": "TIP_OVER", "severity": "error" })
        );
        let capabilities = &on("cap.manifest", &out)[0]["payload"]["capabilities"];
        assert_eq!(capabilities["driving"]["state"], "unavailable");
        assert_eq!(capabilities["robot-health"]["state"], "unavailable");
        assert!(
            session.fault(Some("TIP_OVER".into()), at(60)).is_empty(),
            "said once"
        );

        // A fault that arrives between the hello and the welcome waits, and leaves no gap in seq.
        let mut connecting = Session::new("heart-test", "token", regions());
        let hello = connecting.connect(at(0));
        assert!(sent(&connecting.fault(Some("TIP_OVER".into()), at(5))).is_empty());
        let out = sent(&welcome(&mut connecting, &hello, at(10)));
        let seqs: Vec<_> = out.iter().map(|e| e["seq"].as_u64().unwrap()).collect();
        assert_eq!((hello["seq"].as_u64(), seqs), (Some(1), vec![2, 3]));
        assert_eq!(out[1]["topic"], "diag.fault");

        let beats = on("sys.heartbeat", &sent(&session.tick(at(5_000))));
        assert_eq!(beats[0]["payload"]["status"], "fault");

        let out = sent(&session.fault(None, at(6_000)));
        assert!(
            on("diag.fault", &out).is_empty(),
            "getting better is not a fault"
        );
        assert_eq!(
            out[0]["payload"]["capabilities"]["driving"]["state"],
            "available"
        );
    }

    #[test]
    fn progress_crosses_once_a_second_however_often_nav2_reports_it() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        session.goal_answered("C7", true, at(10));
        let mut feedback = Vec::new();
        for tick in 0..150 {
            // 50 Hz for three seconds.
            feedback.extend(sent(&session.progress("C7", 2.1, 8.5, at(20 + tick * 20))));
        }
        assert_eq!(feedback.len(), 3);
        assert_eq!(feedback[0]["kind"], "EVT");
        assert_eq!(feedback[0]["topic"], "nav.feedback");
        assert_eq!(feedback[0]["corr_id"], "C7");
        assert_eq!(
            feedback[0]["payload"],
            json!({ "distance_remaining_m": 2.1, "estimated_time_remaining_s": 8.5 })
        );
        assert!(session.progress("other", 1.0, 1.0, at(9_000)).is_empty());
        // Before Nav2 has a path it says 0 m to go; that is not progress, and is not passed on.
        assert!(session.progress("C7", 0.0, 0.0, at(10_000)).is_empty());
        assert_eq!(sent(&session.progress("C7", 1.9, 7.0, at(10_020))).len(), 1);
    }

    #[test]
    fn the_result_says_how_it_ended_and_where_and_is_said_once() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        session.goal_answered("C7", true, at(10));
        session.pose((3.19, -1.08, 1.56));
        let results = sent(&session.goal_ended("C7", Ended::Succeeded, at(8_879)));
        assert_eq!(results[0]["kind"], "EVT");
        assert_eq!(results[0]["topic"], "nav.result");
        assert_eq!(results[0]["corr_id"], "C7");
        assert_eq!(
            results[0]["payload"],
            json!({ "success": true, "total_time_s": 8.879,
                    "final_pose": { "x": 3.19, "y": -1.08, "yaw": 1.56 } })
        );
        assert!(session
            .goal_ended("C7", Ended::Succeeded, at(9_000))
            .is_empty());

        session.inbound(&goto("C8", "key-C8", "g-89"), at(10_000));
        let results = sent(&session.goal_ended("C8", Ended::Aborted, at(11_000)));
        assert_eq!(results[0]["payload"]["success"], false);
        assert_eq!(results[0]["payload"]["reason"], "aborted");
        assert!(
            results[0]["payload"]["final_pose"]["x"].is_number(),
            "the Brain's check needs it"
        );
    }

    #[test]
    fn a_cancel_names_its_goal_in_the_payload_not_by_correlation() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        session.goal_answered("C7", true, at(10));

        let other = cmd("nav.cancel", "X1", "c-1", json!({ "goal_id": "g-other" }));
        let outs = session.inbound(&other, at(100));
        assert!(robot(&outs).is_empty());
        assert_eq!(sent(&outs)[0]["payload"]["reason"], "goal_not_found");

        // A fresh corr_id, as the Brain sends it; the goal is the one named.
        let cancel = cmd("nav.cancel", "X2", "c-2", json!({ "goal_id": "g-88" }));
        let outs = session.inbound(&cancel, at(200));
        assert_eq!(
            robot(&outs),
            [Robot::Cancel {
                corr_id: "C7".into()
            }]
        );
        let ack = &sent(&outs)[0];
        assert_eq!(ack["topic"], "nav.cancel");
        assert_eq!(ack["corr_id"], "X2");
        assert_eq!(
            ack["payload"],
            json!({ "accepted": true, "exec_status": "completed" })
        );

        // Then Nav2 reports it, and the result travels on the goal's own correlation.
        let results = sent(&session.goal_ended("C7", Ended::Cancelled, at(400)));
        assert_eq!(results[0]["corr_id"], "C7");
        assert_eq!(results[0]["payload"]["success"], false);
        assert_eq!(results[0]["payload"]["reason"], "cancelled");
    }

    #[test]
    fn a_result_that_happens_with_no_link_waits_for_the_next_one() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        session.goal_answered("C7", true, at(10));
        session.disconnected();
        // The robot keeps driving and arrives; progress is worth nothing later, the result is.
        assert!(session.progress("C7", 1.0, 2.0, at(1_000)).is_empty());
        session.pose((3.2, -1.1, 1.57));
        let ended = session.goal_ended("C7", Ended::Succeeded, at(4_000));
        assert!(sent(&ended).is_empty());
        assert_eq!(stored(&ended).len(), 1, "on disk, waiting");

        let hello = session.connect(at(60_000));
        assert_eq!(hello["seq"], 1, "seq starts again with the connection");
        let out = sent(&welcome(&mut session, &hello, at(60_010)));
        let results = on("nav.result", &out);
        assert_eq!(results.len(), 1);
        assert_eq!(results[0]["corr_id"], "C7");
        assert_eq!(
            results[0]["t_wall_ms"],
            WALL + 4_000,
            "when it happened, not when it was sent"
        );
        assert_eq!(results[0]["payload"]["total_time_s"], 4.0);
        let seqs: Vec<_> = out.iter().map(|e| e["seq"].as_u64().unwrap()).collect();
        assert_eq!(
            seqs,
            [2, 3],
            "the manifest, then what waited, numbered for this connection"
        );
        // Once the Brain confirms it, the next connection has nothing left to deliver.
        session.inbound(&receipt(&[&results[0]["msg_id"]]), at(60_020));
        session.disconnected();
        let hello = session.connect(at(120_000));
        assert!(on(
            "nav.result",
            &sent(&welcome(&mut session, &hello, at(120_010)))
        )
        .is_empty());
    }

    #[test]
    fn an_event_is_on_disk_before_the_wire_and_leaves_only_when_the_brain_confirms_it() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        session.goal_answered("C7", true, at(10));
        let outs = session.goal_ended("C7", Ended::Succeeded, at(1_000));
        assert!(
            matches!(&outs[..], [Out::Store(a), Out::Send(b)] if a["msg_id"] == b["msg_id"]),
            "stored first, then sent: {outs:?}"
        );
        let result = sent(&outs)[0].clone();

        // Sent is not confirmed: a receipt for something else trims nothing, and a link that drops
        // before the receipt means it goes again — same msg_id and clocks, a fresh seq.
        assert!(session
            .inbound(&receipt(&[&json!("other")]), at(1_100))
            .is_empty());
        session.disconnected();
        let hello = session.connect(at(5_000));
        let again = on(
            "nav.result",
            &sent(&welcome(&mut session, &hello, at(5_010))),
        );
        assert_eq!(again.len(), 1);
        assert_eq!(again[0]["msg_id"], result["msg_id"]);
        assert_eq!(again[0]["t_wall_ms"], result["t_wall_ms"]);
        assert_eq!(again[0]["seq"], 3, "after the hello and the manifest");

        // Confirmed: deleted from disk, and never sent again.
        let outs = session.inbound(&receipt(&[&result["msg_id"]]), at(5_100));
        let id = result["msg_id"].as_str().unwrap().to_owned();
        assert_eq!(
            outs,
            [Out::Forget {
                msg_ids: vec![id],
                confirmed: true
            }]
        );
        assert!(session
            .inbound(&receipt(&[&result["msg_id"]]), at(5_200))
            .is_empty());
        session.disconnected();
        let hello = session.connect(at(9_000));
        assert!(on(
            "nav.result",
            &sent(&welcome(&mut session, &hello, at(9_010)))
        )
        .is_empty());
    }

    #[test]
    fn events_a_previous_run_left_go_out_after_the_welcome_in_order() {
        let mut first = welcomed();
        first.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        first.goal_answered("C7", true, at(10));
        first.disconnected();
        let mut left = stored(&first.fault(Some("TIP_OVER".into()), at(100)));
        left.extend(stored(&first.goal_ended("C7", Ended::Aborted, at(200))));
        assert_eq!(left.len(), 2);

        // A new process: what was on disk comes back before the first connection.
        let mut session = Session::new("heart-test", "token", regions());
        session.restore(left.clone());
        let hello = session.connect(at(0));
        let out = sent(&welcome(&mut session, &hello, at(10)));
        let topics: Vec<_> = out.iter().map(|e| e["topic"].clone()).collect();
        assert_eq!(topics, ["cap.manifest", "diag.fault", "nav.result"]);
        assert_eq!(out[1]["msg_id"], left[0]["msg_id"]);
        assert_eq!(out[2]["msg_id"], left[1]["msg_id"]);
        let seqs: Vec<_> = out.iter().map(|e| e["seq"].as_u64().unwrap()).collect();
        assert_eq!(seqs, [2, 3, 4], "numbered for this connection, no gap");
    }

    #[test]
    fn what_is_stale_a_moment_later_is_never_stored() {
        let mut session = welcomed();
        session.inbound(&goto("C7", "key-C7", "g-88"), at(0));
        session.goal_answered("C7", true, at(10));
        let mut outs = session.progress("C7", 2.0, 5.0, at(1_000));
        outs.extend(session.tick(at(5_000))); // a heartbeat
        outs.extend(session.tick(at(10_010))); // and the manifest, due again
        let topics: Vec<_> = sent(&outs).iter().map(|e| e["topic"].clone()).collect();
        assert_eq!(
            topics,
            [
                "nav.feedback",
                "sys.heartbeat",
                "sys.heartbeat",
                "cap.manifest"
            ]
        );
        assert!(stored(&outs).is_empty());
    }

    #[test]
    fn a_full_outbox_drops_its_oldest_and_says_so() {
        let mut session = welcomed();
        let old: Vec<Value> = (0..OUTBOX_MAX)
            .map(|n| json!({ "msg_id": format!("OLD{n}"), "kind": "EVT", "topic": "diag.fault" }))
            .collect();
        session.restore(old);
        let outs = session.fault(Some("TIP_OVER".into()), at(50));
        assert_eq!(
            outs[0],
            Out::Forget {
                msg_ids: vec!["OLD0".into()],
                confirmed: false
            }
        );
        assert_eq!(stored(&outs).len(), 1);
    }

    fn grant(corr_id: &str, expires_at: u64) -> Vec<u8> {
        let ticket = "q3Vb8xN2kLp0RtY7wZ4cHs1mJd6fGe9A";
        let payload =
            json!({ "ticket": ticket, "app_id": "synapse-pixel7", "expires_at": expires_at });
        cmd("view.grant", corr_id, &format!("key-{corr_id}"), payload)
    }

    #[test]
    fn a_view_grant_reaches_the_stream_and_the_ack_says_where_it_is_served() {
        let mut session = welcomed();
        let manifest = sent(&session.view_ready(true, at(20)));
        assert_eq!(
            manifest[0]["payload"]["capabilities"]["camera-view"]["state"],
            "available"
        );
        session.configure_view_host("192.168.1.20");

        let outs = session.inbound(&grant("V1", WALL + 600_000), at(100));
        assert!(
            sent(&outs).is_empty(),
            "no ACK until the stream has the ticket"
        );
        assert_eq!(
            robot(&outs),
            [Robot::GrantView {
                corr_id: "V1".into(),
                ticket: "q3Vb8xN2kLp0RtY7wZ4cHs1mJd6fGe9A".into(),
                app_id: "synapse-pixel7".into(),
                expires_at: WALL + 600_000,
            }]
        );
        // A retry while the stream is still answering is not a second grant.
        assert!(session
            .inbound(&grant("V1", WALL + 600_000), at(150))
            .is_empty());

        let acks = sent(&session.view_granted("V1", Ok(8081), at(200)));
        assert_eq!(acks[0]["kind"], "ACK");
        assert_eq!(acks[0]["topic"], "view.grant");
        assert_eq!(acks[0]["corr_id"], "V1");
        assert_eq!(acks[0]["payload"]["accepted"], true);
        assert_eq!(
            acks[0]["payload"]["stream_url"],
            "http://192.168.1.20:8081/view"
        );
        assert!(
            !acks[0].to_string().contains("q3Vb8x"),
            "the ticket never echoes back"
        );

        // A retry after the answer replays it.
        let replay = sent(&session.inbound(&grant("V1", WALL + 600_000), at(300)));
        assert_eq!(
            replay[0]["payload"]["stream_url"],
            "http://192.168.1.20:8081/view"
        );

        session.configure_view_host("fe80::1");
        session.inbound(&grant("V2", WALL + 600_000), at(400));
        let acks = sent(&session.view_granted("V2", Ok(8081), at(450)));
        assert_eq!(
            acks[0]["payload"]["stream_url"],
            "http://[fe80::1]:8081/view"
        );
    }

    #[test]
    fn a_view_grant_is_refused_when_it_cannot_be_served() {
        let mut session = welcomed();
        session.configure_view_host("192.168.1.20");
        let refused = |outs: &[Out]| sent(outs)[0]["payload"]["reason"].clone();

        // No stream node: refused at once, and the manifest already said so.
        assert_eq!(
            refused(&session.inbound(&grant("A", WALL + 600_000), at(100))),
            "camera_unavailable"
        );

        session.view_ready(true, at(110));
        assert_eq!(
            refused(&session.inbound(&grant("B", WALL + 50), at(100))),
            "ticket_expired"
        );

        // The stream said no.
        session.inbound(&grant("C", WALL + 600_000), at(200));
        assert_eq!(
            refused(&session.view_granted("C", Err("no_camera_frames".into()), at(250))),
            "no_camera_frames"
        );

        // The stream never answered: refused before the Brain gives up waiting.
        session.inbound(&grant("D", WALL + 600_000), at(300));
        assert!(sent(&session.tick(at(1_000)))
            .iter()
            .all(|e| e["topic"] != "view.grant"));
        let late = sent(&session.tick(at(5_300)));
        let late = on("view.grant", &late);
        assert_eq!(late[0]["payload"]["reason"], "camera_unavailable");
        assert!(
            session.view_granted("D", Ok(8081), at(5_400)).is_empty(),
            "answered once"
        );

        // With no address to put in the URL, there is nothing to hand the app — and loopback,
        // where the Brain runs on the robot's own machine, is no address for a phone.
        let mut session = welcomed();
        session.view_ready(true, at(20));
        assert_eq!(
            refused(&session.inbound(&grant("E", WALL + 600_000), at(100))),
            "no_lan_address"
        );
        let loopback = "127.0.0.1".parse().ok();
        assert!(!session.link_from(loopback));
        assert!(!session.link_from("::1".parse().ok()));
        assert_eq!(
            refused(&session.inbound(&grant("E2", WALL + 600_000), at(110))),
            "no_lan_address"
        );
        // Configured, it is used whatever the link left from; otherwise the link's own address.
        session.configure_view_host("192.168.1.20");
        assert!(session.link_from(loopback));
        session.inbound(&grant("E3", WALL + 600_000), at(120));
        let acks = sent(&session.view_granted("E3", Ok(8081), at(130)));
        assert_eq!(
            acks[0]["payload"]["stream_url"],
            "http://192.168.1.20:8081/view"
        );
        session.configure_view_host("");
        assert!(session.link_from("10.0.0.7".parse().ok()));
        session.inbound(&grant("E4", WALL + 600_000), at(140));
        let acks = sent(&session.view_granted("E4", Ok(8081), at(150)));
        assert_eq!(
            acks[0]["payload"]["stream_url"],
            "http://10.0.0.7:8081/view"
        );

        // Malformed tickets never get this far: the shared decoder refuses them.
        let short = cmd(
            "view.grant",
            "F",
            "f",
            json!({ "ticket": "abc123", "app_id": "a", "expires_at": WALL + 600_000 }),
        );
        let outs = sent(&session.inbound(&short, at(200)));
        assert_eq!(outs[0]["kind"], "ERR");
    }

    #[test]
    fn what_is_not_built_is_refused_and_what_is_not_known_is_an_error() {
        let mut session = welcomed();
        let speak = cmd(
            "voice.speak",
            "S1",
            "speak-1",
            json!({ "text": "salam", "lang": "ur" }),
        );
        let outs = sent(&session.inbound(&speak, at(100)));
        assert_eq!(outs[0]["kind"], "ACK");
        assert_eq!(outs[0]["corr_id"], "S1");
        assert_eq!(outs[0]["payload"]["reason"], "local_voice_unavailable");

        let region = cmd(
            "region.confirm",
            "R1",
            "r-1",
            json!({ "region_id": "kitchen" }),
        );
        assert_eq!(
            sent(&session.inbound(&region, at(150)))[0]["payload"]["reason"],
            "unsupported"
        );

        let unknown = cmd("nav.teleport", "T1", "t-1", json!({}));
        let outs = sent(&session.inbound(&unknown, at(200)));
        assert_eq!(outs[0]["kind"], "ERR");
        assert_eq!(outs[0]["payload"]["reason"], "unknown_topic");
        assert_eq!(outs[0]["payload"]["msg_id"], "01BRAINT1");

        let outs = sent(&session.inbound(b"{ not json", at(300)));
        assert_eq!(outs[0]["payload"]["reason"], "malformed");
    }

    fn says(outs: &[Out]) -> Vec<String> {
        outs.iter()
            .filter_map(|out| match out {
                Out::Robot(Robot::Say { text }) => Some(text.clone()),
                _ => None,
            })
            .collect()
    }

    fn window(due: &[(&str, u64)]) -> Value {
        let occurrences: Vec<Value> = due
            .iter()
            .map(|(id, ms)| json!({ "occurrence_id": id, "reminder_id": "rem-1", "text": "take your medicine", "due_time_ms": WALL + ms }))
            .collect();
        json!({ "occurrences": occurrences })
    }

    #[test]
    fn a_reminder_fires_on_the_robots_clock_with_nobody_listening() {
        let mut session = welcomed();
        let w = cmd(
            "sched.window",
            "W1",
            "w-1",
            window(&[("oc-1", 5_000), ("oc-2", 90_000)]),
        );
        let outs = session.inbound(&w, at(100));
        assert_eq!(sent(&outs)[0]["payload"]["accepted"], true);
        assert!(
            outs.iter().any(|o| matches!(o, Out::Schedule(_))),
            "the window is saved"
        );

        session.disconnected(); // the Brain is gone
        assert!(session.clock(at(4_999)).is_empty(), "not before its moment");
        let outs = session.clock(at(5_000));
        assert_eq!(says(&outs), vec!["take your medicine"]);
        let stored: Vec<&Value> = outs
            .iter()
            .filter_map(|o| match o {
                Out::Store(e) => Some(e),
                _ => None,
            })
            .collect();
        assert_eq!(stored.len(), 1, "the firing waits on disk");
        assert_eq!(stored[0]["topic"], "sched.fired");
        assert_eq!(stored[0]["payload"]["occurrence_id"], "oc-1");
        assert_eq!(
            stored[0]["t_wall_ms"],
            WALL + 5_000,
            "stamped when it was announced"
        );
        assert!(sent(&outs).is_empty(), "nothing on the wire with no Brain");
        assert!(session.clock(at(6_000)).is_empty(), "once");
    }

    #[test]
    fn a_window_sent_again_never_announces_a_moment_twice_even_after_a_restart() {
        let mut session = welcomed();
        let w = window(&[("oc-1", 5_000)]);
        session.inbound(&cmd("sched.window", "W1", "w-1", w.clone()), at(100));
        let saved = match session.clock(at(5_000)).into_iter().last() {
            Some(Out::Schedule(state)) => state,
            other => panic!("expected the schedule to be saved, got {other:?}"),
        };
        // The Brain has not heard of the firing yet, so its next window still holds it.
        session.inbound(&cmd("sched.window", "W2", "w-2", w.clone()), at(5_100));
        let again = session.clock(at(5_200));
        assert!(says(&again).is_empty() && stored(&again).is_empty());
        assert!(
            session.clock(at(5_300)).is_empty(),
            "and dropped from the schedule"
        );

        let mut restarted = Session::new("heart-test", "token", regions());
        restarted.restore_schedule(&saved);
        assert!(
            restarted.clock(at(5_300)).is_empty(),
            "a restart does not repeat it"
        );
    }

    #[test]
    fn a_moment_forgotten_after_four_days_never_comes_round_again() {
        // Off, or the wall clock jumped, for longer than FIRED_KEEP_MS, and no Brain to send a
        // new window: forgetting oc-1 from `fired` must not make it due again.
        let mut session = welcomed();
        let w = window(&[("oc-1", 5_000), ("oc-2", 5_000 + FIRED_KEEP_MS + 1)]);
        session.inbound(&cmd("sched.window", "W1", "w-1", w), at(100));
        assert_eq!(says(&session.clock(at(5_000))).len(), 1);
        let later = 5_000 + FIRED_KEEP_MS + 1;
        assert_eq!(says(&session.clock(at(later))).len(), 1, "oc-2 only");
        for second in 1..=3 {
            assert!(
                session.clock(at(later + second * 1_000)).is_empty(),
                "nothing said and the schedule not written again"
            );
        }
    }

    #[test]
    fn a_moment_long_past_is_not_announced_and_a_bad_window_is_an_error() {
        let mut session = welcomed();
        let w = window(&[("oc-old", 1_000)]);
        session.inbound(&cmd("sched.window", "W1", "w-1", w), at(100));
        assert!(says(&session.clock(at(1_000 + LATE_GRACE_MS + 1))).is_empty());

        // A malformed window never gets this far: the shared decoder refuses it at the boundary.
        let bad = cmd(
            "sched.window",
            "W2",
            "w-2",
            json!({ "occurrences": [{ "occurrence_id": "x" }] }),
        );
        let outs = sent(&session.inbound(&bad, at(200)));
        assert_eq!(outs[0]["kind"], "ERR");
        assert_eq!(outs[0]["payload"]["reason"], "malformed");
    }

    #[test]
    fn the_brain_is_heard_aloud_only_while_a_speaker_is_listening() {
        let mut session = welcomed();
        let speak = |id: &str| {
            cmd(
                "voice.speak",
                id,
                id,
                json!({ "text": "salam", "lang": "ur" }),
            )
        };
        let outs = session.inbound(&speak("S1"), at(100));
        assert_eq!(
            sent(&outs)[0]["payload"]["reason"],
            "local_voice_unavailable"
        );
        assert!(says(&outs).is_empty());

        let manifest = sent(&session.voice_ready(true, at(200)));
        let blank = cmd(
            "voice.speak",
            "S0",
            "S0",
            json!({ "text": "  ", "lang": "ur" }),
        );
        let outs = session.inbound(&blank, at(250));
        assert_eq!(sent(&outs)[0]["payload"]["reason"], "invalid_speak_payload");
        assert!(says(&outs).is_empty());
        assert_eq!(
            manifest[0]["payload"]["capabilities"]["local-voice"]["state"],
            "degraded"
        );
        let outs = session.inbound(&speak("S2"), at(300));
        assert_eq!(sent(&outs)[0]["payload"]["accepted"], true);
        assert_eq!(says(&outs), vec!["salam"]);

        session.voice_ready(false, at(400));
        let outs = session.inbound(&speak("S3"), at(500));
        assert_eq!(
            sent(&outs)[0]["payload"]["reason"],
            "local_voice_unavailable"
        );
    }

    #[test]
    fn a_heartbeat_every_five_seconds_and_a_dead_link_after_fifteen() {
        let mut session = welcomed();
        assert!(on("sys.heartbeat", &sent(&session.tick(at(1_000)))).is_empty());
        let beats = on("sys.heartbeat", &sent(&session.tick(at(5_000))));
        assert_eq!(beats[0]["kind"], "EVT");
        assert_eq!(
            beats[0]["payload"],
            json!({ "status": "ok", "t_wall_ms": WALL + 5_000 })
        );
        assert!(on("sys.heartbeat", &sent(&session.tick(at(6_000)))).is_empty());
        // The Brain's own heartbeat keeps the link alive...
        assert!(session.inbound(&beat(), at(12_000)).is_empty());
        assert!(!matches!(&session.tick(at(20_000))[..], [Out::Close(_)]));
        // ...and fifteen seconds of nothing ends it.
        assert!(matches!(&session.tick(at(27_000))[..], [Out::Close(_)]));
        // A Brain that never answers the hello is given up on the same way.
        let mut session = Session::new("heart-test", "token", regions());
        session.connect(at(0));
        assert!(session.tick(at(14_000)).is_empty());
        assert!(matches!(&session.tick(at(15_000))[..], [Out::Close(_)]));
    }

    /// A welcomed session on a robot whose docking stack and patrol are up, undocked, on battery.
    fn ready() -> Session {
        let mut session = welcomed();
        session.docking_ready(true, at(20));
        session.patrol_ready(true, at(20));
        session.dock_state("idle", at(20));
        session.patrol_state(r#"{"state":"idle","of":0,"missed":[]}"#, at(20));
        session
    }

    fn events(outs: &[Out], topic: &str) -> Vec<Value> {
        on(topic, &sent(outs))
    }

    #[test]
    fn a_dock_goes_to_mio_power_and_is_acked_with_its_answer_then_reports_progress_and_the_end() {
        let mut session = ready();
        let outs = session.inbound(&cmd("dock.start", "D1", "dock-1", json!({})), at(100));
        assert_eq!(
            robot(&outs),
            vec![Robot::Dock {
                corr_id: "D1".into()
            }]
        );
        assert!(sent(&outs).is_empty(), "no ACK before mio_power answers");

        // mio_power says "docking" on its state topic before its service answer is back.
        assert!(sent(&session.dock_state("docking", at(110))).is_empty());
        let outs = sent(&session.dock_answered("D1", true, "docking", at(120)));
        assert_eq!(outs[0]["kind"], "ACK");
        assert_eq!(outs[0]["payload"]["exec_status"], "executing");
        assert_eq!(
            outs[1]["topic"], "dock.feedback",
            "progress follows the ACK, never before"
        );
        assert_eq!(outs[1]["corr_id"], "D1");
        assert_eq!(outs[1]["payload"]["phase"], "navigating");
        assert_eq!(outs[1]["payload"]["trigger"], "command");

        // The ladder: back off, approach again from the side.
        let outs = events(&session.dock_state("backing_off", at(200)), "dock.feedback");
        assert_eq!(
            (
                outs[0]["payload"]["phase"].clone(),
                outs[0]["payload"]["attempt"].clone()
            ),
            (json!("retrying"), json!(2))
        );
        let outs = events(&session.dock_state("docking", at(300)), "dock.feedback");
        assert_eq!(outs[0]["payload"]["phase"], "approaching");

        session.pose((-1.2, 0.95, std::f64::consts::PI));
        let outs = session.dock_state("docked", at(400));
        let result = &events(&outs, "dock.result")[0];
        assert_eq!(
            stored(&outs).len(),
            1,
            "a result waits on disk for the Brain"
        );
        assert_eq!(result["corr_id"], "D1");
        assert_eq!(result["payload"]["success"], true);
        assert_eq!(result["payload"]["attempts"], 2);
        assert_eq!(
            result["payload"]["pose"],
            json!([-1.2, 0.95, std::f64::consts::PI])
        );
        assert!(
            stored(&session.dock_state("docked", at(500))).is_empty(),
            "said once"
        );
    }

    #[test]
    fn dock_progress_crosses_only_when_it_changes_and_never_waits_on_disk() {
        let mut session = ready();
        session.inbound(&cmd("dock.start", "D1", "dock-1", json!({})), at(100));
        session.dock_answered("D1", true, "docking", at(110));
        let first = session.dock_state("docking", at(120));
        assert_eq!(events(&first, "dock.feedback").len(), 1);
        assert!(stored(&first).is_empty(), "progress is never queued");
        for t in 0..20 {
            assert!(sent(&session.dock_state("docking", at(130 + t))).is_empty());
        }
        session.disconnected();
        assert!(
            session.dock_state("backing_off", at(300)).is_empty(),
            "no link: progress is dropped"
        );
    }

    #[test]
    fn a_dock_is_refused_with_the_reason_the_robot_cannot_take_it() {
        let mut fresh = welcomed();
        let outs = sent(&fresh.inbound(&cmd("dock.start", "D0", "d-0", json!({})), at(100)));
        assert_eq!(outs[0]["payload"]["reason"], "docking_unavailable");

        let mut session = ready();
        let outs = sent(&session.inbound(&cmd("dock.undock", "U1", "u-1", json!({})), at(100)));
        assert_eq!(outs[0]["payload"]["reason"], "not_docked");

        // mio_power's own refusal is passed on, with its words.
        session.inbound(&cmd("dock.start", "D1", "d-1", json!({})), at(110));
        let outs = sent(&session.dock_answered("D1", false, "busy: undocking", at(120)));
        assert_eq!(outs[0]["payload"]["reason"], "dock_busy");
        assert_eq!(outs[0]["payload"]["details"]["message"], "busy: undocking");
        let retry = sent(&session.inbound(&cmd("dock.start", "D1", "d-1", json!({})), at(130)));
        assert_eq!(
            retry[0]["payload"]["reason"], "dock_busy",
            "a retry gets the same answer"
        );

        session.fault(Some("TIP_OVER".into()), at(200));
        let outs = sent(&session.inbound(&cmd("dock.start", "D2", "d-2", json!({})), at(210)));
        assert_eq!(outs[0]["payload"]["reason"], "active_fault");
        assert_eq!(outs[0]["payload"]["details"]["code"], "TIP_OVER");

        let mut docked = ready();
        docked.dock_state("docked", at(30));
        let outs = sent(&docked.inbound(&cmd("dock.start", "D3", "d-3", json!({})), at(100)));
        assert_eq!(outs[0]["payload"]["reason"], "already_docked");
        let outs = docked.inbound(&cmd("dock.undock", "U2", "u-2", json!({})), at(110));
        assert_eq!(
            robot(&outs),
            vec![Robot::Undock {
                corr_id: "U2".into()
            }]
        );
    }

    #[test]
    fn mio_power_that_never_answers_gets_the_dock_refused() {
        let mut session = ready();
        session.inbound(&cmd("dock.start", "D1", "dock-1", json!({})), at(100));
        session.inbound(&beat(), at(5_000));
        let outs = sent(&session.tick(at(5_200)));
        assert_eq!(outs[0]["kind"], "ACK");
        assert_eq!(outs[0]["payload"]["reason"], "docking_unavailable");
        assert!(
            robot(&session.inbound(&cmd("dock.start", "D2", "dock-2", json!({})), at(5_300))).len()
                == 1
        );
    }

    #[test]
    fn a_low_battery_dock_is_the_robots_own_run_and_ends_a_patrol_for_that_reason() {
        let mut session = ready();
        session.inbound(&cmd("patrol.start", "P1", "p-1", json!({ "patrol_id": "pat-1", "waypoints": [{ "region": "Kitchen" }, { "region": "living_room" }] })), at(100));
        session.patrol_answered("P1", true, "running", at(110));
        session.patrol_state(
            r#"{"state":"running","index":1,"of":2,"place":"kitchen","missed":[]}"#,
            at(120),
        );

        session.docking_diag("BATTERY_LOW", "", at(200));
        let outs = session.dock_state("docking", at(210));
        let feedback = &events(&outs, "dock.feedback")[0];
        assert_eq!(feedback["payload"]["trigger"], "low_battery");
        assert_eq!(feedback["payload"]["action"], "dock");
        let own = feedback["corr_id"].clone();
        assert!(
            own.as_str().is_some_and(|id| id != "P1" && !id.is_empty()),
            "a fresh corr_id of its own"
        );

        let outs = session.patrol_state(r#"{"state":"preempted","of":2,"missed":[]}"#, at(220));
        let result = &events(&outs, "patrol.result")[0];
        assert_eq!(result["payload"]["success"], false);
        assert_eq!(result["payload"]["reason"], "low_battery");
        assert_eq!(result["payload"]["waypoints_reached"], 0);

        let outs = session.dock_state("docked", at(900));
        let result = &events(&outs, "dock.result")[0];
        assert_eq!(result["corr_id"], own);
        assert_eq!(result["payload"]["trigger"], "low_battery");
        assert_eq!(result["payload"]["success"], true);
    }

    #[test]
    fn a_failed_dock_carries_mio_powers_reason_or_goes_without_it() {
        let mut session = ready();
        session.inbound(&cmd("dock.start", "D1", "dock-1", json!({})), at(100));
        session.dock_answered("D1", true, "docking", at(110));
        session.dock_state("docking", at(120));
        assert!(
            stored(&session.dock_state("failed", at(500))).is_empty(),
            "waits for the reason"
        );
        let outs = session.docking_diag(
            "DOCK_FAILED",
            "error 904: could not detect the dock",
            at(520),
        );
        let result = &events(&outs, "dock.result")[0];
        assert_eq!(result["payload"]["success"], false);
        assert_eq!(result["payload"]["reason"], "DOCK_NOT_FOUND");

        let mut quiet = ready();
        quiet.inbound(&cmd("dock.start", "D2", "dock-2", json!({})), at(100));
        quiet.dock_answered("D2", true, "docking", at(110));
        quiet.dock_state("docking", at(120));
        quiet.dock_state("failed", at(500));
        quiet.inbound(&beat(), at(3_000));
        let outs = quiet.tick(at(3_600));
        assert_eq!(
            events(&outs, "dock.result")[0]["payload"]["reason"],
            "DOCK_FAILED"
        );
    }

    #[test]
    fn laps_written_as_2_0_are_two_laps_as_typescript_reads_them() {
        let mut session = ready();
        let start =
            json!({ "patrol_id": "pat-1", "waypoints": [{ "region": "kitchen" }], "laps": 2.0 });
        let outs = session.inbound(&cmd("patrol.start", "P1", "p-1", start), at(100));
        let route: Vec<String> = ["kitchen", "kitchen"].map(String::from).into();
        assert_eq!(
            robot(&outs),
            vec![Robot::Patrol {
                corr_id: "P1".into(),
                route
            }]
        );
    }

    #[test]
    fn a_patrol_walks_named_places_lap_by_lap_and_reports_each_one_reached() {
        let mut session = ready();
        let start = json!({ "patrol_id": "pat-1", "waypoints": [{ "region": "kitchen" }, { "region": "Living Room" }], "laps": 2 });
        let outs = session.inbound(&cmd("patrol.start", "P1", "p-1", start), at(100));
        let route: Vec<String> = ["kitchen", "Living Room", "kitchen", "Living Room"]
            .map(String::from)
            .into();
        assert_eq!(
            robot(&outs),
            vec![Robot::Patrol {
                corr_id: "P1".into(),
                route
            }],
            "as the regions file spells them"
        );
        assert_eq!(
            sent(&session.patrol_answered("P1", true, "running", at(110)))[0]["payload"]
                ["accepted"],
            true
        );

        let mut reached = Vec::new();
        for (t, raw) in [
            r#"{"state":"running","index":1,"of":4,"missed":[]}"#,
            r#"{"state":"running","index":2,"of":4,"missed":[]}"#,
            r#"{"state":"running","index":3,"of":4,"missed":["Living Room"]}"#,
            r#"{"state":"running","index":4,"of":4,"missed":["Living Room"]}"#,
        ]
        .iter()
        .enumerate()
        {
            let outs = session.patrol_state(raw, at(200 + t as u64 * 100));
            assert!(stored(&outs).is_empty(), "progress is never queued");
            reached.extend(events(&outs, "patrol.feedback").into_iter().map(|e| {
                (
                    e["payload"]["lap"].clone(),
                    e["payload"]["waypoint_index"].clone(),
                )
            }));
        }
        assert_eq!(
            reached,
            vec![(json!(1), json!(0)), (json!(2), json!(0))],
            "the missed one is not reached"
        );

        let outs = session.patrol_state(
            r#"{"state":"done","of":4,"missed":["Living Room"]}"#,
            at(900),
        );
        assert_eq!(events(&outs, "patrol.feedback").len(), 1);
        let result = &events(&outs, "patrol.result")[0];
        assert_eq!(stored(&outs).len(), 1, "the result waits on disk");
        assert_eq!(result["corr_id"], "P1");
        assert_eq!(
            result["payload"],
            json!({ "patrol_id": "pat-1", "success": false, "laps_done": 2, "waypoints_reached": 3, "reason": "blocked" })
        );
    }

    #[test]
    fn a_patrol_stops_on_request_and_a_second_start_replaces_the_first() {
        let mut session = ready();
        let start = |id: &str| json!({ "patrol_id": id, "waypoints": [{ "region": "kitchen" }] });
        session.inbound(&cmd("patrol.start", "P1", "p-1", start("pat-1")), at(100));
        session.patrol_answered("P1", true, "running", at(110));
        session.patrol_state(
            r#"{"state":"running","index":1,"of":1,"missed":[]}"#,
            at(120),
        );

        let outs = sent(&session.inbound(
            &cmd("patrol.stop", "S0", "s-0", json!({ "patrol_id": "nope" })),
            at(130),
        ));
        assert_eq!(outs[0]["payload"]["reason"], "patrol_not_found");

        let outs = session.inbound(&cmd("patrol.start", "P2", "p-2", start("pat-2")), at(200));
        assert_eq!(
            events(&outs, "patrol.result")[0]["payload"]["reason"],
            "replaced"
        );
        // mio_patrol's "stopped" for the old one comes after: it is not the new patrol's end.
        assert!(session
            .patrol_state(r#"{"state":"stopped","of":1,"missed":[]}"#, at(210))
            .is_empty());
        session.patrol_answered("P2", true, "running", at(220));
        session.patrol_state(
            r#"{"state":"running","index":1,"of":1,"missed":[]}"#,
            at(230),
        );

        let outs = session.inbound(
            &cmd("patrol.stop", "S1", "s-1", json!({ "patrol_id": "pat-2" })),
            at(300),
        );
        assert_eq!(robot(&outs), vec![Robot::StopPatrol]);
        let outs = session.patrol_state(r#"{"state":"stopped","of":1,"missed":[]}"#, at(310));
        let result = &events(&outs, "patrol.result")[0];
        assert_eq!(result["corr_id"], "P2");
        assert_eq!(result["payload"]["reason"], "stopped");
    }

    #[test]
    fn a_patrol_is_refused_while_docking_on_low_battery_or_for_a_place_it_does_not_know() {
        let refused = |session: &mut Session, payload: Value| {
            let outs = sent(&session.inbound(
                &cmd("patrol.start", "P", &payload.to_string(), payload),
                at(100),
            ));
            outs[0]["payload"]["reason"].clone()
        };
        let kitchen = json!({ "patrol_id": "p", "waypoints": [{ "region": "kitchen" }] });
        let mut session = ready();
        assert_eq!(
            refused(
                &mut session,
                json!({ "patrol_id": "p", "waypoints": [{ "region": "attic" }] })
            ),
            "unknown_region"
        );
        assert_eq!(
            refused(
                &mut session,
                json!({ "patrol_id": "p", "waypoints": [{ "pose": [1.0, 2.0, 0.0] }] })
            ),
            "pose_waypoints_unsupported"
        );
        session.docking_diag("BATTERY_LOW", "", at(50));
        assert_eq!(refused(&mut session, kitchen.clone()), "low_battery");
        session.dock_state("docking", at(60));
        assert_eq!(
            refused(
                &mut session,
                json!({ "patrol_id": "q", "waypoints": [{ "region": "kitchen" }] })
            ),
            "docking"
        );
        let mut session = ready();
        session.fault(Some("TIP_OVER".into()), at(50));
        assert_eq!(refused(&mut session, kitchen.clone()), "active_fault");
        let mut session = welcomed();
        assert_eq!(refused(&mut session, kitchen), "patrol_unavailable");
    }

    #[test]
    fn the_battery_crosses_as_telemetry_every_five_seconds_or_at_once_when_charging_changes() {
        let mut session = ready();
        let outs = sent(&session.battery(41.26, 12.1, false, at(100)));
        assert_eq!(outs[0]["kind"], "TELEM");
        assert_eq!(outs[0]["topic"], "state.battery");
        assert_eq!(
            outs[0]["payload"],
            json!({ "percentage": 41.3, "voltage": 12.1, "is_charging": false })
        );
        assert!(session.battery(41.2, 12.1, false, at(1_000)).is_empty());
        assert_eq!(
            sent(&session.battery(41.2, 12.1, true, at(1_100)))[0]["payload"]["is_charging"],
            true
        );
        assert!(session.battery(41.3, 12.1, true, at(5_000)).is_empty());
        assert_eq!(sent(&session.battery(41.3, 12.1, true, at(6_200))).len(), 1);
        assert!(
            session.battery(f64::NAN, 12.1, true, at(20_000)).is_empty(),
            "unknown is not 0 %"
        );
        session.disconnected();
        assert!(
            session.battery(40.0, 12.0, true, at(30_000)).is_empty(),
            "never stored"
        );
    }

    #[test]
    fn docking_and_patrol_are_offered_only_while_their_nodes_are_up_and_the_robot_is_healthy() {
        let mut session = welcomed();
        let manifest = |outs: &[Out]| {
            on("cap.manifest", &sent(outs)).pop().unwrap()["payload"]["capabilities"].clone()
        };
        let m = manifest(&session.docking_ready(true, at(100)));
        assert_eq!(m["docking"]["state"], "available");
        assert_eq!(m["patrol"]["state"], "unavailable");
        let m = manifest(&session.patrol_ready(true, at(200)));
        assert_eq!(m["patrol"]["state"], "available");
        let m = manifest(&session.fault(Some("TIP_OVER".into()), at(300)));
        assert_eq!(m["docking"]["state"], "unavailable");
        assert_eq!(m["patrol"]["reason"], "the robot has a fault: TIP_OVER");
    }

    #[test]
    fn a_goal_is_refused_while_a_dock_run_has_the_wheels_or_the_robot_is_docked() {
        let reason = |outs: &[Out]| sent(outs)[0]["payload"]["reason"].clone();
        let mut session = ready();
        // A dock the Brain asked for, before mio_power has even said it started.
        session.inbound(&cmd("dock.start", "D1", "dock-1", json!({})), at(100));
        let outs = session.inbound(&goto("N1", "nav-1", "g1"), at(110));
        assert!(robot(&outs).is_empty(), "nothing reaches Nav2");
        assert_eq!(reason(&outs), "docking");
        session.dock_state("docking", at(120));
        session.dock_answered("D1", true, "docking", at(130));
        assert_eq!(
            reason(&session.inbound(&goto("N2", "nav-2", "g2"), at(140))),
            "docking"
        );
        session.dock_state("docked", at(900));
        assert_eq!(
            reason(&session.inbound(&goto("N3", "nav-3", "g3"), at(910))),
            "docked"
        );
        // Leaving the dock is undocking too.
        session.dock_state("undocking", at(1_000));
        assert_eq!(
            reason(&session.inbound(&goto("N4", "nav-4", "g4"), at(1_010))),
            "docking"
        );
        session.dock_state("idle", at(1_100));
        let outs = session.inbound(&goto("N5", "nav-5", "g5"), at(1_110));
        assert!(matches!(robot(&outs)[..], [Robot::Goto { .. }]));
    }

    #[test]
    fn a_dock_nobody_asked_for_is_low_battery_only_while_mio_power_says_so() {
        let mut session = ready();
        let outs = session.dock_state("docking", at(100));
        assert_eq!(
            events(&outs, "dock.feedback")[0]["payload"]["trigger"],
            "command"
        );
        let mut session = ready();
        session.docking_diag("BATTERY_LOW", "", at(50));
        let outs = session.dock_state("docking", at(100));
        assert_eq!(
            events(&outs, "dock.feedback")[0]["payload"]["trigger"],
            "low_battery"
        );
    }

    #[test]
    fn the_robots_own_low_battery_warning_is_reported_once_per_crossing() {
        let mut session = ready();
        let outs = session.docking_diag("BATTERY_LOW", "", at(100));
        assert_eq!(
            events(&outs, "diag.fault")[0]["payload"],
            json!({ "subsystem": "power", "code": "BATTERY_LOW", "severity": "warning" })
        );
        assert!(session
            .docking_diag("BATTERY_LOW", "", at(1_100))
            .is_empty());
        assert!(session.docking_diag("OK", "", at(2_100)).is_empty());
        assert_eq!(
            events(
                &session.docking_diag("BATTERY_LOW", "", at(3_100)),
                "diag.fault"
            )
            .len(),
            1
        );
    }

    /// A session with patrol `pat-1` (kitchen, living room) taken and under way.
    fn patrolling() -> Session {
        let mut session = ready();
        let start = json!({ "patrol_id": "pat-1", "waypoints": [{ "region": "kitchen" }, { "region": "living_room" }] });
        session.inbound(&cmd("patrol.start", "P1", "p-1", start), at(100));
        session.patrol_answered("P1", true, "running", at(110));
        session.patrol_state(
            r#"{"state":"running","index":1,"of":2,"place":"kitchen","missed":[]}"#,
            at(120),
        );
        session
    }

    #[test]
    fn a_patrol_ends_with_mio_patrols_own_reason() {
        let reason = |raw: &str, prep: &dyn Fn(&mut Session)| {
            let mut session = patrolling();
            prep(&mut session);
            let outs = session.patrol_state(raw, at(300));
            events(&outs, "patrol.result")[0]["payload"]["reason"].clone()
        };
        let nothing = |_: &mut Session| {};
        let failed = r#"{"state":"failed","reason":"navigation_unavailable","of":2,"missed":[]}"#;
        assert_eq!(reason(failed, &nothing), "navigation_unavailable");
        let fault = r#"{"state":"preempted","reason":"fault","of":2,"missed":[]}"#;
        assert_eq!(reason(fault, &nothing), "fault");
        let cancelled = r#"{"state":"preempted","reason":"cancelled","of":2,"missed":[]}"#;
        assert_eq!(reason(cancelled, &nothing), "cancelled");
        let critical = |s: &mut Session| {
            s.docking_diag("BATTERY_CRITICAL", "", at(200));
        };
        assert_eq!(reason(cancelled, &critical), "low_battery");
        let docking = r#"{"state":"preempted","reason":"docking","of":2,"missed":[]}"#;
        assert_eq!(reason(docking, &nothing), "docking");
    }

    #[test]
    fn mio_patrols_refusals_become_reasons() {
        assert_eq!(robot_refusal("on the dock: undock first"), "docked");
        assert_eq!(
            robot_refusal("navigation_unavailable: Nav2 is not active"),
            "navigation_unavailable"
        );
        assert_eq!(
            robot_refusal("battery critical: not moving"),
            "battery_critical"
        );
    }

    #[test]
    fn a_critical_battery_is_reported_and_holds_every_motion() {
        let mut session = ready();
        let outs = session.docking_diag("BATTERY_CRITICAL", "", at(100));
        assert_eq!(
            events(&outs, "diag.fault")[0]["payload"],
            json!({ "subsystem": "power", "code": "BATTERY_CRITICAL", "severity": "error" })
        );
        let manifest = &events(&outs, "cap.manifest")[0]["payload"]["capabilities"];
        assert_eq!(manifest["driving"]["state"], "unavailable");
        assert_eq!(manifest["robot-health"]["state"], "available");
        assert!(session
            .docking_diag("BATTERY_CRITICAL", "", at(1_100))
            .is_empty());
        let outs = session.inbound(&goto("N1", "nav-1", "g1"), at(1_200));
        assert_eq!(sent(&outs)[0]["payload"]["reason"], "battery_critical");
        let outs = session.inbound(&cmd("dock.start", "D1", "dock-1", json!({})), at(1_300));
        assert_eq!(sent(&outs)[0]["payload"]["reason"], "battery_critical");
        // Charging clears it, and the next low crossing is reported again.
        session.docking_diag("OK", "", at(2_000));
        assert_eq!(
            events(
                &session.docking_diag("BATTERY_LOW", "", at(3_000)),
                "diag.fault"
            )
            .len(),
            1
        );
    }

    #[test]
    fn a_goal_given_up_for_the_battery_says_so() {
        let mut session = ready();
        session.inbound(&goto("N1", "nav-1", "g1"), at(100));
        session.goal_answered("N1", true, at(200));
        session.docking_diag("BATTERY_LOW", "", at(300));
        let outs = session.goal_ended("N1", Ended::Cancelled, at(400));
        assert_eq!(
            events(&outs, "nav.result")[0]["payload"]["reason"],
            "low_battery"
        );
    }

    fn shot(id: &str) -> Value {
        json!({
            "capture_id": id, "pose": [1.5, -1.0, 1.57], "region_id": "living room",
            "t_wall_ms": WALL - 60_000,
            "image": { "bytes": 40_000, "mime": "image/jpeg", "sha256": "ab".repeat(32), "width": 640, "height": 480 },
        })
    }

    #[test]
    fn a_kept_keyframe_is_announced_with_the_shutters_time_and_waits_for_its_receipt() {
        let mut session = welcomed();
        let outs = session.capture(&shot("01CAP"), at(0)).unwrap();
        assert!(
            matches!(&outs[..], [Out::Store(_), Out::Send(_)]),
            "{outs:?}"
        );
        let event = sent(&outs)[0].clone();
        assert_eq!(event["topic"], "obs.capture");
        assert_eq!(
            event["t_wall_ms"],
            WALL - 60_000,
            "when the picture was taken, not when sent"
        );
        assert_eq!(event["payload"]["region_id"], "living room");

        // The picture does not go up while its announcement is unconfirmed.
        let disk = vec!["01CAP".to_owned()];
        assert!(session.uploads(&disk, at(100)).is_empty());
        session.inbound(&receipt(&[&event["msg_id"]]), at(200));
        assert_eq!(
            session.uploads(&disk, at(300)),
            [Out::Upload("01CAP".into())]
        );
        assert!(
            session.uploads(&disk, at(400)).is_empty(),
            "one try at a time"
        );

        // Not yet (a 404, the link gone): tried again, later and later, and the file stays.
        assert!(session.uploaded("01CAP", Some(404), at(500)).is_empty());
        assert!(session.uploads(&disk, at(1_000)).is_empty());
        assert_eq!(session.uploads(&disk, at(1_500)).len(), 1);
        assert!(session.uploaded("01CAP", None, at(1_600)).is_empty());
        assert!(session.uploads(&disk, at(3_000)).is_empty());
        assert_eq!(session.uploads(&disk, at(3_600)).len(), 1);

        // A Brain that keeps saying it never heard of it has lost it: the file goes in the end.
        let mut lost = welcomed();
        let disk = vec!["01LOST".to_owned()];
        let mut dropped = Vec::new();
        for i in 0..UPLOAD_404_GIVE_UP as u64 {
            lost.uploads(&disk, at(i * 100_000));
            dropped = lost.uploaded("01LOST", Some(404), at(i * 100_000 + 1));
        }
        assert_eq!(dropped, [Out::DropPicture("01LOST".into())]);

        // Stored: the file goes.
        assert_eq!(
            session.uploaded("01CAP", Some(201), at(4_000)),
            [Out::DropPicture("01CAP".into())]
        );
    }

    #[test]
    fn a_picture_whose_announcement_a_previous_run_left_waits_and_one_with_none_waiting_goes() {
        let mut first = welcomed();
        let stored = stored(&first.capture(&shot("01OLD"), at(0)).unwrap());
        let mut session = Session::new("heart-01", "tok", regions());
        session.restore(stored);
        let disk = vec!["01OLD".to_owned(), "01DONE".to_owned()];
        assert!(
            session.uploads(&disk, at(0)).is_empty(),
            "no link, no upload"
        );
        let hello = session.connect(at(10));
        welcome(&mut session, &hello, at(20));
        assert_eq!(
            session.uploads(&disk, at(30)),
            [Out::Upload("01DONE".into())]
        );
    }

    #[test]
    fn after_an_outage_the_backlog_drains_a_few_at_a_time_oldest_first() {
        let mut session = welcomed();
        let mut disk: Vec<String> = ["01C", "01A", "01B"].map(String::from).to_vec();
        assert_eq!(
            session.uploads(&disk, at(0)),
            [Out::Upload("01A".into()), Out::Upload("01B".into())]
        );
        assert!(session.uploads(&disk, at(10)).is_empty(), "two in flight");
        session.uploaded("01A", Some(201), at(20));
        disk.retain(|id| id != "01A");
        assert_eq!(session.uploads(&disk, at(30)), [Out::Upload("01C".into())]);
    }

    #[test]
    fn an_outage_is_not_a_brain_that_forgot_the_capture() {
        let mut session = welcomed();
        let disk = vec!["01B".to_owned()];
        let mut t = 0;
        for _ in 0..UPLOAD_404_GIVE_UP + 5 {
            assert_eq!(session.uploads(&disk, at(t)).len(), 1);
            assert!(session.uploaded("01B", None, at(t + 1)).is_empty());
            t += 120_000;
        }
        session.uploads(&disk, at(t));
        assert!(
            session.uploaded("01B", Some(404), at(t + 1)).is_empty(),
            "one 404 after a long outage keeps the picture"
        );
    }

    #[test]
    fn bytes_the_brain_will_never_take_are_dropped_and_a_malformed_capture_is_refused() {
        let mut session = welcomed();
        session.uploads(&["01BAD".to_owned()], at(0));
        assert_eq!(
            session.uploaded("01BAD", Some(409), at(10)),
            [Out::DropPicture("01BAD".into())]
        );
        let mut whole_float = shot("01F");
        whole_float["t_wall_ms"] = json!((WALL - 60_000) as f64);
        whole_float["image"]["width"] = json!(640.0);
        let event = sent(&session.capture(&whole_float, at(0)).unwrap())[0].clone();
        assert_eq!(event["t_wall_ms"], WALL - 60_000, "2.0 is a whole number");
        let mut bad = shot("01X");
        bad["image"]["sha256"] = json!("not-a-hash");
        assert!(session.capture(&bad, at(0)).is_err());
        assert!(session
            .capture(&json!({ "capture_id": "01Y" }), at(0))
            .is_err());
    }

    #[test]
    fn the_bulk_channel_goes_to_the_brains_origin_with_the_links_scheme() {
        let target = |tls, host: &str, port| UploadTarget {
            tls,
            host: host.into(),
            port,
        };
        assert_eq!(
            upload_target("ws://127.0.0.1:8080/ws"),
            Some(target(false, "127.0.0.1", 8080))
        );
        assert_eq!(
            upload_target("ws://brain.local/ws"),
            Some(target(false, "brain.local", 80))
        );
        assert_eq!(
            upload_target("wss://brain.example/ws"),
            Some(target(true, "brain.example", 443))
        );
        assert_eq!(
            upload_target("wss://brain.example:8443"),
            Some(target(true, "brain.example", 8443))
        );
        assert_eq!(
            upload_target("wss://brain.example/ws").unwrap().authority(),
            "brain.example:443"
        );
        assert_eq!(upload_target("http://brain.example/ws"), None);
        assert_eq!(upload_target("ws://brain.example:notaport/ws"), None);
        let head = upload_head("h:1", "01CAP", "tok", "image/jpeg", 42);
        assert!(head.starts_with("PUT /v1/captures/01CAP HTTP/1.1\r\n"));
        assert!(
            head.contains("Authorization: Bearer tok\r\n")
                && head.ends_with("Content-Length: 42\r\nConnection: close\r\n\r\n")
        );
        assert_eq!(http_status(b"HTTP/1.1 201 Created\r\n\r\n"), Some(201));
        assert_eq!(http_status(b"garbage"), None);
    }
}
