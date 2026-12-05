//! mio_gateway — the only node that speaks to the Brain (H3.1).
//!
//! Two halves on two threads. The robot half lives on the ROS executor: it hands Nav2 the goals
//! the Brain asks for and listens to the safety supervisor. The link half has a thread and a
//! runtime of its own: it holds the WebSocket, and everything it decides is `session.rs`. All the
//! two ever exchange is `Robot` one way and `FromRobot` the other.
//!
//! The Brain's address and the token come from the environment, under the names the Fake Heart
//! uses: `BRAIN_URL`, `DEV_TOKEN`, `DEVICE_ID`. The token is not a ROS parameter because anything
//! on the graph can read those. Events wait on disk for the Brain in the `outbox_dir` parameter,
//! by default `$XDG_STATE_HOME/mio_gateway/outbox` (H3.2).

use futures::{SinkExt, StreamExt};
use mio_gateway::outbox::Outbox;
use mio_gateway::session::{Ended, Now, Out, Pose, Robot, Session};
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus};
use ros_env::geometry_msgs::msg::PoseWithCovarianceStamped;
use ros_env::lifecycle_msgs::msg::State;
use ros_env::lifecycle_msgs::srv::{GetState, GetState_Request, GetState_Response};
use ros_env::nav2_msgs::action::{NavigateToPose, NavigateToPose_Goal};
use ros_env::rcl_interfaces::msg::{Parameter, ParameterType, ParameterValue};
use ros_env::rcl_interfaces::srv::{SetParameters, SetParameters_Request};
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::String as Text;
use ros_env::std_srvs::srv::{Trigger, Trigger_Request};
use std::collections::HashMap;
use std::future::Future;
use std::path::PathBuf;
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tokio::sync::mpsc::{unbounded_channel, UnboundedReceiver, UnboundedSender};
use tokio_tungstenite::tungstenite::Message;

/// The supervisor reports once a second. Three missed and it is treated as failed, not as quiet
/// (HEART_SPEC R9). It gets the same three seconds to be heard for the first time: a gateway that
/// has only just started has not found a fault, it has not looked yet.
const SUPERVISOR_SILENT_AFTER: Duration = Duration::from_secs(3);
const SUPERVISOR_SILENT: &str = "SAFETY_SUPERVISOR_NO_DATA";

/// What the robot half tells the link half.
enum FromRobot {
    NavReady(bool),
    VoiceReady(bool),
    GoalAnswered {
        corr_id: String,
        accepted: bool,
    },
    Progress {
        corr_id: String,
        remaining_m: f64,
        remaining_s: f64,
    },
    GoalEnded {
        corr_id: String,
        ended: Ended,
    },
    Pose(Pose),
    Fault(Option<String>),
    DockingReady(bool),
    PatrolReady(bool),
    Battery {
        percentage: f64,
        voltage: f64,
        charging: bool,
    },
    DockState(String),
    DockingDiag {
        message: String,
        last_failure: String,
    },
    DockAnswered {
        corr_id: String,
        ok: bool,
        message: String,
    },
    PatrolState(String),
    PatrolAnswered {
        corr_id: String,
        ok: bool,
        message: String,
    },
}

/// What the robot half remembers between callbacks.
struct Watch {
    heard: Option<Instant>,        // when the supervisor last reported
    reported: Option<String>,      // the fault it reported, if any
    fault: Option<Option<String>>, // what the link was last told
    voice_ready: Option<bool>,
    patrol_ready: Option<bool>,
}

fn now(start: Instant) -> Now {
    Now {
        mono: start.elapsed(),
        wall_ms: SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |since| since.as_millis() as u64),
    }
}

/// `{"kitchen": [x, y, yaw], ...}` in the map frame. A file that is missing or malformed means
/// no named places, said once in the log — never a guess.
fn regions(path: &str, logger: &Logger) -> HashMap<String, Pose> {
    if path.is_empty() {
        return HashMap::new();
    }
    let parsed = std::fs::read(path)
        .map_err(|e| e.to_string())
        .and_then(|raw| {
            serde_json::from_slice::<HashMap<String, Pose>>(&raw).map_err(|e| e.to_string())
        });
    match parsed {
        Ok(regions) => regions,
        Err(e) => {
            log_error!(logger, "no named places: could not read {path}: {e}");
            HashMap::new()
        }
    }
}

/// Where events wait for the Brain: the robot's state, apart from the source and the build.
fn default_outbox_dir() -> String {
    state_path("mio_gateway/outbox")
}

fn state_path(name: &str) -> String {
    std::env::var("XDG_STATE_HOME")
        .map(PathBuf::from)
        .or_else(|_| std::env::var("HOME").map(|home| PathBuf::from(home).join(".local/state")))
        .map(|base| base.join(name).display().to_string())
        .unwrap_or_default()
}

/// Where the robot keeps its copy of the next 72 h of reminders (`schedule_file`), set once at start.
static SCHEDULE_FILE: OnceLock<PathBuf> = OnceLock::new();

/// Written whole and renamed into place, so power lost mid-write leaves the last schedule, not half.
fn save_schedule(state: &serde_json::Value) -> std::io::Result<()> {
    let Some(path) = SCHEDULE_FILE.get() else {
        return Ok(());
    };
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let tmp = path.with_extension("tmp");
    let mut file = std::fs::File::create(&tmp)?;
    std::io::Write::write_all(&mut file, state.to_string().as_bytes())?;
    file.sync_all()?; // on the card before the rename, or power loss can leave an empty file
    std::fs::rename(tmp, path)
}

/// Keeps the files in step with the session. A disk that fails costs durability, not the link:
/// the event is still in memory and still sent — less capable, not broken.
/// ponytail: blocking writes on the link's thread, a few ms each on an SD card; the robot half
/// runs on its own thread and never waits for them.
fn keep(outbox: &mut Option<Outbox>, out: &Out, logger: &Logger) {
    match out {
        Out::Store(event) => {
            if let Some(Err(e)) = outbox.as_mut().map(|disk| disk.put(event)) {
                log_error!(
                    logger,
                    "an event is not on disk, so a restart would lose it: {e}"
                );
            }
        }
        Out::Forget { msg_ids, confirmed } => {
            if !confirmed {
                log_error!(
                    logger,
                    "the outbox is full: dropped the oldest event ({}) unconfirmed",
                    msg_ids.join(", ")
                );
            }
            for id in msg_ids {
                if let Some(Err(e)) = outbox.as_mut().map(|disk| disk.remove(id)) {
                    log_warn!(logger, "could not delete confirmed event {id}: {e}");
                }
            }
        }
        Out::Schedule(state) => {
            if let Err(e) = save_schedule(state) {
                log_error!(
                    logger,
                    "the reminder schedule is not on disk, so a restart would lose it: {e}"
                );
            }
        }
        _ => {}
    }
}

fn main() -> Result<(), RclrsError> {
    let start = Instant::now();
    let mut executor = Context::default_from_env()?.create_basic_executor();
    let node = executor.create_node("mio_gateway")?;
    let logger = node.logger().clone();

    let url = std::env::var("BRAIN_URL").unwrap_or_else(|_| "ws://127.0.0.1:8080/ws".into());
    let device_id = std::env::var("DEVICE_ID").unwrap_or_else(|_| "heart-01".into());
    let Ok(token) = std::env::var("DEV_TOKEN") else {
        // No default: a token compiled into the robot is not a secret.
        log_fatal!(
            &logger,
            "DEV_TOKEN is not set: the Brain would refuse this Heart"
        );
        std::process::exit(1);
    };
    let regions_file: Arc<str> = node
        .declare_parameter("regions_file")
        .default("".into())
        .read_only()?
        .get();
    let places = regions(&regions_file, &logger);
    let outbox_dir: Arc<str> = node
        .declare_parameter("outbox_dir")
        .default(default_outbox_dir().into())
        .read_only()?
        .get();
    let schedule_file: Arc<str> = node
        .declare_parameter("schedule_file")
        .default(state_path("mio_gateway/schedule.json").into())
        .read_only()?
        .get();
    log_info!(
        &logger,
        "dialling {url} as {device_id}, with {} named place(s)",
        places.len()
    );

    let (to_robot, mut for_robot) = unbounded_channel::<Robot>();
    let (to_link, from_robot) = unbounded_channel::<FromRobot>();

    // ---- the link half ------------------------------------------------------------------------
    let mut session = Session::new(&device_id, &token, places);
    // The reminders this robot was holding when it stopped: it fires them with or without a Brain.
    let _ = SCHEDULE_FILE.set(PathBuf::from(&*schedule_file));
    match std::fs::read(&*schedule_file).map(|bytes| serde_json::from_slice(&bytes)) {
        Ok(Ok(saved)) => {
            session.restore_schedule(&saved);
            log_info!(&logger, "reminders restored from {schedule_file}");
        }
        Ok(Err(e)) => log_warn!(&logger, "unreadable schedule at {schedule_file}: {e}"),
        Err(_) => log_info!(&logger, "no saved reminders at {schedule_file} yet"),
    }
    let outbox = match Outbox::open(&*outbox_dir) {
        Ok(opened) => {
            for bad in &opened.unreadable {
                log_error!(&logger, "not an event, moved aside: {}", bad.display());
            }
            log_info!(
                &logger,
                "outbox at {outbox_dir}: {} event(s) still waiting for the Brain",
                opened.waiting.len()
            );
            session.restore(opened.waiting);
            Some(opened.outbox)
        }
        Err(e) => {
            log_error!(
                &logger,
                "no outbox at '{outbox_dir}' ({e}): events wait in memory only, and a restart loses them"
            );
            None
        }
    };
    let link_logger = logger.clone();
    std::thread::spawn(move || {
        tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("a runtime for the link")
            .block_on(link(
                url,
                session,
                outbox,
                start,
                to_robot,
                from_robot,
                link_logger,
            ));
    });

    // ---- the robot half -----------------------------------------------------------------------
    let navigate = node.create_action_client::<NavigateToPose>("navigate_to_pose")?;
    let worker = node.create_worker(Watch {
        heard: None,
        reported: None,
        fault: None,
        voice_ready: None,
        patrol_ready: None,
    });

    let tx = to_link.clone();
    let _health = worker.create_subscription(
        "/diagnostics",
        move |watch: &mut Watch, report: DiagnosticArray| {
            for status in &report.status {
                if status.name == "mio_safety_supervisor" {
                    watch.heard = Some(Instant::now());
                    watch.reported =
                        (status.level != DiagnosticStatus::OK).then(|| status.message.clone());
                } else if status.name == "mio_docking" {
                    let value = |key: &str| {
                        let found = status.values.iter().find(|v| v.key == key);
                        found.map(|v| v.value.clone()).unwrap_or_default()
                    };
                    let _ = tx.send(FromRobot::DockingDiag {
                        message: status.message.clone(),
                        last_failure: value("last_failure"),
                    });
                }
            }
        },
    )?;

    // mio_docking's nodes: mio_power docks (with its ladder, and on its own at low battery),
    // mio_patrol walks a route. Their latched states are all the gateway needs to report runs.
    let latched = || QoSProfile::default().keep_last(1).transient_local();
    let tx = to_link.clone();
    let _battery = node.create_subscription("battery_state", move |b: BatteryState| {
        let charging = b.power_supply_status == BatteryState::POWER_SUPPLY_STATUS_CHARGING
            || b.power_supply_status == BatteryState::POWER_SUPPLY_STATUS_FULL;
        let _ = tx.send(FromRobot::Battery {
            percentage: b.percentage as f64 * 100.0,
            voltage: b.voltage as f64,
            charging,
        });
    })?;
    let (tx, log) = (to_link.clone(), logger.clone());
    let _dock_state =
        node.create_subscription("/mio/dock/state".qos(latched()), move |m: Text| {
            log_info!(&log, "dock: {}", m.data);
            let _ = tx.send(FromRobot::DockState(m.data));
        })?;
    let (tx, log) = (to_link.clone(), logger.clone());
    let _patrol_state =
        node.create_subscription("/mio/patrol/state".qos(latched()), move |m: Text| {
            log_info!(&log, "patrol: {}", m.data);
            let _ = tx.send(FromRobot::PatrolState(m.data));
        })?;
    let dock = node.create_client::<Trigger>("/mio/dock")?;
    let undock = node.create_client::<Trigger>("/mio/undock")?;
    let patrol_start = node.create_client::<Trigger>("/mio/patrol/start")?;
    let patrol_stop = node.create_client::<Trigger>("/mio/patrol/stop")?;
    let patrol_route = node.create_client::<SetParameters>("/mio_patrol/set_parameters")?;
    // An action server exists from the moment its node does; it takes goals only once the node is
    // active. So "ready" is the lifecycle state, not the server being there.
    let navigator = node.create_client::<GetState>("/bt_navigator/get_state")?;
    let docking_server = node.create_client::<GetState>("/docking_server/get_state")?;

    // What the robot says aloud: a reminder due, or the Brain's `voice.speak`. The speaker
    // (`mio_voice`'s `mio_say`) speaks it; the voice counts as there only while one is subscribed.
    let say = node.create_publisher::<Text>("mio/say")?;
    let (tx, client, speaker) = (to_link.clone(), navigate.clone(), say.clone());
    let (docker, patroller) = (dock.clone(), patrol_start.clone());
    let (navigator, docking_server) = (navigator.clone(), docking_server.clone());
    let _watchdog =
        worker.create_timer_repeating(Duration::from_millis(500), move |watch: &mut Watch| {
            let silent = watch.heard.unwrap_or(start).elapsed() > SUPERVISOR_SILENT_AFTER;
            let fault = if silent {
                Some(SUPERVISOR_SILENT.to_owned())
            } else {
                watch.reported.clone()
            };
            if watch.fault.as_ref() != Some(&fault) {
                watch.fault = Some(fault.clone());
                let _ = tx.send(FromRobot::Fault(fault));
            }
            // The session sends a manifest only when it changes, so these say it every tick.
            let nav_up = client.server_is_available().unwrap_or(false);
            when_active(&navigator, nav_up, &tx, FromRobot::NavReady);
            let voice = speaker.get_subscription_count().unwrap_or(0) > 0;
            if watch.voice_ready != Some(voice) {
                watch.voice_ready = Some(voice);
                let _ = tx.send(FromRobot::VoiceReady(voice));
            }
            let docking_up = docker.service_is_ready().unwrap_or(false);
            when_active(&docking_server, docking_up, &tx, FromRobot::DockingReady);
            let patrol = patroller.service_is_ready().unwrap_or(false);
            if watch.patrol_ready != Some(patrol) {
                watch.patrol_ready = Some(patrol);
                let _ = tx.send(FromRobot::PatrolReady(patrol));
            }
        })?;

    // AMCL latches its last estimate, so this is known from the moment the robot is localised.
    let tx = to_link.clone();
    let _pose = node.create_subscription(
        "amcl_pose".qos(QoSProfile::default().transient_local()),
        move |estimate: PoseWithCovarianceStamped| {
            let (p, q) = (
                &estimate.pose.pose.position,
                &estimate.pose.pose.orientation,
            );
            let _ = tx.send(FromRobot::Pose((p.x, p.y, 2.0 * q.z.atan2(q.w))));
        },
    )?;

    let say_logger = logger.clone();
    let (tx, commands) = (to_link, executor.commands().clone());
    // `run` keeps going whether or not the promise is kept; the names are only to say so.
    let _robot = executor.commands().run(async move {
        // The goal Nav2 is running for us, and the handle that cancels it.
        let mut running = None;
        while let Some(command) = for_robot.recv().await {
            match command {
                Robot::Goto {
                    corr_id,
                    pose: (x, y, yaw),
                } => {
                    let mut goal = NavigateToPose_Goal::default();
                    // No stamp: zero means "wherever the map frame is now". A stamp from this
                    // node would be a time Nav2's transforms have not reached yet whenever the
                    // two disagree about the time, as they do in simulation.
                    goal.pose.header.frame_id = "map".into();
                    goal.pose.pose.position.x = x;
                    goal.pose.pose.position.y = y;
                    goal.pose.pose.orientation.z = (yaw / 2.0).sin();
                    goal.pose.pose.orientation.w = (yaw / 2.0).cos();
                    let accepted = navigate.request_goal(goal).await;
                    let _ = tx.send(FromRobot::GoalAnswered {
                        corr_id: corr_id.clone(),
                        accepted: accepted.is_some(),
                    });
                    let Some(goal) = accepted else { continue };
                    running = Some((corr_id.clone(), goal.cancellation.clone()));
                    let tx = tx.clone();
                    let _goal = commands.run(async move {
                        let mut events = goal.stream();
                        while let Some(event) = events.next().await {
                            let report = match event {
                                GoalEvent::Feedback(f) => {
                                    let p = &f.current_pose.pose;
                                    let yaw = 2.0 * p.orientation.z.atan2(p.orientation.w);
                                    let _ =
                                        tx.send(FromRobot::Pose((p.position.x, p.position.y, yaw)));
                                    let eta = &f.estimated_time_remaining;
                                    FromRobot::Progress {
                                        corr_id: corr_id.clone(),
                                        remaining_m: f.distance_remaining.into(),
                                        remaining_s: eta.sec as f64 + eta.nanosec as f64 / 1e9,
                                    }
                                }
                                GoalEvent::Result((status, _)) => FromRobot::GoalEnded {
                                    corr_id: corr_id.clone(),
                                    ended: match status {
                                        GoalStatusCode::Succeeded => Ended::Succeeded,
                                        GoalStatusCode::Cancelled => Ended::Cancelled,
                                        _ => Ended::Aborted,
                                    },
                                },
                                GoalEvent::Status(_) => continue,
                            };
                            let over = matches!(report, FromRobot::GoalEnded { .. });
                            let _ = tx.send(report);
                            if over {
                                break;
                            }
                        }
                    });
                }
                Robot::Cancel { corr_id } => {
                    if let Some((_, cancellation)) = running.take_if(|(id, _)| *id == corr_id) {
                        let _ = cancellation.cancel().await;
                    }
                }
                // Each call runs on its own, so a service that never answers holds up nothing
                // else; the session refuses the command after ANSWER_WITHIN.
                Robot::Dock { ref corr_id } | Robot::Undock { ref corr_id } => {
                    let service = if matches!(command, Robot::Dock { .. }) {
                        dock.clone()
                    } else {
                        undock.clone()
                    };
                    let (tx, corr_id) = (tx.clone(), corr_id.clone());
                    let _call = commands.run(async move {
                        let (ok, message) = trigger(&service).await;
                        let _ = tx.send(FromRobot::DockAnswered {
                            corr_id,
                            ok,
                            message,
                        });
                    });
                }
                Robot::Patrol { corr_id, route } => {
                    let (start, stop, set) = (
                        patrol_start.clone(),
                        patrol_stop.clone(),
                        patrol_route.clone(),
                    );
                    let tx = tx.clone();
                    let _call = commands.run(async move {
                        // Whatever is running ends first: a second start replaces it (protocol #29).
                        trigger(&stop).await;
                        let (ok, message) = match set_route(&set, route).await {
                            Err(why) => (false, why),
                            Ok(()) => trigger(&start).await,
                        };
                        let _ = tx.send(FromRobot::PatrolAnswered {
                            corr_id,
                            ok,
                            message,
                        });
                    });
                }
                Robot::StopPatrol => {
                    let stop = patrol_stop.clone();
                    let _call = commands.run(async move { trigger(&stop).await });
                }
                Robot::Say { text } => {
                    log_info!(&say_logger, "saying: \"{text}\"");
                    if let Err(e) = say.publish(Text { data: text }) {
                        log_error!(&say_logger, "could not publish on /mio/say: {e}");
                    }
                }
            }
        }
    });

    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

/// Says `ready(true)` once the lifecycle node behind `state` is active and `up` holds too, and
/// `ready(false)` otherwise. A node that has gone away says false at once, not after a call.
fn when_active(
    state: &Client<GetState>,
    up: bool,
    tx: &UnboundedSender<FromRobot>,
    ready: fn(bool) -> FromRobot,
) {
    if !up || !state.service_is_ready().unwrap_or(false) {
        let _ = tx.send(ready(false));
        return;
    }
    let answer = tx.clone();
    let asked = state.call_then(&GetState_Request::default(), move |r: GetState_Response| {
        let _ = answer.send(ready(r.current_state.id == State::PRIMARY_STATE_ACTIVE));
    });
    if asked.is_err() {
        let _ = tx.send(ready(false));
    }
}

/// Calls a std_srvs/Trigger: whether it said yes, and its message. Whether the service is there is
/// the watchdog's to check; a call nobody answers is refused by the session after ANSWER_WITHIN.
async fn trigger(client: &Client<Trigger>) -> (bool, String) {
    let Ok(promise) = client.call(&Trigger_Request::default()) else {
        return (false, "could not call the service".into());
    };
    match promise.await {
        Ok(response) => {
            let response: ros_env::std_srvs::srv::Trigger_Response = response;
            (response.success, response.message)
        }
        Err(_) => (false, "no answer".into()),
    }
}

/// Sets mio_patrol's `route` parameter, the list of place names it walks on its next start.
async fn set_route(client: &Client<SetParameters>, route: Vec<String>) -> Result<(), String> {
    let value = ParameterValue {
        type_: ParameterType::PARAMETER_STRING_ARRAY,
        string_array_value: route,
        ..Default::default()
    };
    let request = SetParameters_Request {
        parameters: vec![Parameter {
            name: "route".into(),
            value,
        }],
    };
    let promise = client.call(&request).map_err(|e| e.to_string())?;
    let response: ros_env::rcl_interfaces::srv::SetParameters_Response =
        promise.await.map_err(|_| "no answer".to_string())?;
    match response.results.first() {
        Some(result) if result.successful => Ok(()),
        Some(result) => Err(result.reason.clone()),
        None => Err("no answer".into()),
    }
}

/// What the robot said, as the session hears it.
fn heard(session: &mut Session, event: FromRobot, now: Now) -> Vec<Out> {
    match event {
        FromRobot::NavReady(ready) => session.nav_ready(ready, now),
        FromRobot::VoiceReady(ready) => session.voice_ready(ready, now),
        FromRobot::GoalAnswered { corr_id, accepted } => {
            session.goal_answered(&corr_id, accepted, now)
        }
        FromRobot::Progress {
            corr_id,
            remaining_m,
            remaining_s,
        } => session.progress(&corr_id, remaining_m, remaining_s, now),
        FromRobot::GoalEnded { corr_id, ended } => session.goal_ended(&corr_id, ended, now),
        FromRobot::Pose(pose) => {
            session.pose(pose);
            Vec::new()
        }
        FromRobot::Fault(fault) => session.fault(fault, now),
        FromRobot::DockingReady(ready) => session.docking_ready(ready, now),
        FromRobot::PatrolReady(ready) => session.patrol_ready(ready, now),
        FromRobot::Battery {
            percentage,
            voltage,
            charging,
        } => session.battery(percentage, voltage, charging, now),
        FromRobot::DockState(state) => session.dock_state(&state, now),
        FromRobot::DockingDiag {
            message,
            last_failure,
        } => session.docking_diag(&message, &last_failure, now),
        FromRobot::DockAnswered {
            corr_id,
            ok,
            message,
        } => session.dock_answered(&corr_id, ok, &message, now),
        FromRobot::PatrolState(raw) => session.patrol_state(&raw, now),
        FromRobot::PatrolAnswered {
            corr_id,
            ok,
            message,
        } => session.patrol_answered(&corr_id, ok, &message, now),
    }
}

/// Dials the Brain, for ever: Heart dials out and the Brain never dials (ENVELOPE §8). Between
/// attempts the wait grows by half each time to 10 s, with jitter, so that everything that dropped
/// when the router rebooted does not come back in the same instant.
async fn link(
    url: String,
    mut session: Session,
    mut outbox: Option<Outbox>,
    start: Instant,
    to_robot: UnboundedSender<Robot>,
    mut from_robot: UnboundedReceiver<FromRobot>,
    logger: Logger,
) {
    let mut wait = Duration::from_secs(1);
    loop {
        let dial = tokio_tungstenite::connect_async(url.as_str());
        let dialled = offline(
            dial,
            &mut session,
            &mut outbox,
            start,
            &to_robot,
            &mut from_robot,
            &logger,
        )
        .await;
        match dialled {
            Err(e) => log_warn!(&logger, "the Brain is not reachable at {url}: {e}"),
            Ok((socket, _)) => {
                let why = talk(
                    socket,
                    &mut session,
                    &mut outbox,
                    start,
                    &to_robot,
                    &mut from_robot,
                    &logger,
                )
                .await;
                if session.welcomed() {
                    wait = Duration::from_secs(1);
                }
                session.disconnected();
                log_warn!(&logger, "link to the Brain closed: {why}");
            }
        }
        // Somewhere in [0.5, 1.5) of the wait. A ULID's random half is randomness already here.
        let jitter = 0.5 + (ulid::Ulid::new().random() % 1000) as f64 / 1000.0;
        let pause = tokio::time::sleep(wait.mul_f64(jitter));
        wait = (wait.mul_f64(1.5)).min(Duration::from_secs(10));
        offline(
            pause,
            &mut session,
            &mut outbox,
            start,
            &to_robot,
            &mut from_robot,
            &logger,
        )
        .await;
    }
}

/// Waits for `until` with no link. The robot does not stop for an outage: what it says still
/// changes what is known, an event — a goal that ends, a fault, a reminder announced — goes on disk
/// for the next link, and its own clock keeps firing reminders, even while a dial hangs.
async fn offline<F: Future>(
    until: F,
    session: &mut Session,
    outbox: &mut Option<Outbox>,
    start: Instant,
    to_robot: &UnboundedSender<Robot>,
    from_robot: &mut UnboundedReceiver<FromRobot>,
    logger: &Logger,
) -> F::Output {
    tokio::pin!(until);
    let mut every_second = tokio::time::interval(Duration::from_secs(1));
    loop {
        let outs = tokio::select! {
            done = &mut until => return done,
            _ = every_second.tick() => session.clock(now(start)),
            Some(event) = from_robot.recv() => heard(session, event, now(start)),
        };
        for out in outs {
            match out {
                Out::Robot(command) => {
                    let _ = to_robot.send(command);
                }
                out => keep(outbox, &out, logger),
            }
        }
    }
}

/// One connection, from hello to whatever ends it. Returns why it ended.
async fn talk<S>(
    socket: tokio_tungstenite::WebSocketStream<S>,
    session: &mut Session,
    outbox: &mut Option<Outbox>,
    start: Instant,
    to_robot: &UnboundedSender<Robot>,
    from_robot: &mut UnboundedReceiver<FromRobot>,
    logger: &Logger,
) -> String
where
    S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin,
{
    let (mut write, mut read) = socket.split();
    let hello = session.connect(now(start)).to_string();
    if let Err(e) = write.send(Message::Text(hello.into())).await {
        return format!("could not send sys.hello: {e}");
    }
    let mut every_second = tokio::time::interval(Duration::from_secs(1));
    let mut welcomed = false;
    loop {
        let outs = tokio::select! {
            message = read.next() => match message {
                Some(Ok(Message::Text(text))) => session.inbound(text.as_bytes(), now(start)),
                Some(Ok(Message::Binary(bytes))) => session.inbound(&bytes, now(start)),
                Some(Ok(Message::Close(_))) | None => return "the Brain closed it".into(),
                Some(Ok(_)) => continue,
                Some(Err(e)) => return format!("socket error: {e}"),
            },
            // The clock first: a reminder due in the second the link dies is still said.
            _ = every_second.tick() => {
                let mut outs = session.clock(now(start));
                outs.extend(session.tick(now(start)));
                outs
            }
            Some(event) = from_robot.recv() => heard(session, event, now(start)),
        };
        if session.welcomed() && !welcomed {
            welcomed = true;
            log_info!(logger, "the Brain let us in");
        }
        // Everything off the wire first: on disk before it is on the wire, and nothing lost to a
        // Close or a failed send that comes earlier in the list.
        let mut wire = Vec::new();
        for out in outs {
            match out {
                Out::Send(_) | Out::Close(_) => wire.push(out),
                Out::Robot(command) => {
                    let _ = to_robot.send(command);
                }
                out => keep(outbox, &out, logger),
            }
        }
        for out in wire {
            match out {
                Out::Send(envelope) => {
                    if let Err(e) = write.send(Message::Text(envelope.to_string().into())).await {
                        return format!("could not send: {e}");
                    }
                }
                Out::Close(why) => {
                    let _ = write.close().await;
                    return why;
                }
                _ => unreachable!(),
            }
        }
    }
}
