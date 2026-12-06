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
//! by default `$XDG_STATE_HOME/mio_gateway/outbox` (H3.2). Pictures `mio_perception` kept wait in
//! `capture_dir` until the Brain has them (B0.7, HEART_DECISIONS 46).
//!
//! The live view (SIM.H7): the gateway never touches a picture. It hands the ticket of a
//! `view.grant` to the stream node (`mio_media`) over the `mio/view/grant` service, and tells the
//! Brain where the stream is: `http://<view_host>:<port>/view`. `view_host` defaults to the address
//! this robot reaches the Brain from, which is its LAN address when the Brain is on the LAN; when
//! that is loopback (the Brain on the robot's own machine) a phone could not use it, so grants are
//! refused with `no_lan_address` until `view_host` is set. Each grant carries the key the stream
//! node wrote to `view_grant_key_file`, read afresh so a restarted stream is picked up: the
//! service is open to the whole ROS graph, the file only to this user (HEART_DECISIONS 54).

use futures::{SinkExt, StreamExt};
use mio_gateway::outbox::Outbox;
use mio_gateway::session::{
    http_status, upload_head, upload_target, Ended, Now, Out, Pose, Robot, Session, UploadTarget,
};
use rclrs::*;
use ros_env::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus};
use ros_env::geometry_msgs::msg::PoseWithCovarianceStamped;
use ros_env::lifecycle_msgs::msg::State;
use ros_env::lifecycle_msgs::srv::{GetState, GetState_Request, GetState_Response};
use ros_env::mio_msgs::srv::{GrantView, GrantView_Request, GrantView_Response};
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
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};
use tokio::sync::mpsc::{unbounded_channel, UnboundedReceiver, UnboundedSender};
use tokio_rustls::rustls::pki_types::ServerName;
use tokio_rustls::rustls::{ClientConfig, RootCertStore};
use tokio_rustls::TlsConnector;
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
    ViewReady(bool),
    ViewGranted {
        corr_id: String,
        answer: Result<u16, String>,
    },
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
    /// A keyframe `mio_perception` kept, as it published it on `/mio/capture`.
    Capture(serde_json::Value),
    /// What the Brain answered to a picture's PUT; `None` if it never answered.
    Uploaded {
        capture_id: String,
        status: Option<u16>,
    },
}

/// What the robot half remembers between callbacks.
struct Watch {
    heard: Option<Instant>,        // when the supervisor last reported
    reported: Option<String>,      // the fault it reported, if any
    fault: Option<Option<String>>, // what the link was last told
    voice_ready: Option<bool>,
    patrol_ready: Option<bool>,
    view_ready: Option<bool>,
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

/// Where kept pictures wait, and how they reach the Brain. Set once at start.
struct Pictures {
    dir: PathBuf,
    target: Option<UploadTarget>,
    token: String,
    to_link: UnboundedSender<FromRobot>,
}

static PICTURES: OnceLock<Pictures> = OnceLock::new();

/// The capture ids with a picture still on the robot.
fn waiting_pictures() -> Vec<String> {
    let Some(pictures) = PICTURES.get() else {
        return Vec::new();
    };
    std::fs::read_dir(&pictures.dir)
        .map(|entries| {
            entries
                .filter_map(|e| e.ok()?.file_name().into_string().ok())
                .filter_map(|name| {
                    let (id, ext) = name.rsplit_once('.')?;
                    ["jpg", "png", "webp"].contains(&ext).then(|| id.to_owned())
                })
                .collect()
        })
        .unwrap_or_default()
}

fn picture_file(dir: &std::path::Path, capture_id: &str) -> Option<(PathBuf, &'static str)> {
    [
        ("jpg", "image/jpeg"),
        ("png", "image/png"),
        ("webp", "image/webp"),
    ]
    .into_iter()
    .map(|(ext, mime)| (dir.join(format!("{capture_id}.{ext}")), mime))
    .find(|(path, _)| path.exists())
}

/// One PUT of one picture over the bulk channel, off the link's loop: a picture never holds up a
/// command (B0.7). `https` when the link is `wss`; the file is streamed, never read whole.
async fn put_picture(capture_id: &str) -> Option<u16> {
    let pictures = PICTURES.get()?;
    let target = pictures.target.as_ref()?;
    let (path, mime) = picture_file(&pictures.dir, capture_id)?;
    let exchange = async {
        let file = tokio::fs::File::open(path).await.ok()?;
        let length = file.metadata().await.ok()?.len();
        let head = upload_head(
            &target.authority(),
            capture_id,
            &pictures.token,
            mime,
            length,
        );
        let tcp = tokio::net::TcpStream::connect((target.host.as_str(), target.port))
            .await
            .ok()?;
        if target.tls {
            let name = ServerName::try_from(target.host.clone()).ok()?;
            send_picture(tls().connect(name, tcp).await.ok()?, head, file).await
        } else {
            send_picture(tcp, head, file).await
        }
    };
    tokio::time::timeout(Duration::from_secs(30), exchange)
        .await
        .ok()
        .flatten()
}

async fn send_picture<S: AsyncRead + AsyncWrite + Unpin>(
    mut stream: S,
    head: String,
    mut file: tokio::fs::File,
) -> Option<u16> {
    stream.write_all(head.as_bytes()).await.ok()?;
    tokio::io::copy(&mut file, &mut stream).await.ok()?;
    stream.flush().await.ok()?;
    let mut response = Vec::new();
    // A server that closes without TLS close_notify ends this in an error; what it said still counts.
    let _ = stream.read_to_end(&mut response).await;
    http_status(&response)
}

/// TLS for the bulk channel, trusting the same roots as the link (Mozilla's, via webpki-roots).
fn tls() -> TlsConnector {
    static CONNECTOR: OnceLock<TlsConnector> = OnceLock::new();
    CONNECTOR
        .get_or_init(|| {
            let roots = RootCertStore {
                roots: webpki_roots::TLS_SERVER_ROOTS.to_vec(),
            };
            let config = ClientConfig::builder()
                .with_root_certificates(roots)
                .with_no_client_auth();
            TlsConnector::from(Arc::new(config))
        })
        .clone()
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
        Out::Upload(capture_id) => {
            let capture_id = capture_id.clone();
            tokio::spawn(async move {
                let status = put_picture(&capture_id).await;
                if let Some(pictures) = PICTURES.get() {
                    let _ = pictures
                        .to_link
                        .send(FromRobot::Uploaded { capture_id, status });
                }
            });
        }
        Out::DropPicture(capture_id) => {
            let file = PICTURES
                .get()
                .and_then(|p| picture_file(&p.dir, capture_id));
            if let Some(Err(e)) = file.map(|(path, _)| std::fs::remove_file(path)) {
                log_warn!(logger, "could not delete the picture of {capture_id}: {e}");
            } else {
                log_info!(
                    logger,
                    "picture of {capture_id} is with the Brain: deleted here"
                );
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
    let capture_dir: Arc<str> = node
        .declare_parameter("capture_dir")
        .default(state_path("mio/captures").into())
        .read_only()?
        .get();
    let view_host: Arc<str> = node
        .declare_parameter("view_host")
        .default("".into())
        .read_only()?
        .get();
    let view_key_file: Arc<str> = node
        .declare_parameter("view_grant_key_file")
        .default(state_path("mio_media/view_grant.key").into())
        .read_only()?
        .get();
    log_info!(
        &logger,
        "dialling {url} as {device_id}, with {} named place(s)",
        places.len()
    );

    let (to_robot, mut for_robot) = unbounded_channel::<Robot>();
    let (to_link, from_robot) = unbounded_channel::<FromRobot>();
    let target = upload_target(&url);
    match &target {
        None => log_error!(&logger, "pictures cannot be uploaded to {url}: not a ws:// or wss:// address"),
        Some(t) if !t.tls => log_warn!(
            &logger,
            "the link and picture uploads are plain ws/http: the token is readable on this network, use wss:// off the home LAN"
        ),
        Some(_) => {}
    }
    let _ = PICTURES.set(Pictures {
        dir: PathBuf::from(&*capture_dir),
        target,
        token: token.clone(),
        to_link: to_link.clone(),
    });

    // ---- the link half ------------------------------------------------------------------------
    let mut session = Session::new(&device_id, &token, places);
    session.configure_view_host(&view_host);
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
        view_ready: None,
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
    // The camera stream takes tickets here; it counts as up while the service is.
    let grant = node.create_client::<GrantView>("mio/view/grant")?;
    let (tx, client, speaker, stream) = (
        to_link.clone(),
        navigate.clone(),
        say.clone(),
        grant.clone(),
    );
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
            let view = stream.service_is_ready().unwrap_or(false);
            if watch.view_ready != Some(view) {
                watch.view_ready = Some(view);
                let _ = tx.send(FromRobot::ViewReady(view));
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

    // Keyframes `mio_perception` kept (H7.2): each becomes an `obs.capture`, its picture uploaded
    // once the Brain confirms it.
    let tx = to_link.clone();
    let _captures = node.create_subscription("mio/capture", move |shot: Text| {
        if let Ok(shot) = serde_json::from_str(&shot.data) {
            let _ = tx.send(FromRobot::Capture(shot));
        }
    })?;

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
                Robot::GrantView {
                    corr_id,
                    ticket,
                    app_id,
                    expires_at,
                } => {
                    // Its own task: a stream that dies mid-call must not hold up the next goal.
                    // The session refuses the grant itself if no answer comes.
                    let secret = match std::fs::read_to_string(&*view_key_file) {
                        Ok(key) => key.trim().to_owned(),
                        Err(e) => {
                            log_error!(&say_logger, "no grant key at {view_key_file}: {e}");
                            String::new() // the stream refuses it, and the app hears why
                        }
                    };
                    let request = GrantView_Request {
                        secret,
                        ticket,
                        app_id: app_id.clone(),
                        expires_at_ms: expires_at as i64,
                    };
                    let (tx, logger) = (tx.clone(), say_logger.clone());
                    let answer = grant.call::<_, GrantView_Response>(&request);
                    let _view = commands.run(async move {
                        let answer = match answer {
                            Err(e) => Err(format!("{e}")),
                            Ok(promise) => promise.await.map_err(|e| format!("{e}")),
                        };
                        let answer = match answer {
                            Ok(reply) if reply.accepted => Ok(reply.port),
                            Ok(reply) => Err(reply.reason),
                            Err(e) => {
                                log_error!(&logger, "the camera stream did not answer: {e}");
                                Err("camera_unavailable".into())
                            }
                        };
                        // The app's id, never the ticket.
                        log_info!(&logger, "view for {app_id}: {answer:?}");
                        let _ = tx.send(FromRobot::ViewGranted { corr_id, answer });
                    });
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
fn heard(session: &mut Session, event: FromRobot, now: Now, logger: &Logger) -> Vec<Out> {
    match event {
        FromRobot::NavReady(ready) => session.nav_ready(ready, now),
        FromRobot::VoiceReady(ready) => session.voice_ready(ready, now),
        FromRobot::ViewReady(ready) => session.view_ready(ready, now),
        FromRobot::ViewGranted { corr_id, answer } => session.view_granted(&corr_id, answer, now),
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
        FromRobot::Capture(shot) => session.capture(&shot, now).unwrap_or_else(|e| {
            log_error!(logger, "a capture the Brain would refuse was dropped: {e}");
            Vec::new()
        }),
        FromRobot::Uploaded { capture_id, status } => {
            if !matches!(status, Some(200 | 201)) {
                log_warn!(logger, "upload of {capture_id}: {status:?}");
            }
            session.uploaded(&capture_id, status, now)
        }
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
                // Where the app will find the stream: configured, or the address this link left
                // from — the robot's own side of the route to the Brain, worked out per link
                // because DHCP can move it.
                let local = match socket.get_ref() {
                    tokio_tungstenite::MaybeTlsStream::Plain(tcp) => tcp.local_addr().ok(),
                    _ => None,
                };
                if !session.link_from(local.map(|a| a.ip())) {
                    log_warn!(
                        &logger,
                        "no address a phone can reach the live view on (the Brain is reached \
                         over {local:?}): set view_host to the robot's LAN address"
                    );
                }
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
            Some(event) = from_robot.recv() => heard(session, event, now(start), logger),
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
                outs.extend(session.uploads(&waiting_pictures(), now(start)));
                outs
            }
            Some(event) = from_robot.recv() => heard(session, event, now(start), logger),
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
