//! One MAVLink connection: opening it, reading from it, and asking over it.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;
use std::time::{Duration, Instant};

use ap_mcp_core::{BackendError, LinkInfo};
use mavlink::error::MessageReadError;
use mavlink::{AsyncConnection, AsyncMavConnection, MavHeader, Message, MessageData};
use tokio::sync::{Mutex, RwLock, broadcast};
use tokio::task::JoinHandle;
use tokio::time::MissedTickBehavior;

use crate::ap::{self, MavMessage};
use crate::cache::Fleet;
use crate::options::{MavlinkOptions, Role};

const RECONNECT_DELAY: Duration = Duration::from_secs(2);
const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
const MESSAGE_CHANNEL_CAPACITY: usize = 1024;
const MICROS_PER_SECOND: f32 = 1_000_000.0;
const AUTOPILOT_VERSION_MESSAGE_ID: f32 = ap::AUTOPILOT_VERSION_DATA::ID as f32;
/// How long to wait for the firmware version before asking again.
const VERSION_REQUEST_PERIOD: Duration = Duration::from_secs(2);
const VERSION_REQUEST_ATTEMPTS: u32 = 5;

/// Messages the state cache decodes, and so the ones worth asking the vehicle to stream.
const TELEMETRY_MESSAGE_IDS: &[u32] = &[
    ap::GLOBAL_POSITION_INT_DATA::ID,
    ap::LOCAL_POSITION_NED_DATA::ID,
    ap::ATTITUDE_DATA::ID,
    ap::SYS_STATUS_DATA::ID,
    ap::GPS_RAW_INT_DATA::ID,
];

type Connection = AsyncConnection<MavMessage>;

/// A received message with its sender.
pub(crate) type Frame = (MavHeader, MavMessage);

/// One connection and everything heard on it.
pub(crate) struct Link {
    pub(crate) id: u32,
    pub(crate) options: MavlinkOptions,
    pub(crate) fleet: RwLock<Fleet>,
    connection: RwLock<Option<Arc<Connection>>>,
    /// Why the link could not be opened, while that is the case.
    open_error: RwLock<Option<String>>,
    messages: broadcast::Sender<Frame>,
    /// Every parameter of a vehicle, once a full download has completed.
    pub(crate) parameters: Mutex<HashMap<u8, BTreeMap<String, f32>>>,
    /// Whether each vehicle turned out to be a simulator, and when it was asked.
    pub(crate) simulators: Mutex<HashMap<u8, (bool, Instant)>>,
}

/// A running link. Dropping it closes the connection and stops its tasks.
pub(crate) struct LinkHandle {
    pub(crate) link: Arc<Link>,
    tasks: [JoinHandle<()>; 2],
}

impl LinkHandle {
    /// Starts the link and returns at once; opening it, and retrying until
    /// that works, happens in the background. Must be called from inside a
    /// Tokio runtime.
    pub(crate) fn spawn(id: u32, options: MavlinkOptions) -> Self {
        let (messages, _) = broadcast::channel(MESSAGE_CHANNEL_CAPACITY);
        let link = Arc::new(Link {
            id,
            fleet: RwLock::new(Fleet::new(&options.address)),
            connection: RwLock::new(None),
            open_error: RwLock::new(None),
            messages,
            parameters: Mutex::new(HashMap::new()),
            simulators: Mutex::new(HashMap::new()),
            options,
        });
        let tasks = [
            tokio::spawn(run_link(Arc::clone(&link))),
            tokio::spawn(run_heartbeat(Arc::clone(&link))),
        ];
        Self { link, tasks }
    }
}

impl Drop for LinkHandle {
    fn drop(&mut self) {
        for task in &self.tasks {
            task.abort();
        }
    }
}

impl Link {
    fn header(&self) -> MavHeader {
        MavHeader {
            system_id: u32::from(self.options.source_system),
            component_id: self.options.source_component,
            sequence: 0,
        }
    }

    /// Why no vehicle is available on this link.
    pub(crate) async fn waiting_reason(&self) -> String {
        let address = &self.options.address;
        match self.open_error.read().await.as_deref() {
            Some(reason) => format!("could not open {address}: {reason}"),
            None => format!("no heartbeat heard yet on {address}"),
        }
    }

    /// The link as the host sees it.
    pub(crate) async fn info(&self) -> LinkInfo {
        LinkInfo {
            id: self.id,
            address: self.options.address.clone(),
            open: self.connection.read().await.is_some(),
            error: self.open_error.read().await.clone(),
            vehicles: self.fleet.read().await.system_ids(),
        }
    }

    /// Drops the parameters and the simulator verdict remembered for one
    /// vehicle, or for every vehicle on the link.
    async fn forget_what_was_learned(&self, system: Option<u8>) {
        let mut parameters = self.parameters.lock().await;
        let mut simulators = self.simulators.lock().await;
        match system {
            Some(system) => {
                parameters.remove(&system);
                simulators.remove(&system);
            }
            None => {
                parameters.clear();
                simulators.clear();
            }
        }
    }

    /// Remembers why the link could not be opened, logging the reason only
    /// when it changes so a retry loop does not repeat the same warning.
    async fn record_open_error(&self, reason: String) {
        let mut open_error = self.open_error.write().await;
        if open_error.as_deref() != Some(reason.as_str()) {
            tracing::warn!(
                "could not open {}: {reason}; retrying",
                self.options.address
            );
            *open_error = Some(reason);
        }
    }

    pub(crate) async fn send(&self, msg: &MavMessage) -> Result<(), BackendError> {
        let connection = self.connection.read().await.clone();
        let Some(connection) = connection else {
            return Err(BackendError::NotConnected(self.waiting_reason().await));
        };
        connection
            .send(&self.header(), msg)
            .await
            .map(|_bytes| ())
            .map_err(|e| BackendError::Link(format!("could not send to the vehicle: {e}")))
    }

    /// A stream of every message received from now on.
    pub(crate) fn subscribe(&self) -> broadcast::Receiver<Frame> {
        self.messages.subscribe()
    }

    /// Sends `request` and waits for a message `is_reply` accepts, sending
    /// again each time the wait runs out. `what` names the thing asked for in
    /// the timeout error.
    pub(crate) async fn request<T>(
        &self,
        what: &str,
        request: &MavMessage,
        is_reply: impl Fn(&MavHeader, &MavMessage) -> Option<T>,
    ) -> Result<T, BackendError> {
        // Subscribe before sending so the reply cannot slip past.
        let mut messages = self.subscribe();
        for _ in 0..self.options.request_attempts {
            self.send(request).await?;
            let deadline = tokio::time::Instant::now() + self.options.request_timeout;
            if let Some(value) = wait_for_reply(&mut messages, deadline, &is_reply).await? {
                return Ok(value);
            }
        }
        Err(self.timeout(what))
    }

    /// The error for a request the vehicle never answered.
    pub(crate) fn timeout(&self, what: &str) -> BackendError {
        BackendError::Timeout {
            what: what.to_owned(),
            after_s: self.options.request_patience().as_secs_f32(),
        }
    }

    /// Asks a vehicle for its firmware version, which arrives as an `AUTOPILOT_VERSION`.
    async fn request_firmware_version(&self, system: u8, component: u8) {
        let command = MavMessage::COMMAND_LONG(ap::COMMAND_LONG_DATA {
            target_system: system,
            target_component: component,
            command: ap::MavCmd::MAV_CMD_REQUEST_MESSAGE,
            param1: AUTOPILOT_VERSION_MESSAGE_ID,
            ..Default::default()
        });
        if let Err(e) = self.send(&command).await {
            tracing::warn!("could not ask system {system} for its firmware version: {e}");
        }
    }

    /// Asks a vehicle to stream the given messages at the configured rate.
    async fn request_telemetry(&self, system: u8, component: u8, message_ids: &[u32]) {
        let interval_us = MICROS_PER_SECOND / self.options.telemetry_hz;
        for &message_id in message_ids {
            let command = MavMessage::COMMAND_LONG(ap::COMMAND_LONG_DATA {
                target_system: system,
                target_component: component,
                command: ap::MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
                param1: message_id as f32,
                param2: interval_us,
                ..Default::default()
            });
            if let Err(e) = self.send(&command).await {
                tracing::warn!("could not request telemetry message {message_id}: {e}");
            }
        }
    }
}

/// Whether `header` is from the given system and component.
pub(crate) fn is_from(header: &MavHeader, system: u8, component: u8) -> bool {
    header.system_id == u32::from(system) && header.component_id == component
}

/// Listens until `deadline` for a message that `is_reply` accepts, returning
/// what it extracted, or `None` if the deadline passes first.
pub(crate) async fn wait_for_reply<T>(
    messages: &mut broadcast::Receiver<Frame>,
    deadline: tokio::time::Instant,
    is_reply: impl Fn(&MavHeader, &MavMessage) -> Option<T>,
) -> Result<Option<T>, BackendError> {
    loop {
        match tokio::time::timeout_at(deadline, messages.recv()).await {
            Ok(Ok((header, msg))) => {
                if let Some(value) = is_reply(&header, &msg) {
                    return Ok(Some(value));
                }
            }
            // Falling behind only drops old messages; keep listening.
            Ok(Err(broadcast::error::RecvError::Lagged(_))) => {}
            Ok(Err(broadcast::error::RecvError::Closed)) => {
                return Err(BackendError::Link(
                    "the MAVLink receiver stopped".to_owned(),
                ));
            }
            Err(_elapsed) => return Ok(None),
        }
    }
}

/// Opens the link and reads from it for as long as the link lives,
/// reopening it whenever it fails.
async fn run_link(link: Arc<Link>) {
    let address = link.options.address.as_str();
    loop {
        let connection = match mavlink::connect_async::<MavMessage>(address).await {
            Ok(connection) => Arc::new(connection),
            Err(e) => {
                link.record_open_error(e.to_string()).await;
                tokio::time::sleep(RECONNECT_DELAY).await;
                continue;
            }
        };
        tracing::info!("listening for a vehicle on {address}");
        *link.open_error.write().await = None;
        // Whatever is on the other end of a reopened link may not be what was there before.
        link.forget_what_was_learned(None).await;
        *link.connection.write().await = Some(Arc::clone(&connection));

        let error = read_until_error(&link, &connection).await;
        tracing::warn!("link on {address} failed: {error}; reopening");
        *link.connection.write().await = None;
        tokio::time::sleep(RECONNECT_DELAY).await;
    }
}

/// Whether a receive error means the link itself is broken. A frame that cannot
/// be decoded does not.
fn is_link_failure(error: &MessageReadError) -> bool {
    matches!(error, MessageReadError::Io(_))
}

/// Decides when to ask one vehicle for its firmware version: when it appears,
/// then a few more times in case the request or the answer was lost.
#[derive(Default)]
struct VersionCheck {
    asked: u32,
    last: Option<Instant>,
}

impl VersionCheck {
    fn should_ask(&mut self, appeared: bool, now: Instant) -> bool {
        if appeared {
            *self = Self::default();
        }
        let waited = self
            .last
            .is_none_or(|last| now.saturating_duration_since(last) >= VERSION_REQUEST_PERIOD);
        if self.asked >= VERSION_REQUEST_ATTEMPTS || !waited {
            return false;
        }
        self.asked += 1;
        self.last = Some(now);
        true
    }
}

/// Decides which telemetry to ask one vehicle for. It listens first and asks only
/// for what is missing, so a ground station's stream rates are left alone.
struct StreamCheck {
    /// True until the vehicle is first seen on this connection.
    new_connection: bool,
    /// When to compare what has arrived against what is wanted.
    due: Option<Instant>,
    seen: HashSet<u32>,
}

impl StreamCheck {
    fn new() -> Self {
        Self {
            new_connection: true,
            due: None,
            seen: HashSet::new(),
        }
    }

    /// Records one message from the vehicle and returns the telemetry
    /// messages to request now, if the listening period has just ended.
    fn observe(
        &mut self,
        message_id: u32,
        appeared: bool,
        now: Instant,
        delay: Duration,
    ) -> Vec<u32> {
        if appeared || self.new_connection {
            self.new_connection = false;
            self.seen.clear();
            self.due = Some(now + delay);
        }
        self.seen.insert(message_id);
        if self.due.is_none_or(|due| now < due) {
            return Vec::new();
        }
        self.due = None;
        TELEMETRY_MESSAGE_IDS
            .iter()
            .copied()
            .filter(|id| !self.seen.contains(id))
            .collect()
    }
}

async fn read_until_error(link: &Link, connection: &Connection) -> MessageReadError {
    let mut streams: HashMap<u8, StreamCheck> = HashMap::new();
    let mut versions: HashMap<u8, VersionCheck> = HashMap::new();
    loop {
        let (header, msg) = match connection.recv().await {
            Ok(received) => received,
            Err(e) if is_link_failure(&e) => return e,
            Err(e) => {
                tracing::debug!("skipping a frame that could not be decoded: {e}");
                continue;
            }
        };
        let now = Instant::now();
        let (appeared, target, knows_firmware) = {
            let mut fleet = link.fleet.write().await;
            let appeared = fleet.apply(&header, &msg, now);
            let vehicle = u8::try_from(header.system_id)
                .ok()
                .and_then(|id| fleet.vehicle(id));
            let target = vehicle.and_then(|vehicle| vehicle.target());
            let knows_firmware = vehicle.is_some_and(|vehicle| vehicle.knows_firmware());
            (appeared, target, knows_firmware)
        };
        if appeared {
            tracing::info!(
                "vehicle heard: system {}, component {}",
                header.system_id,
                header.component_id
            );
            // A vehicle that has restarted may have different parameters, and
            // one that has returned may not be the same vehicle at all.
            if let Ok(system) = u8::try_from(header.system_id) {
                link.forget_what_was_learned(Some(system)).await;
            }
        }
        if let Some((system, component)) = target
            && is_from(&header, system, component)
        {
            if !knows_firmware
                && versions
                    .entry(system)
                    .or_default()
                    .should_ask(appeared, now)
            {
                link.request_firmware_version(system, component).await;
            }
            if link.options.telemetry_hz > 0.0 {
                let delay = link.options.stream_check_delay;
                let check = streams.entry(system).or_insert_with(StreamCheck::new);
                let missing = check.observe(msg.message_id(), appeared, now, delay);
                if !missing.is_empty() {
                    tracing::info!(
                        "requesting telemetry messages {missing:?} from system {system}"
                    );
                    link.request_telemetry(system, component, &missing).await;
                }
            }
        }
        // An error here only means nobody is waiting for a reply right now.
        let _ = link.messages.send((header, msg));
    }
}

/// Announces this server on the link once a second.
async fn run_heartbeat(link: Arc<Link>) {
    let mavtype = match link.options.role {
        Role::Companion => ap::MavType::MAV_TYPE_ONBOARD_CONTROLLER,
        Role::Gcs => ap::MavType::MAV_TYPE_GCS,
    };
    let heartbeat = MavMessage::HEARTBEAT(ap::HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype,
        autopilot: ap::MavAutopilot::MAV_AUTOPILOT_INVALID,
        base_mode: ap::MavModeFlag::empty(),
        system_status: ap::MavState::MAV_STATE_ACTIVE,
        ..Default::default()
    });
    let mut ticker = tokio::time::interval(HEARTBEAT_PERIOD);
    // After a blocked write, carry on at one a second instead of sending a burst.
    ticker.set_missed_tick_behavior(MissedTickBehavior::Delay);
    loop {
        ticker.tick().await;
        // Not being connected yet, or a send failing, is handled by the link task.
        let _ = link.send(&heartbeat).await;
    }
}

#[cfg(test)]
mod tests {
    use mavlink::error::ParserError;

    use super::*;

    #[test]
    fn an_undecodable_frame_does_not_count_as_a_broken_link() {
        let unknown_enum = ParserError::InvalidEnum {
            enum_type: "MavType",
            value: 999,
        };
        assert!(!is_link_failure(&MessageReadError::Parse(unknown_enum)));
        assert!(is_link_failure(&MessageReadError::Io(
            std::io::Error::other("closed")
        )));
    }

    #[test]
    fn the_firmware_version_is_asked_for_a_few_times_then_left() {
        let t = Instant::now();
        let mut check = VersionCheck::default();
        assert!(check.should_ask(true, t));
        assert!(!check.should_ask(false, t + VERSION_REQUEST_PERIOD / 2));
        let mut asked = 1;
        for step in 1..20 {
            if check.should_ask(false, t + VERSION_REQUEST_PERIOD * step) {
                asked += 1;
            }
        }
        assert_eq!(asked, VERSION_REQUEST_ATTEMPTS);
        // A vehicle that comes back is asked afresh.
        assert!(check.should_ask(true, t + VERSION_REQUEST_PERIOD * 30));
    }

    #[test]
    fn telemetry_is_checked_once_after_the_listening_period() {
        let t = Instant::now();
        let delay = Duration::from_secs(2);
        let mut check = StreamCheck::new();
        let attitude = ap::ATTITUDE_DATA::ID;
        let heartbeat = ap::HEARTBEAT_DATA::ID;

        assert!(check.observe(heartbeat, true, t, delay).is_empty());
        assert!(
            check
                .observe(attitude, false, t + Duration::from_secs(1), delay)
                .is_empty()
        );
        let missing = check.observe(heartbeat, false, t + Duration::from_secs(2), delay);
        assert_eq!(missing.len(), TELEMETRY_MESSAGE_IDS.len() - 1);
        assert!(!missing.contains(&attitude));
        assert!(
            check
                .observe(heartbeat, false, t + Duration::from_secs(3), delay)
                .is_empty()
        );
    }

    #[test]
    fn telemetry_is_checked_again_when_the_vehicle_comes_back() {
        let t = Instant::now();
        let delay = Duration::from_secs(2);
        let mut check = StreamCheck::new();
        let heartbeat = ap::HEARTBEAT_DATA::ID;
        check.observe(heartbeat, true, t, delay);
        check.observe(heartbeat, false, t + Duration::from_secs(2), delay);

        let back = t + Duration::from_secs(60);
        assert!(check.observe(heartbeat, true, back, delay).is_empty());
        let missing = check.observe(heartbeat, false, back + delay, delay);
        assert_eq!(missing.len(), TELEMETRY_MESSAGE_IDS.len());
    }
}
