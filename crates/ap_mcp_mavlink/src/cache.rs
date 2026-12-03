//! The latest telemetry heard from the vehicle.

use std::collections::{BTreeMap, VecDeque};
use std::time::{Duration, Instant};

use ap_mcp_core::{
    Attitude, BackendError, Battery, FirmwareVersion, GlobalPosition, Gps, Health, LocalPosition,
    ReleaseType, StatusMessage, VehicleKind, VehicleState, VehicleSummary,
};
use mavlink::MavHeader;

use crate::ap::{self, MavMessage};
use crate::modes::{kind_from_mav_type, mode_name};

/// The link is reported as lost when no heartbeat has arrived for this long.
pub const LINK_STALE_AFTER: Duration = Duration::from_secs(5);

/// How many status text messages are kept.
pub const STATUS_HISTORY: usize = 50;

/// Component ID an autopilot uses (`MAV_COMP_ID_AUTOPILOT1`).
const AUTOPILOT_COMPONENT_ID: u8 = 1;
const DEG_E7_PER_DEG: f64 = 1e7;
const MM_PER_M: f32 = 1000.0;
const MV_PER_V: f32 = 1000.0;
const DEG_PER_TURN: f32 = 360.0;
/// What every `MAV_SYS_STATUS_SENSOR` flag name starts with.
const SENSOR_FLAG_PREFIX: &str = "MAV_SYS_STATUS_";
const SENSOR_WORD: &str = "SENSOR_";
/// `FIRMWARE_VERSION_TYPE` values: each kind of build starts at its number.
const RELEASE_ALPHA: u8 = 64;
const RELEASE_BETA: u8 = 128;
const RELEASE_RC: u8 = 192;
const RELEASE_STABLE: u8 = 255;
/// `SYS_STATUS.voltage_battery` value meaning the voltage is not known.
const VOLTAGE_UNKNOWN_MV: u16 = u16::MAX;

struct Vehicle {
    system_id: u8,
    component_id: u8,
    kind: VehicleKind,
    armed: bool,
    flying: bool,
    failsafe: bool,
    custom_mode: u32,
    last_heartbeat: Instant,
}

/// A reading and when it arrived.
struct Timed<T> {
    value: T,
    received: Instant,
}

impl<T> Timed<T> {
    fn new(value: T, received: Instant) -> Self {
        Self { value, received }
    }

    fn age_s(&self, now: Instant) -> f32 {
        now.saturating_duration_since(self.received).as_secs_f32()
    }

    /// A copy of the reading with its `age_s` field, picked out by `age`, as of `now`.
    fn aged(&self, now: Instant, age: impl FnOnce(&mut T) -> &mut f32) -> T
    where
        T: Clone,
    {
        let mut value = self.value.clone();
        *age(&mut value) = self.age_s(now);
        value
    }
}

/// Telemetry from one vehicle, updated message by message. It follows the first
/// autopilot heartbeat it hears and ignores other senders.
pub struct StateCache {
    waiting_on: String,
    vehicle: Option<Vehicle>,
    firmware: Option<FirmwareVersion>,
    global: Option<Timed<GlobalPosition>>,
    local: Option<Timed<LocalPosition>>,
    attitude: Option<Timed<Attitude>>,
    battery: Option<Timed<Battery>>,
    gps: Option<Timed<Gps>>,
    health: Option<Timed<Health>>,
    status: VecDeque<Timed<StatusMessage>>,
}

impl StateCache {
    /// An empty cache. `waiting_on` describes the link and is quoted in
    /// errors until a vehicle is heard.
    pub fn new(waiting_on: &str) -> Self {
        Self {
            waiting_on: waiting_on.to_owned(),
            vehicle: None,
            firmware: None,
            global: None,
            local: None,
            attitude: None,
            battery: None,
            gps: None,
            health: None,
            status: VecDeque::with_capacity(STATUS_HISTORY),
        }
    }

    /// System and component ID of the vehicle being followed, once one is heard.
    pub fn target(&self) -> Option<(u8, u8)> {
        self.vehicle.as_ref().map(|v| (v.system_id, v.component_id))
    }

    /// What kind of vehicle is being followed, once one is heard.
    pub fn kind(&self) -> Option<VehicleKind> {
        self.vehicle.as_ref().map(|v| v.kind)
    }

    /// Whether the vehicle has reported its firmware version.
    pub fn knows_firmware(&self) -> bool {
        self.firmware.is_some()
    }

    /// When the last heartbeat arrived, once one has.
    pub fn last_heartbeat(&self) -> Option<Instant> {
        self.vehicle.as_ref().map(|v| v.last_heartbeat)
    }

    /// Updates the cache from one message received at `now`. Returns true when the
    /// vehicle has just appeared or come back, which is when to ask for telemetry again.
    pub fn apply(&mut self, header: &MavHeader, msg: &MavMessage, now: Instant) -> bool {
        // Commands address a vehicle with a u8, so a larger sender ID can never be ours.
        let Ok(system_id) = u8::try_from(header.system_id) else {
            return false;
        };

        if let MavMessage::HEARTBEAT(hb) = msg {
            return self.apply_heartbeat(system_id, header.component_id, hb, now);
        }
        if self.target() == Some((system_id, header.component_id)) {
            self.apply_telemetry(msg, now);
        }
        false
    }

    /// Stores the readings in one non-heartbeat message from the followed vehicle.
    fn apply_telemetry(&mut self, msg: &MavMessage, now: Instant) {
        match msg {
            MavMessage::GLOBAL_POSITION_INT(d) => {
                // ArduPilot sends zeros until it has a position estimate.
                let has_position = d.lat != 0 || d.lon != 0;
                self.global = has_position.then(|| {
                    let position = GlobalPosition {
                        lat_deg: f64::from(d.lat) / DEG_E7_PER_DEG,
                        lon_deg: f64::from(d.lon) / DEG_E7_PER_DEG,
                        alt_amsl_m: d.alt as f32 / MM_PER_M,
                        alt_rel_m: d.relative_alt as f32 / MM_PER_M,
                        age_s: 0.0,
                    };
                    Timed::new(position, now)
                });
            }
            MavMessage::LOCAL_POSITION_NED(d) => {
                let position = LocalPosition {
                    north_m: d.x,
                    east_m: d.y,
                    down_m: d.z,
                    age_s: 0.0,
                };
                self.local = Some(Timed::new(position, now));
            }
            MavMessage::ATTITUDE(d) => {
                let attitude = Attitude {
                    roll_deg: d.roll.to_degrees(),
                    pitch_deg: d.pitch.to_degrees(),
                    yaw_deg: d.yaw.to_degrees().rem_euclid(DEG_PER_TURN),
                    age_s: 0.0,
                };
                self.attitude = Some(Timed::new(attitude, now));
            }
            MavMessage::SYS_STATUS(d) => {
                self.battery = (d.voltage_battery != VOLTAGE_UNKNOWN_MV).then(|| {
                    let battery = Battery {
                        voltage_v: f32::from(d.voltage_battery) / MV_PER_V,
                        // A negative value means the vehicle does not estimate it.
                        remaining_pct: u8::try_from(d.battery_remaining).ok(),
                        age_s: 0.0,
                    };
                    Timed::new(battery, now)
                });
                self.health = Some(Timed::new(health(d), now));
            }
            MavMessage::GPS_RAW_INT(d) => {
                let gps = Gps {
                    fix_type: d.fix_type as u8,
                    satellites: d.satellites_visible,
                    age_s: 0.0,
                };
                self.gps = Some(Timed::new(gps, now));
            }
            MavMessage::STATUSTEXT(d) => {
                if self.status.len() == STATUS_HISTORY {
                    self.status.pop_front();
                }
                let message = StatusMessage {
                    severity: d.severity as u8,
                    text: text_until_nul(d.text.as_slice()),
                    age_s: 0.0,
                };
                self.status.push_back(Timed::new(message, now));
            }
            MavMessage::AUTOPILOT_VERSION(d) => self.firmware = Some(firmware(d)),
            _ => {}
        }
    }

    /// The vehicle state as of `now`.
    pub fn state(&self, now: Instant) -> Result<VehicleState, BackendError> {
        let vehicle = self.vehicle()?;
        let heartbeat_age = now.saturating_duration_since(vehicle.last_heartbeat);
        Ok(VehicleState {
            system_id: vehicle.system_id,
            kind: vehicle.kind,
            firmware: self.firmware.clone(),
            armed: vehicle.armed,
            flying: vehicle.flying,
            failsafe: vehicle.failsafe,
            mode: mode_name(vehicle.kind, vehicle.custom_mode),
            link_ok: heartbeat_age <= LINK_STALE_AFTER,
            heartbeat_age_s: heartbeat_age.as_secs_f32(),
            global: self.global.as_ref().map(|t| t.aged(now, |v| &mut v.age_s)),
            local: self.local.as_ref().map(|t| t.aged(now, |v| &mut v.age_s)),
            attitude: self
                .attitude
                .as_ref()
                .map(|t| t.aged(now, |v| &mut v.age_s)),
            battery: self.battery.as_ref().map(|t| t.aged(now, |v| &mut v.age_s)),
            gps: self.gps.as_ref().map(|t| t.aged(now, |v| &mut v.age_s)),
            health: self.health.as_ref().map(|t| t.aged(now, |v| &mut v.age_s)),
        })
    }

    /// The vehicle in brief, as of `now`. `link_id` is the link it is heard on.
    pub fn summary(&self, link_id: u32, now: Instant) -> Result<VehicleSummary, BackendError> {
        let state = self.state(now)?;
        Ok(VehicleSummary {
            system_id: state.system_id,
            link_id,
            kind: state.kind,
            mode: state.mode,
            armed: state.armed,
            link_ok: state.link_ok,
        })
    }

    /// Status text from the vehicle, newest first, with ages as of `now`.
    pub fn status_messages(&self, now: Instant) -> Result<Vec<StatusMessage>, BackendError> {
        self.vehicle()?;
        Ok(self
            .status
            .iter()
            .rev()
            .map(|t| t.aged(now, |v| &mut v.age_s))
            .collect())
    }

    fn vehicle(&self) -> Result<&Vehicle, BackendError> {
        self.vehicle
            .as_ref()
            .ok_or_else(|| BackendError::NotConnected(self.waiting_on.clone()))
    }

    fn apply_heartbeat(
        &mut self,
        system_id: u8,
        component_id: u8,
        hb: &ap::HEARTBEAT_DATA,
        now: Instant,
    ) -> bool {
        // Ground stations and companion computers share the link and send heartbeats too.
        let from_autopilot = component_id == AUTOPILOT_COMPONENT_ID
            && hb.autopilot != ap::MavAutopilot::MAV_AUTOPILOT_INVALID
            && hb.mavtype != ap::MavType::MAV_TYPE_GCS;
        if !from_autopilot {
            return false;
        }
        if self
            .target()
            .is_some_and(|target| target != (system_id, component_id))
        {
            return false;
        }
        let was_live = self.vehicle.as_ref().is_some_and(|vehicle| {
            now.saturating_duration_since(vehicle.last_heartbeat) <= LINK_STALE_AFTER
        });
        let armed = hb
            .base_mode
            .contains(ap::MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
        // ArduPilot reports standby while armed on the ground and active once it has left it.
        let off_the_ground = matches!(
            hb.system_status,
            ap::MavState::MAV_STATE_ACTIVE
                | ap::MavState::MAV_STATE_CRITICAL
                | ap::MavState::MAV_STATE_EMERGENCY
        );
        self.vehicle = Some(Vehicle {
            system_id,
            component_id,
            kind: kind_from_mav_type(hb.mavtype),
            armed,
            flying: armed && off_the_ground,
            failsafe: matches!(
                hb.system_status,
                ap::MavState::MAV_STATE_CRITICAL | ap::MavState::MAV_STATE_EMERGENCY
            ),
            custom_mode: hb.custom_mode,
            last_heartbeat: now,
        });
        if !was_live {
            // A vehicle that has been away may have come back with other firmware.
            self.firmware = None;
        }
        !was_live
    }
}

/// Every vehicle heard on one link, each with its own [`StateCache`].
///
/// A vehicle joins when its autopilot's heartbeat is first heard.
pub struct Fleet {
    waiting_on: String,
    vehicles: BTreeMap<u8, StateCache>,
}

impl Fleet {
    /// An empty fleet. `waiting_on` describes the link and is quoted in errors.
    pub fn new(waiting_on: &str) -> Self {
        Self {
            waiting_on: waiting_on.to_owned(),
            vehicles: BTreeMap::new(),
        }
    }

    /// Updates the sender's cache from one received message. Returns true when
    /// that vehicle has just appeared or come back.
    pub fn apply(&mut self, header: &MavHeader, msg: &MavMessage, now: Instant) -> bool {
        let Ok(system_id) = u8::try_from(header.system_id) else {
            return false;
        };
        if let Some(cache) = self.vehicles.get_mut(&system_id) {
            return cache.apply(header, msg, now);
        }
        // Only an autopilot's heartbeat makes a new vehicle; a cache that
        // does not adopt the sender is thrown away.
        let mut cache = StateCache::new(&self.waiting_on);
        let appeared = cache.apply(header, msg, now);
        if cache.target().is_some() {
            self.vehicles.insert(system_id, cache);
        }
        appeared
    }

    /// System IDs of the vehicles heard, in order.
    pub fn system_ids(&self) -> Vec<u8> {
        self.vehicles.keys().copied().collect()
    }

    /// One vehicle's cache.
    pub fn vehicle(&self, system_id: u8) -> Option<&StateCache> {
        self.vehicles.get(&system_id)
    }
}

/// Reads the version out of an `AUTOPILOT_VERSION`, whose `flight_sw_version`
/// packs major, minor, patch and `FIRMWARE_VERSION_TYPE` into one byte each.
fn firmware(version: &ap::AUTOPILOT_VERSION_DATA) -> FirmwareVersion {
    let [major, minor, patch, release] = version.flight_sw_version.to_be_bytes();
    let hash: String = version
        .flight_custom_version
        .iter()
        .take_while(|byte| byte.is_ascii_hexdigit())
        .map(|byte| char::from(*byte))
        .collect();
    FirmwareVersion {
        major,
        minor,
        patch,
        release: match release {
            RELEASE_STABLE => ReleaseType::Stable,
            RELEASE_RC.. => ReleaseType::ReleaseCandidate,
            RELEASE_BETA.. => ReleaseType::Beta,
            RELEASE_ALPHA.. => ReleaseType::Alpha,
            _ => ReleaseType::Dev,
        },
        git_hash: (!hash.is_empty()).then_some(hash),
    }
}

/// Reads the pre-arm result and the faulty sensors out of a `SYS_STATUS`.
fn health(status: &ap::SYS_STATUS_DATA) -> Health {
    let prearm = ap::MavSysStatusSensor::MAV_SYS_STATUS_PREARM_CHECK;
    let present = status.onboard_control_sensors_present;
    let healthy = status.onboard_control_sensors_health;
    let faulty = (present & status.onboard_control_sensors_enabled) - healthy - prearm;
    Health {
        prearm_ok: present.contains(prearm).then(|| healthy.contains(prearm)),
        unhealthy: faulty
            .iter_names()
            .map(|(name, _)| {
                let name = name.strip_prefix(SENSOR_FLAG_PREFIX).unwrap_or(name);
                let name = name.strip_prefix(SENSOR_WORD).unwrap_or(name);
                name.to_ascii_lowercase()
            })
            .collect(),
        age_s: 0.0,
    }
}

/// The text of a fixed-length MAVLink string, which ends at the first NUL if it has one.
pub(crate) fn text_until_nul(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|b| *b == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(&bytes[..end]).into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn header(system_id: u32, component_id: u8) -> MavHeader {
        MavHeader {
            system_id,
            component_id,
            sequence: 0,
        }
    }

    fn hb(
        sys: u32,
        comp: u8,
        mavtype: ap::MavType,
        autopilot: ap::MavAutopilot,
        custom_mode: u32,
        armed: bool,
    ) -> (MavHeader, ap::MavMessage) {
        let base_mode = if armed {
            ap::MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED
        } else {
            ap::MavModeFlag::empty()
        };
        let data = ap::HEARTBEAT_DATA {
            custom_mode,
            mavtype,
            autopilot,
            base_mode,
            ..Default::default()
        };
        (header(sys, comp), ap::MavMessage::HEARTBEAT(data))
    }

    fn copter_hb(sys: u32, custom_mode: u32) -> (MavHeader, ap::MavMessage) {
        hb(
            sys,
            1,
            ap::MavType::MAV_TYPE_QUADROTOR,
            ap::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            custom_mode,
            false,
        )
    }

    fn adopted(t: Instant) -> StateCache {
        let mut c = StateCache::new("x");
        let (h, m) = copter_hb(1, 4);
        c.apply(&h, &m, t);
        c
    }

    #[test]
    fn the_firmware_version_is_read_and_forgotten_when_the_vehicle_returns() {
        let t = Instant::now();
        let mut c = adopted(t);
        assert_eq!(c.state(t).unwrap().firmware, None);
        let version = ap::AUTOPILOT_VERSION_DATA {
            // 4.7.1, official release.
            flight_sw_version: 0x0407_01FF,
            flight_custom_version: *b"dbe79216",
            ..Default::default()
        };
        c.apply(
            &header(1, 1),
            &ap::MavMessage::AUTOPILOT_VERSION(version),
            t,
        );
        let firmware = c.state(t).unwrap().firmware.unwrap();
        assert_eq!(firmware.to_string(), "4.7.1 stable");
        assert_eq!(firmware.stable_release(), Some((4, 7, 1)));
        assert_eq!(firmware.git_hash.as_deref(), Some("dbe79216"));

        let dev = ap::AUTOPILOT_VERSION_DATA {
            flight_sw_version: 0x0408_0000,
            ..Default::default()
        };
        c.apply(&header(1, 1), &ap::MavMessage::AUTOPILOT_VERSION(dev), t);
        let firmware = c.state(t).unwrap().firmware.unwrap();
        assert_eq!(firmware.to_string(), "4.8.0 dev");
        assert_eq!(firmware.stable_release(), None);

        // Heard again after a silence: it may have been reflashed.
        let later = t + LINK_STALE_AFTER + Duration::from_secs(1);
        let (header, heartbeat) = copter_hb(1, 0);
        c.apply(&header, &heartbeat, later);
        assert_eq!(c.state(later).unwrap().firmware, None);
    }

    #[test]
    fn health_is_read_from_the_sensor_flags() {
        use ap::MavSysStatusSensor as Sensor;
        let t = Instant::now();
        let mut c = adopted(t);
        assert_eq!(c.state(t).unwrap().health, None);

        let present = Sensor::MAV_SYS_STATUS_SENSOR_GPS
            | Sensor::MAV_SYS_STATUS_AHRS
            | Sensor::MAV_SYS_STATUS_PREARM_CHECK
            | Sensor::MAV_SYS_STATUS_SENSOR_3D_MAG;
        let status = ap::SYS_STATUS_DATA {
            onboard_control_sensors_present: present,
            // The compass is switched off, so its fault does not count.
            onboard_control_sensors_enabled: present - Sensor::MAV_SYS_STATUS_SENSOR_3D_MAG,
            onboard_control_sensors_health: Sensor::MAV_SYS_STATUS_AHRS,
            ..Default::default()
        };
        c.apply(&header(1, 1), &ap::MavMessage::SYS_STATUS(status), t);
        let health = c.state(t).unwrap().health.unwrap();
        assert_eq!(health.prearm_ok, Some(false));
        assert_eq!(health.unhealthy, vec!["gps"]);

        // A vehicle that does not report pre-arm checks leaves the answer open.
        let silent = ap::SYS_STATUS_DATA::default();
        c.apply(&header(1, 1), &ap::MavMessage::SYS_STATUS(silent), t);
        let health = c.state(t).unwrap().health.unwrap();
        assert_eq!((health.prearm_ok, health.unhealthy.len()), (None, 0));
    }

    #[test]
    fn a_critical_heartbeat_is_reported_as_a_failsafe() {
        let t = Instant::now();
        let mut c = adopted(t);
        assert!(!c.state(t).unwrap().failsafe);
        let critical = ap::HEARTBEAT_DATA {
            mavtype: ap::MavType::MAV_TYPE_QUADROTOR,
            autopilot: ap::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            system_status: ap::MavState::MAV_STATE_CRITICAL,
            ..Default::default()
        };
        c.apply(&header(1, 1), &ap::MavMessage::HEARTBEAT(critical), t);
        assert!(c.state(t).unwrap().failsafe);
    }

    #[test]
    fn nothing_is_known_before_a_heartbeat() {
        let c = StateCache::new("udpin:0.0.0.0:14550");
        let e = c.state(Instant::now()).unwrap_err();
        assert!(e.to_string().contains("udpin:0.0.0.0:14550"));
        assert_eq!(c.target(), None);
    }

    #[test]
    fn a_ground_station_heartbeat_is_never_adopted() {
        let t = Instant::now();
        let mut c = StateCache::new("x");
        let (h, m) = hb(
            255,
            190,
            ap::MavType::MAV_TYPE_GCS,
            ap::MavAutopilot::MAV_AUTOPILOT_INVALID,
            0,
            false,
        );
        c.apply(&h, &m, t);
        assert!(c.state(t).is_err());
    }

    #[test]
    fn the_autopilot_heartbeat_is_adopted_and_decoded() {
        let t = Instant::now();
        let mut c = StateCache::new("x");
        let (h, m) = hb(
            1,
            1,
            ap::MavType::MAV_TYPE_QUADROTOR,
            ap::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            4,
            true,
        );
        c.apply(&h, &m, t);
        let s = c.state(t).unwrap();
        assert_eq!(
            (s.kind, s.armed, s.mode.as_str(), s.link_ok),
            (VehicleKind::Copter, true, "GUIDED", true)
        );
        assert_eq!(c.target(), Some((1, 1)));
    }

    #[test]
    fn messages_from_another_system_are_ignored_after_adoption() {
        let t = Instant::now();
        let mut c = adopted(t);
        let (h, m) = copter_hb(2, 5);
        c.apply(&h, &m, t);
        assert_eq!(c.state(t).unwrap().mode, "GUIDED");
        assert_eq!(c.target(), Some((1, 1)));
    }

    #[test]
    fn a_system_id_too_large_to_command_is_not_adopted() {
        let t = Instant::now();
        let mut c = StateCache::new("x");
        let (h, m) = copter_hb(300, 4);
        c.apply(&h, &m, t);
        assert_eq!(c.target(), None);
    }

    #[test]
    fn a_quiet_link_is_reported_stale_with_its_age() {
        let t = Instant::now();
        let c = adopted(t);
        let s = c.state(t + Duration::from_secs(6)).unwrap();
        assert!(!s.link_ok);
        assert!((s.heartbeat_age_s - 6.0).abs() < 0.01);
    }

    #[test]
    fn position_attitude_battery_and_gps_are_converted() {
        let t = Instant::now();
        let mut c = adopted(t);
        let h = header(1, 1);
        c.apply(
            &h,
            &ap::MavMessage::GLOBAL_POSITION_INT(ap::GLOBAL_POSITION_INT_DATA {
                lat: -353_632_621,
                lon: 1_491_652_374,
                alt: 584_000,
                relative_alt: 10_000,
                ..Default::default()
            }),
            t,
        );
        c.apply(
            &h,
            &ap::MavMessage::ATTITUDE(ap::ATTITUDE_DATA {
                yaw: -std::f32::consts::FRAC_PI_2,
                ..Default::default()
            }),
            t,
        );
        c.apply(
            &h,
            &ap::MavMessage::SYS_STATUS(ap::SYS_STATUS_DATA {
                voltage_battery: 12_600,
                battery_remaining: -1,
                ..Default::default()
            }),
            t,
        );
        c.apply(
            &h,
            &ap::MavMessage::GPS_RAW_INT(ap::GPS_RAW_INT_DATA {
                fix_type: ap::GpsFixType::GPS_FIX_TYPE_3D_FIX,
                satellites_visible: 10,
                ..Default::default()
            }),
            t,
        );
        c.apply(
            &h,
            &ap::MavMessage::LOCAL_POSITION_NED(ap::LOCAL_POSITION_NED_DATA {
                x: 1.0,
                y: 2.0,
                z: -3.0,
                ..Default::default()
            }),
            t,
        );

        let s = c.state(t).unwrap();
        let global = s.global.unwrap();
        assert!((global.lat_deg - -35.363_262_1).abs() < 1e-9);
        assert!((global.lon_deg - 149.165_237_4).abs() < 1e-9);
        assert_eq!(global.alt_amsl_m, 584.0);
        assert_eq!(global.alt_rel_m, 10.0);
        assert!((s.attitude.unwrap().yaw_deg - 270.0).abs() < 1e-3);
        let battery = s.battery.unwrap();
        assert!((battery.voltage_v - 12.6).abs() < 1e-3);
        assert_eq!(battery.remaining_pct, None);
        let gps = s.gps.unwrap();
        assert_eq!((gps.fix_type, gps.satellites), (3, 10));
        let local = s.local.unwrap();
        assert_eq!(
            (local.north_m, local.east_m, local.down_m),
            (1.0, 2.0, -3.0)
        );
    }

    #[test]
    fn telemetry_reports_how_old_it_is() {
        let t = Instant::now();
        let mut c = adopted(t);
        c.apply(
            &header(1, 1),
            &ap::MavMessage::ATTITUDE(ap::ATTITUDE_DATA::default()),
            t,
        );
        let later = t + Duration::from_secs(3);
        let (h, m) = copter_hb(1, 4);
        c.apply(&h, &m, later);

        // Heartbeats kept coming, so the link is fine, but the attitude is three seconds old.
        let s = c.state(later).unwrap();
        assert!(s.link_ok);
        assert!((s.attitude.unwrap().age_s - 3.0).abs() < 0.01);
    }

    #[test]
    fn apply_reports_when_the_vehicle_appears_or_comes_back() {
        let t = Instant::now();
        let mut c = StateCache::new("x");
        let (h, m) = copter_hb(1, 4);
        assert!(c.apply(&h, &m, t), "first heartbeat");
        assert!(
            !c.apply(&h, &m, t + Duration::from_secs(1)),
            "steady heartbeat"
        );
        assert!(
            c.apply(&h, &m, t + Duration::from_secs(8)),
            "heartbeat after a silent gap"
        );
        let attitude = ap::MavMessage::ATTITUDE(ap::ATTITUDE_DATA::default());
        assert!(
            !c.apply(&h, &attitude, t + Duration::from_secs(9)),
            "telemetry"
        );
    }

    #[test]
    fn a_position_of_all_zeros_means_no_position_yet() {
        let t = Instant::now();
        let mut c = adopted(t);
        let h = header(1, 1);
        let fix = ap::GLOBAL_POSITION_INT_DATA {
            lat: -353_632_621,
            lon: 1_491_652_374,
            ..Default::default()
        };
        c.apply(&h, &ap::MavMessage::GLOBAL_POSITION_INT(fix), t);
        assert!(c.state(t).unwrap().global.is_some());

        // ArduPilot sends zeros until it has a position estimate, and again if it loses it.
        let no_fix = ap::GLOBAL_POSITION_INT_DATA::default();
        c.apply(&h, &ap::MavMessage::GLOBAL_POSITION_INT(no_fix), t);
        assert_eq!(c.state(t).unwrap().global, None);
    }

    #[test]
    fn status_text_is_kept_newest_first_and_bounded() {
        let t = Instant::now();
        let mut c = adopted(t);
        let h = header(1, 1);
        for i in 0..STATUS_HISTORY + 5 {
            let data = ap::STATUSTEXT_DATA {
                severity: ap::MavSeverity::MAV_SEVERITY_WARNING,
                text: format!("m{i}").as_str().into(),
            };
            c.apply(&h, &ap::MavMessage::STATUSTEXT(data), t);
        }
        let messages = c.status_messages(t + Duration::from_secs(2)).unwrap();
        assert_eq!(messages.len(), STATUS_HISTORY);
        assert_eq!(messages[0].text, "m54");
        assert_eq!(messages[0].severity, 4);
        assert!((messages[0].age_s - 2.0).abs() < 0.01);
    }
}
