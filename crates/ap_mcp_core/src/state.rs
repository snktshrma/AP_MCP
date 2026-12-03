//! Plain data describing the vehicle. Field names carry their units.

use serde::Serialize;

/// The broad class of vehicle, which decides how mode numbers are named.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
pub enum VehicleKind {
    /// Multicopter or helicopter.
    Copter,
    /// Fixed wing, including quadplanes.
    Plane,
    /// Ground rover or boat.
    Rover,
    /// Submarine.
    Sub,
    /// Anything else.
    Other,
}

/// How finished a firmware build is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
pub enum ReleaseType {
    /// Built from development code.
    Dev,
    /// An alpha build.
    Alpha,
    /// A beta build.
    Beta,
    /// A release candidate.
    ReleaseCandidate,
    /// An official stable release.
    Stable,
}

/// The firmware a vehicle reports it is running.
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize)]
pub struct FirmwareVersion {
    /// Major version number.
    pub major: u8,
    /// Minor version number.
    pub minor: u8,
    /// Patch version number.
    pub patch: u8,
    /// How finished the build is.
    pub release: ReleaseType,
    /// The start of the git hash it was built from, when reported.
    pub git_hash: Option<String>,
}

impl FirmwareVersion {
    /// The version numbers, when this is an official stable release.
    pub fn stable_release(&self) -> Option<(u8, u8, u8)> {
        (self.release == ReleaseType::Stable).then_some((self.major, self.minor, self.patch))
    }
}

impl std::fmt::Display for FirmwareVersion {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let release = match self.release {
            ReleaseType::Dev => "dev",
            ReleaseType::Alpha => "alpha",
            ReleaseType::Beta => "beta",
            ReleaseType::ReleaseCandidate => "rc",
            ReleaseType::Stable => "stable",
        };
        write!(f, "{}.{}.{} {release}", self.major, self.minor, self.patch)
    }
}

/// Position from the global estimate.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct GlobalPosition {
    /// Latitude in degrees.
    pub lat_deg: f64,
    /// Longitude in degrees.
    pub lon_deg: f64,
    /// Altitude above mean sea level in metres.
    pub alt_amsl_m: f32,
    /// Altitude above home in metres.
    pub alt_rel_m: f32,
    /// Seconds since the vehicle last reported this.
    pub age_s: f32,
}

/// Position relative to the EKF origin, in the north-east-down frame.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LocalPosition {
    /// Metres north of the origin.
    pub north_m: f32,
    /// Metres east of the origin.
    pub east_m: f32,
    /// Metres below the origin; negative when above it.
    pub down_m: f32,
    /// Seconds since the vehicle last reported this.
    pub age_s: f32,
}

/// Vehicle attitude.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Attitude {
    /// Roll in degrees.
    pub roll_deg: f32,
    /// Pitch in degrees.
    pub pitch_deg: f32,
    /// Yaw in degrees.
    pub yaw_deg: f32,
    /// Seconds since the vehicle last reported this.
    pub age_s: f32,
}

/// Main battery status.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Battery {
    /// Voltage in volts.
    pub voltage_v: f32,
    /// Remaining charge in percent, if the vehicle estimates it.
    pub remaining_pct: Option<u8>,
    /// Seconds since the vehicle last reported this.
    pub age_s: f32,
}

/// GPS receiver status.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Gps {
    /// MAVLink `GPS_FIX_TYPE` value; 3 or more is a 3D fix.
    pub fix_type: u8,
    /// Number of satellites in use.
    pub satellites: u8,
    /// Seconds since the vehicle last reported this.
    pub age_s: f32,
}

/// What the vehicle reports about its own sensors and checks.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Health {
    /// Whether the pre-arm checks pass, if the vehicle reports them.
    pub prearm_ok: Option<bool>,
    /// Sensors and subsystems that are switched on but report a fault.
    pub unhealthy: Vec<String>,
    /// Seconds since the vehicle last reported this.
    pub age_s: f32,
}

/// A snapshot of what is known about the vehicle. Each `Option` is `None` until
/// the vehicle has sent that data, and carries its own age.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct VehicleState {
    /// MAVLink system ID of the vehicle.
    pub system_id: u8,
    /// Class of vehicle.
    pub kind: VehicleKind,
    /// The firmware version, once the vehicle has reported it.
    pub firmware: Option<FirmwareVersion>,
    /// Whether the motors are armed.
    pub armed: bool,
    /// Whether the vehicle reports that it is off the ground or moving.
    pub flying: bool,
    /// Whether the vehicle reports a failsafe or other critical condition.
    pub failsafe: bool,
    /// Flight mode name, for example `GUIDED`.
    pub mode: String,
    /// False when heartbeats have stopped arriving.
    pub link_ok: bool,
    /// Seconds since the last heartbeat from the vehicle.
    pub heartbeat_age_s: f32,
    /// Global position, if known.
    pub global: Option<GlobalPosition>,
    /// Local position, if known.
    pub local: Option<LocalPosition>,
    /// Attitude, if known.
    pub attitude: Option<Attitude>,
    /// Battery status, if known.
    pub battery: Option<Battery>,
    /// GPS status, if known.
    pub gps: Option<Gps>,
    /// Sensor and pre-arm health, if known.
    pub health: Option<Health>,
}

/// One text message sent by the vehicle, such as a pre-arm failure.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct StatusMessage {
    /// MAVLink `MAV_SEVERITY` value; 0 is most severe, 7 is debug.
    pub severity: u8,
    /// The message text.
    pub text: String,
    /// Seconds since the message arrived.
    pub age_s: f32,
}

/// One vehicle the server can hear, in brief.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct VehicleSummary {
    /// MAVLink system ID, used to address the vehicle in other tools.
    pub system_id: u8,
    /// The link the vehicle is heard on.
    pub link_id: u32,
    /// What kind of vehicle it is.
    pub kind: VehicleKind,
    /// Flight mode name.
    pub mode: String,
    /// Whether the motors are armed.
    pub armed: bool,
    /// False when no heartbeat has arrived recently.
    pub link_ok: bool,
}

/// One connection the server has open, or is trying to open.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LinkInfo {
    /// Number used to refer to the link.
    pub id: u32,
    /// The connection string it was opened with.
    pub address: String,
    /// Whether the port or socket is open now.
    pub open: bool,
    /// Why it could not be opened, while that is the case.
    pub error: Option<String>,
    /// System IDs of the vehicles heard on it.
    pub vehicles: Vec<u8>,
}

/// A parameter and its value.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Parameter {
    /// Full parameter name.
    pub name: String,
    /// Value in the parameter's own units.
    pub value: f32,
}

/// Where a movement command should take the vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MoveTarget {
    /// A latitude and longitude, at a height above home.
    Global {
        /// Latitude in degrees.
        lat_deg: f64,
        /// Longitude in degrees.
        lon_deg: f64,
        /// Height above home in metres.
        alt_rel_m: f32,
    },
    /// An offset from where the vehicle is now, along its own axes.
    BodyOffset {
        /// Metres ahead of the nose.
        forward_m: f32,
        /// Metres to the right.
        right_m: f32,
        /// Metres down; negative climbs.
        down_m: f32,
    },
}

/// One step of a mission, as MAVLink carries it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MissionItem {
    /// Position in the mission; 0 is the home position.
    pub seq: u16,
    /// `MAV_CMD` number, for example 16 for a waypoint.
    pub command: u16,
    /// `MAV_FRAME` number the altitude is given in.
    pub frame: u8,
    /// Command parameter 1.
    pub param1: f32,
    /// Command parameter 2.
    pub param2: f32,
    /// Command parameter 3.
    pub param3: f32,
    /// Command parameter 4.
    pub param4: f32,
    /// Latitude in degrees, for commands that have a position.
    pub lat_deg: f64,
    /// Longitude in degrees, for commands that have a position.
    pub lon_deg: f64,
    /// Altitude in metres, in the item's frame.
    pub alt_m: f32,
}
