//! How the backend reaches vehicles and presents itself on a link.

use std::time::Duration;

use mavlink::ConnectionAddress;

/// System ID this server sends from as a companion computer.
pub const DEFAULT_SOURCE_SYSTEM: u8 = 250;
/// System ID this server sends from as a ground station.
pub const DEFAULT_GCS_SOURCE_SYSTEM: u8 = 254;
/// Telemetry rate requested from the vehicle unless told otherwise, in hertz.
pub const DEFAULT_TELEMETRY_HZ: f32 = 4.0;
/// Longest parameter name MAVLink can carry, in bytes.
pub const MAX_PARAM_NAME_LEN: usize = 16;

/// System ID ground stations use by convention.
const GCS_SYSTEM_ID: u8 = 255;
/// System ID that addresses every system at once.
const BROADCAST_SYSTEM_ID: u8 = 0;
/// `MAV_COMP_ID_ONBOARD_COMPUTER`.
const COMPANION_COMPONENT: u8 = 191;
/// `MAV_COMP_ID_MISSIONPLANNER`, the component ID ground stations use.
const GCS_COMPONENT: u8 = 190;
const DEFAULT_STREAM_CHECK_DELAY: Duration = Duration::from_secs(2);
const DEFAULT_REQUEST_TIMEOUT: Duration = Duration::from_secs(1);
const DEFAULT_REQUEST_ATTEMPTS: u32 = 3;
const DEFAULT_SIMULATOR_CHECK_LIFETIME: Duration = Duration::from_secs(30);

/// What this server tells the vehicle it is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Role {
    /// A companion computer on the vehicle or beside it. A ground station on
    /// the same link keeps its own role, and its failsafe keeps working.
    #[default]
    Companion,
    /// A ground station.
    Gcs,
}

impl Role {
    /// The system ID used for this role unless another is given.
    pub fn default_source_system(self) -> u8 {
        match self {
            Role::Companion => DEFAULT_SOURCE_SYSTEM,
            Role::Gcs => DEFAULT_GCS_SOURCE_SYSTEM,
        }
    }

    pub(crate) fn component(self) -> u8 {
        match self {
            Role::Companion => COMPANION_COMPONENT,
            Role::Gcs => GCS_COMPONENT,
        }
    }
}

/// Checks that a connection string has a form this backend can open, without opening it.
pub fn validate_address(address: &str) -> Result<(), String> {
    ConnectionAddress::parse_address(address)
        .map(|_| ())
        .map_err(|e| {
            format!(
                "'{address}' is not a connection string this server understands ({e}). Use \
             udpin:<ip>:<port>, udpout:<ip>:<port>, tcpout:<ip>:<port>, tcpin:<ip>:<port> or \
             serial:<device>:<baud>, for example udpin:0.0.0.0:14550"
            )
        })
}

/// Checks that a system ID is one this server may send from in `role`. Only a
/// ground station may use 255: a companion using it would mask the loss of the real one.
pub fn validate_source_system(id: u8, role: Role) -> Result<(), String> {
    match (id, role) {
        (GCS_SYSTEM_ID, Role::Companion) => Err(format!(
            "{GCS_SYSTEM_ID} is the ground station's system id. The vehicle would take this \
             server's heartbeat for the ground station's and its ground-station failsafe \
             would not trigger when the real one is lost. Choose another id, or start the \
             server in the gcs role if it is the ground station."
        )),
        (BROADCAST_SYSTEM_ID, _) => Err(format!(
            "{BROADCAST_SYSTEM_ID} addresses every system and cannot be used as a sender id"
        )),
        _ => Ok(()),
    }
}

/// How to reach a vehicle and how to behave on the link.
#[derive(Debug, Clone)]
pub struct MavlinkOptions {
    /// Connection string, for example `udpin:0.0.0.0:14550`,
    /// `tcpout:127.0.0.1:5760` or `serial:/dev/ttyACM0:115200`.
    pub address: String,
    /// What this server tells the vehicle it is.
    pub role: Role,
    /// MAVLink system ID this server sends from. 0 is refused, and so is 255
    /// unless the role is ground station.
    pub source_system: u8,
    /// MAVLink component ID this server sends from.
    pub source_component: u8,
    /// Rate at which missing telemetry is requested from the vehicle, in
    /// hertz. Zero means never request any.
    pub telemetry_hz: f32,
    /// How long to listen after finding the vehicle before deciding which
    /// telemetry messages are missing.
    pub stream_check_delay: Duration,
    /// How long one attempt at a request waits for the vehicle's reply.
    pub request_timeout: Duration,
    /// How many times a request is sent before giving up.
    pub request_attempts: u32,
    /// Whether anything that changes a vehicle is refused unless the vehicle
    /// is a simulator. False unless the server was asked for it.
    pub simulators_only: bool,
    /// How long a vehicle's answer to "are you a simulator?" is trusted
    /// before it is asked again.
    pub simulator_check_lifetime: Duration,
}

impl MavlinkOptions {
    /// Default options, as a companion computer, for the given connection string.
    pub fn new(address: impl Into<String>) -> Self {
        Self::with_role(address, Role::default())
    }

    /// Default options for the given connection string and role.
    pub fn with_role(address: impl Into<String>, role: Role) -> Self {
        Self {
            address: address.into(),
            role,
            source_system: role.default_source_system(),
            source_component: role.component(),
            telemetry_hz: DEFAULT_TELEMETRY_HZ,
            stream_check_delay: DEFAULT_STREAM_CHECK_DELAY,
            request_timeout: DEFAULT_REQUEST_TIMEOUT,
            request_attempts: DEFAULT_REQUEST_ATTEMPTS,
            simulators_only: false,
            simulator_check_lifetime: DEFAULT_SIMULATOR_CHECK_LIFETIME,
        }
    }

    /// The same behaviour on another address.
    pub(crate) fn at(&self, address: &str) -> Self {
        Self {
            address: address.to_owned(),
            ..self.clone()
        }
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        validate_address(&self.address)?;
        validate_source_system(self.source_system, self.role)?;
        if !self.telemetry_hz.is_finite() || self.telemetry_hz < 0.0 {
            return Err(format!(
                "telemetry rate must be zero or a positive number of hertz, got {}",
                self.telemetry_hz
            ));
        }
        Ok(())
    }

    /// The longest a request can take before it is reported as timed out.
    pub(crate) fn request_patience(&self) -> Duration {
        self.request_timeout * self.request_attempts
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_companion_may_not_use_the_ground_station_id_but_a_ground_station_may() {
        assert!(validate_source_system(255, Role::Companion).is_err());
        assert!(validate_source_system(255, Role::Gcs).is_ok());
        assert!(validate_source_system(0, Role::Gcs).is_err());
    }

    #[test]
    fn each_role_has_its_own_default_identity() {
        let companion = MavlinkOptions::new("udpin:0.0.0.0:14550");
        assert_eq!(
            (companion.source_system, companion.source_component),
            (250, 191)
        );
        let gcs = MavlinkOptions::with_role("udpin:0.0.0.0:14550", Role::Gcs);
        assert_eq!((gcs.source_system, gcs.source_component), (254, 190));
    }
}
