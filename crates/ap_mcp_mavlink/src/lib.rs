//! Vehicle backend that talks to ArduPilot over MAVLink.

mod backend;
mod cache;
mod command;
mod link;
mod mission;
mod modes;
mod options;
mod params;
mod target;

pub use mavlink::dialects::ardupilotmega as ap;

pub use backend::MavlinkBackend;
pub use cache::{Fleet, LINK_STALE_AFTER, STATUS_HISTORY, StateCache};
pub use modes::{kind_from_mav_type, mode_name, mode_number};
pub use options::{
    DEFAULT_GCS_SOURCE_SYSTEM, DEFAULT_SOURCE_SYSTEM, DEFAULT_TELEMETRY_HZ, MAX_PARAM_NAME_LEN,
    MavlinkOptions, Role, validate_address, validate_source_system,
};
