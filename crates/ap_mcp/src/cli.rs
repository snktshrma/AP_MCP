//! Command-line arguments.

use std::path::PathBuf;
use std::time::Duration;

use ap_mcp_core::{Limits, Profile, Safety};
use ap_mcp_mavlink::{
    DEFAULT_TELEMETRY_HZ, MavlinkOptions, Role, validate_address, validate_source_system,
};
use clap::{Parser, ValueEnum};

use crate::param_docs::DocSource;

const DEFAULT_MOTION_WAIT_S: f32 = 30.0;

/// Arguments accepted by the `ap_mcp` binary.
#[derive(Debug, Parser)]
#[command(name = "ap_mcp", version, about = "ArduPilot MCP server")]
pub struct Cli {
    /// MAVLink address, e.g. udpin:0.0.0.0:14550, tcpout:127.0.0.1:5762, serial:COM5:115200
    #[arg(
        long,
        env = "AP_MCP_CONNECTION",
        default_value = "udpin:0.0.0.0:14550",
        value_parser = parse_connection
    )]
    pub connection: String,

    /// Tool set to expose: `flight` can arm, fly and configure; `readonly` only reads.
    #[arg(long, value_enum, default_value = "flight")]
    pub profile: ProfileArg,

    /// Restriction: tools that change the vehicle only work on a simulator.
    #[arg(long)]
    pub simulators_only: bool,

    /// Restriction: set_mode selects only modes the autopilot flies by itself.
    #[arg(long)]
    pub autonomous_modes_only: bool,

    /// Restriction: fence, failsafe, arming-check, avoidance and system-ID
    /// parameters cannot be changed.
    #[arg(long)]
    pub protect_parameters: bool,

    /// Restriction: greatest height above home a tool may ask for, in metres. No limit unless set.
    #[arg(long, value_parser = parse_positive)]
    pub max_altitude_m: Option<f32>,

    /// Restriction: greatest distance from the start point a tool may ask for, in metres.
    /// No limit unless set.
    #[arg(long, value_parser = parse_positive)]
    pub max_distance_m: Option<f32>,

    /// Restriction: greatest speed a tool may ask for, in metres per second. No limit unless set.
    #[arg(long, value_parser = parse_positive)]
    pub max_speed_m_s: Option<f32>,

    /// How long a movement tool waits for the vehicle to arrive before
    /// returning what has happened so far, in seconds.
    #[arg(long, default_value_t = DEFAULT_MOTION_WAIT_S, value_parser = parse_not_negative)]
    pub motion_wait_s: f32,

    /// What the server tells the vehicle it is: a companion computer or a ground station.
    #[arg(long, value_enum, default_value = "companion")]
    pub role: RoleArg,

    /// MAVLink system id this server sends from. Defaults to 250 as a
    /// companion and 254 as a ground station. A companion may not use 255.
    #[arg(long)]
    pub source_system: Option<u8>,

    /// Rate in hertz at which telemetry the vehicle is not already sending is requested.
    /// 0 never requests any, leaving stream rates exactly as the ground station set them.
    #[arg(long, default_value_t = DEFAULT_TELEMETRY_HZ, value_parser = parse_not_negative)]
    pub telemetry_hz: f32,

    /// A parameter documentation file (apm.pdef.json) to use instead of downloading one.
    #[arg(long, conflicts_with = "no_param_docs")]
    pub param_docs: Option<PathBuf>,

    /// Never download parameter documentation. search_parameters then has
    /// nothing to search and set_parameter does not check ranges.
    #[arg(long)]
    pub no_param_docs: bool,

    /// Log level written to stderr: error, warn, info, debug, trace
    #[arg(long, default_value = "info")]
    pub log_level: String,
}

impl Cli {
    /// The safety settings these arguments ask for.
    pub fn safety(&self) -> Safety {
        Safety {
            profile: self.profile.into(),
            simulators_only: self.simulators_only,
            autonomous_modes_only: self.autonomous_modes_only,
            protect_parameters: self.protect_parameters,
            limits: Limits {
                max_altitude_m: self.max_altitude_m,
                max_distance_m: self.max_distance_m,
                max_speed_m_s: self.max_speed_m_s,
            },
        }
    }

    /// The MAVLink options these arguments ask for, or why they cannot be used together.
    pub fn mavlink_options(&self) -> Result<MavlinkOptions, String> {
        let role = self.role.into();
        let mut options = MavlinkOptions::with_role(&self.connection, role);
        if let Some(id) = self.source_system {
            validate_source_system(id, role)?;
            options.source_system = id;
        }
        options.telemetry_hz = self.telemetry_hz;
        options.simulators_only = self.simulators_only;
        Ok(options)
    }

    /// How long a movement tool waits for the vehicle to arrive.
    pub fn motion_wait(&self) -> Duration {
        Duration::from_secs_f32(self.motion_wait_s)
    }

    /// Where parameter documentation comes from.
    pub fn doc_source(&self) -> DocSource {
        match (&self.param_docs, self.no_param_docs) {
            (Some(path), _) => DocSource::File(path.clone()),
            (None, true) => DocSource::Off,
            (None, false) => DocSource::Download,
        }
    }
}

/// The `--profile` choices.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum ProfileArg {
    /// Tools that only read from the vehicle.
    Readonly,
    /// Every tool, including those that arm, fly and configure.
    Flight,
}

impl From<ProfileArg> for Profile {
    fn from(arg: ProfileArg) -> Self {
        match arg {
            ProfileArg::Readonly => Profile::Readonly,
            ProfileArg::Flight => Profile::Flight,
        }
    }
}

/// The `--role` choices.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum RoleArg {
    /// A companion computer; a ground station on the link keeps its role.
    Companion,
    /// A ground station.
    Gcs,
}

impl From<RoleArg> for Role {
    fn from(arg: RoleArg) -> Self {
        match arg {
            RoleArg::Companion => Role::Companion,
            RoleArg::Gcs => Role::Gcs,
        }
    }
}

fn parse_connection(text: &str) -> Result<String, String> {
    validate_address(text)?;
    Ok(text.to_owned())
}

fn parse_not_negative(text: &str) -> Result<f32, String> {
    match text.parse::<f32>() {
        Ok(value) if value.is_finite() && value >= 0.0 => Ok(value),
        _ => Err(format!("'{text}' is not zero or a positive number")),
    }
}

fn parse_positive(text: &str) -> Result<f32, String> {
    match text.parse::<f32>() {
        Ok(value) if value.is_finite() && value > 0.0 => Ok(value),
        _ => Err(format!("'{text}' is not a positive number")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(args: &[&str]) -> Result<Cli, clap::Error> {
        Cli::try_parse_from([&["ap_mcp"], args].concat())
    }

    #[test]
    fn defaults_are_full_access_on_the_standard_udp_port() {
        let c = parse(&[]).unwrap();
        assert_eq!(c.connection, "udpin:0.0.0.0:14550");
        assert_eq!(c.safety(), Safety::default());
        assert_eq!(c.safety().profile, Profile::Flight);
        assert_eq!(c.safety().limits, Limits::default());
        let options = c.mavlink_options().unwrap();
        assert_eq!(
            (options.source_system, options.source_component),
            (250, 191)
        );
        assert!(!options.simulators_only);
        assert_eq!(c.doc_source(), DocSource::Download);
        assert_eq!(c.motion_wait(), Duration::from_secs(30));
    }

    #[test]
    fn each_restriction_is_switched_on_by_its_own_flag() {
        let c = parse(&[
            "--profile",
            "readonly",
            "--max-altitude-m",
            "50",
            "--autonomous-modes-only",
            "--protect-parameters",
        ]);
        let safety = c.unwrap().safety();
        assert_eq!(safety.profile, Profile::Readonly);
        assert!(safety.autonomous_modes_only && safety.protect_parameters);
        assert!(!safety.simulators_only);
        assert_eq!(safety.limits.max_altitude_m, Some(50.0));
        assert_eq!(safety.limits.max_distance_m, None);
        assert_eq!(safety.limits.max_speed_m_s, None);

        let simulated = parse(&["--simulators-only"]).unwrap();
        assert!(simulated.safety().simulators_only);
        assert!(simulated.mavlink_options().unwrap().simulators_only);
    }

    #[test]
    fn the_connection_can_also_come_from_the_environment() {
        use clap::CommandFactory;
        let command = Cli::command();
        let connection = command
            .get_arguments()
            .find(|arg| arg.get_id() == "connection")
            .unwrap();
        assert_eq!(
            connection.get_env().and_then(|name| name.to_str()),
            Some("AP_MCP_CONNECTION")
        );
    }

    #[test]
    fn an_unknown_profile_is_rejected() {
        assert!(parse(&["--profile", "everything"]).is_err());
    }

    #[test]
    fn limits_must_be_positive() {
        assert!(parse(&["--max-altitude-m", "0"]).is_err());
        assert!(parse(&["--max-speed-m-s", "-1"]).is_err());
        assert!(parse(&["--max-distance-m", "nan"]).is_err());
    }

    #[test]
    fn a_companion_may_not_send_as_the_ground_station() {
        let c = parse(&["--source-system", "255"]).unwrap();
        assert!(c.mavlink_options().unwrap_err().contains("ground station"));
        let gcs = parse(&["--role", "gcs", "--source-system", "255"]).unwrap();
        assert_eq!(gcs.mavlink_options().unwrap().source_system, 255);
        assert!(
            parse(&["--source-system", "0"])
                .unwrap()
                .mavlink_options()
                .is_err()
        );
    }

    #[test]
    fn the_ground_station_role_has_its_own_identity() {
        let options = parse(&["--role", "gcs"])
            .unwrap()
            .mavlink_options()
            .unwrap();
        assert_eq!(options.role, Role::Gcs);
        assert_eq!(
            (options.source_system, options.source_component),
            (254, 190)
        );
    }

    #[test]
    fn a_malformed_connection_string_is_rejected_at_start_up() {
        assert!(parse(&["--connection", "COM5"]).is_err());
    }

    #[test]
    fn telemetry_rate_defaults_to_four_hertz_and_may_be_zero() {
        assert_eq!(parse(&[]).unwrap().telemetry_hz, 4.0);
        assert_eq!(parse(&["--telemetry-hz", "0"]).unwrap().telemetry_hz, 0.0);
        assert!(parse(&["--telemetry-hz", "-1"]).is_err());
    }

    #[test]
    fn parameter_documentation_can_come_from_a_file_or_be_switched_off() {
        let file = parse(&["--param-docs", "/tmp/apm.pdef.json"]).unwrap();
        assert_eq!(
            file.doc_source(),
            DocSource::File("/tmp/apm.pdef.json".into())
        );
        assert_eq!(
            parse(&["--no-param-docs"]).unwrap().doc_source(),
            DocSource::Off
        );
        assert!(parse(&["--param-docs", "x", "--no-param-docs"]).is_err());
    }
}
