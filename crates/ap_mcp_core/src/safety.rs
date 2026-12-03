//! The optional restrictions a call must pass before it reaches the vehicle.
//! None apply unless the server is started with them.

use crate::{Profile, SkillError, VehicleKind};

/// Bounds on what a movement may ask for. A bound that is `None` is not
/// applied. A request over a bound is refused, never quietly reduced.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Limits {
    /// Greatest height above home, in metres.
    pub max_altitude_m: Option<f32>,
    /// Greatest horizontal distance from where the vehicle's position
    /// estimate started, in metres.
    pub max_distance_m: Option<f32>,
    /// Greatest speed, in metres per second.
    pub max_speed_m_s: Option<f32>,
}

/// Prefixes of parameters that guard the vehicle (fences, failsafes, arming checks, avoidance,
/// the safety switch); writes to them are refused when [`Safety::protect_parameters`] is set.
pub const PROTECTED_PARAMETER_PREFIXES: &[&str] =
    &["FENCE_", "FS_", "ARMING_", "AFS_", "AVOID_", "BRD_SAFETY"];
/// Failsafe settings of a subsystem, such as `BATT_FS_LOW_ACT`, carry this in their name.
const FAILSAFE_MARKER: &str = "_FS_";
/// Protected parameters that no prefix covers: the throttle failsafe, the
/// automatic disarm, and the IDs the vehicle and its ground station go by.
const PROTECTED_PARAMETER_NAMES: &[&str] = &[
    "THR_FAILSAFE",
    "DISARM_DELAY",
    "SYSID_THISMAV",
    "SYSID_MYGCS",
    "SYSID_ENFORCE",
    "MAV_SYSID",
    "MAV_GCS_SYSID",
];

/// The modes each kind of vehicle flies by itself, which are all that may be
/// selected when [`Safety::autonomous_modes_only`] is set.
fn autonomous_modes(kind: VehicleKind) -> &'static [&'static str] {
    match kind {
        VehicleKind::Copter => &[
            "GUIDED",
            "LOITER",
            "BRAKE",
            "LAND",
            "RTL",
            "SMART_RTL",
            "AUTO",
        ],
        VehicleKind::Plane => &[
            "GUIDED", "LOITER", "RTL", "QLOITER", "QLAND", "QRTL", "AUTO",
        ],
        VehicleKind::Rover => &["GUIDED", "HOLD", "LOITER", "RTL", "SMART_RTL", "AUTO"],
        VehicleKind::Sub | VehicleKind::Other => &[],
    }
}

/// The restrictions the server was started with. The default is none: every
/// tool is offered, on any vehicle, with no limits.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Safety {
    /// The tool set on offer.
    pub profile: Profile,
    /// Whether skills that change the vehicle run only on a vehicle that
    /// reports itself as a simulator.
    pub simulators_only: bool,
    /// Whether only modes the autopilot flies by itself may be selected.
    pub autonomous_modes_only: bool,
    /// Whether parameters that guard the vehicle are kept from being changed.
    pub protect_parameters: bool,
    /// Bounds on movement.
    pub limits: Limits,
}

fn refused(tool: &str, reason: String) -> SkillError {
    SkillError::Refused {
        tool: tool.to_owned(),
        reason,
    }
}

impl Safety {
    /// Refuses a height above home that is not positive or is over the limit.
    pub fn check_altitude(&self, tool: &str, altitude_m: f32) -> Result<(), SkillError> {
        if !altitude_m.is_finite() || altitude_m <= 0.0 {
            return Err(refused(
                tool,
                format!("altitude must be above 0 m, got {altitude_m}"),
            ));
        }
        match self.limits.max_altitude_m {
            Some(max) if altitude_m > max => Err(refused(
                tool,
                format!("{altitude_m:.1} m is above the server's altitude limit of {max} m"),
            )),
            _ => Ok(()),
        }
    }

    /// Refuses a horizontal distance from the origin that is not a number or
    /// is over the limit.
    pub fn check_distance(&self, tool: &str, distance_m: f32) -> Result<(), SkillError> {
        if !distance_m.is_finite() {
            return Err(refused(
                tool,
                "the target's distance from the start point is not a number".to_owned(),
            ));
        }
        match self.limits.max_distance_m {
            Some(max) if distance_m > max => Err(refused(
                tool,
                format!(
                    "the target is {distance_m:.0} m from the start point, beyond the server's \
                     distance limit of {max} m"
                ),
            )),
            _ => Ok(()),
        }
    }

    /// Refuses a speed that is not positive or is over the limit.
    pub fn check_speed(&self, tool: &str, speed_m_s: f32) -> Result<(), SkillError> {
        if !speed_m_s.is_finite() || speed_m_s <= 0.0 {
            return Err(refused(
                tool,
                format!("speed must be above 0 m/s, got {speed_m_s}"),
            ));
        }
        match self.limits.max_speed_m_s {
            Some(max) if speed_m_s > max => Err(refused(
                tool,
                format!("{speed_m_s} m/s is above the server's speed limit of {max} m/s"),
            )),
            _ => Ok(()),
        }
    }

    /// Refuses a pilot-flown mode when only autonomous modes may be selected.
    pub fn check_mode(&self, tool: &str, kind: VehicleKind, mode: &str) -> Result<(), SkillError> {
        if !self.autonomous_modes_only {
            return Ok(());
        }
        let allowed = autonomous_modes(kind);
        if allowed.contains(&mode) {
            return Ok(());
        }
        let why = if allowed.is_empty() {
            format!(
                "the server was started with --autonomous-modes-only, which lists no modes \
                 for a {kind:?}"
            )
        } else {
            format!(
                "the server was started with --autonomous-modes-only, so on a {kind:?} it may \
                 select only {}",
                allowed.join(", ")
            )
        };
        Err(refused(tool, why))
    }

    /// Refuses a parameter that guards the vehicle when those are protected.
    pub fn check_parameter_write(&self, tool: &str, name: &str) -> Result<(), SkillError> {
        if !self.protect_parameters {
            return Ok(());
        }
        let protected = PROTECTED_PARAMETER_PREFIXES
            .iter()
            .any(|prefix| name.starts_with(prefix))
            || name.contains(FAILSAFE_MARKER)
            || PROTECTED_PARAMETER_NAMES.contains(&name);
        if protected {
            return Err(refused(
                tool,
                format!(
                    "{name} is a fence, failsafe, arming-check, avoidance or identity setting, \
                     and the server was started with --protect-parameters"
                ),
            ));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn limited() -> Safety {
        Safety {
            limits: Limits {
                max_altitude_m: Some(30.0),
                max_distance_m: Some(200.0),
                max_speed_m_s: Some(10.0),
            },
            ..Safety::default()
        }
    }

    #[test]
    fn nothing_is_restricted_by_default() {
        let safety = Safety::default();
        assert_eq!(safety.profile, Profile::Flight);
        assert!(!safety.simulators_only);
        assert!(safety.check_altitude("takeoff", 5000.0).is_ok());
        assert!(safety.check_distance("goto", 50_000.0).is_ok());
        assert!(safety.check_speed("set_speed", 80.0).is_ok());
        for mode in ["STABILIZE", "ACRO", "AUTO", "GUIDED"] {
            assert!(
                safety
                    .check_mode("set_mode", VehicleKind::Copter, mode)
                    .is_ok(),
                "{mode}"
            );
        }
        assert!(
            safety
                .check_mode("set_mode", VehicleKind::Sub, "MANUAL")
                .is_ok()
        );
        for name in ["DISARM_DELAY", "ARMING_CHECK", "FENCE_ENABLE"] {
            assert!(
                safety.check_parameter_write("set_parameter", name).is_ok(),
                "{name}"
            );
        }
    }

    #[test]
    fn an_altitude_over_the_limit_is_refused_with_the_limit() {
        let e = limited().check_altitude("takeoff", 31.0).unwrap_err();
        assert!(e.to_string().contains("30 m"), "{e}");
        assert!(limited().check_altitude("takeoff", 30.0).is_ok());
    }

    #[test]
    fn values_that_make_no_sense_are_refused_even_without_limits() {
        let safety = Safety::default();
        for bad in [0.0, -5.0, f32::NAN, f32::INFINITY] {
            assert!(safety.check_altitude("takeoff", bad).is_err(), "{bad}");
        }
        assert!(safety.check_distance("goto", f32::NAN).is_err());
        for bad in [0.0, -1.0, f32::NAN] {
            assert!(safety.check_speed("set_speed", bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn distance_and_speed_limits_are_enforced() {
        assert!(limited().check_distance("goto", 200.0).is_ok());
        assert!(limited().check_distance("goto", 201.0).is_err());
        assert!(limited().check_speed("set_speed", 10.0).is_ok());
        let e = limited().check_speed("set_speed", 10.5).unwrap_err();
        assert!(e.to_string().contains("10 m/s"), "{e}");
    }

    #[test]
    fn pilot_flown_modes_are_refused_when_only_autonomous_modes_are_allowed() {
        let safety = Safety {
            autonomous_modes_only: true,
            ..Safety::default()
        };
        for mode in ["STABILIZE", "ACRO", "ALT_HOLD", "FLIP"] {
            let e = safety
                .check_mode("set_mode", VehicleKind::Copter, mode)
                .unwrap_err();
            assert!(e.to_string().contains("--autonomous-modes-only"), "{e}");
        }
        for mode in ["RTL", "GUIDED", "AUTO"] {
            assert!(
                safety
                    .check_mode("set_mode", VehicleKind::Copter, mode)
                    .is_ok(),
                "{mode}"
            );
        }
        let e = safety
            .check_mode("set_mode", VehicleKind::Sub, "GUIDED")
            .unwrap_err();
        assert!(e.to_string().contains("no modes"), "{e}");
    }

    #[test]
    fn guarding_parameters_cannot_be_written_when_protected() {
        let safety = Safety {
            protect_parameters: true,
            ..Safety::default()
        };
        for name in [
            "FENCE_ENABLE",
            "FS_THR_ENABLE",
            "ARMING_CHECK",
            "BATT_FS_LOW_ACT",
            "BATT2_FS_CRT_ACT",
            "THR_FAILSAFE",
            "AFS_ENABLE",
            "AVOID_ENABLE",
            "DISARM_DELAY",
            "SYSID_THISMAV",
            "MAV_SYSID",
            "BRD_SAFETY_DEFLT",
        ] {
            let e = safety
                .check_parameter_write("set_parameter", name)
                .unwrap_err();
            assert!(e.to_string().contains("--protect-parameters"), "{e}");
        }
        assert!(
            safety
                .check_parameter_write("set_parameter", "WP_SPD")
                .is_ok()
        );
    }
}
