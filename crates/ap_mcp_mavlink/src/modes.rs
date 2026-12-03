//! Vehicle classes and flight mode names.
//!
//! The tables follow `mode.h` in ArduCopter, Rover and ArduPlane.

use ap_mcp_core::VehicleKind;

use crate::ap::MavType;

const COPTER_MODES: &[(u32, &str)] = &[
    (0, "STABILIZE"),
    (1, "ACRO"),
    (2, "ALT_HOLD"),
    (3, "AUTO"),
    (4, "GUIDED"),
    (5, "LOITER"),
    (6, "RTL"),
    (7, "CIRCLE"),
    (9, "LAND"),
    (11, "DRIFT"),
    (13, "SPORT"),
    (14, "FLIP"),
    (15, "AUTOTUNE"),
    (16, "POSHOLD"),
    (17, "BRAKE"),
    (18, "THROW"),
    (19, "AVOID_ADSB"),
    (20, "GUIDED_NOGPS"),
    (21, "SMART_RTL"),
    (22, "FLOWHOLD"),
    (23, "FOLLOW"),
    (24, "ZIGZAG"),
    (25, "SYSTEMID"),
    (26, "AUTOROTATE"),
    (27, "AUTO_RTL"),
    (28, "TURTLE"),
];

const ROVER_MODES: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "ACRO"),
    (3, "STEERING"),
    (4, "HOLD"),
    (5, "LOITER"),
    (6, "FOLLOW"),
    (7, "SIMPLE"),
    (8, "DOCK"),
    (9, "CIRCLE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "SMART_RTL"),
    (15, "GUIDED"),
    (16, "INITIALISING"),
];

const PLANE_MODES: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "CIRCLE"),
    (2, "STABILIZE"),
    (3, "TRAINING"),
    (4, "ACRO"),
    (5, "FBWA"),
    (6, "FBWB"),
    (7, "CRUISE"),
    (8, "AUTOTUNE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "LOITER"),
    (13, "TAKEOFF"),
    (14, "AVOID_ADSB"),
    (15, "GUIDED"),
    (16, "INITIALISING"),
    (17, "QSTABILIZE"),
    (18, "QHOVER"),
    (19, "QLOITER"),
    (20, "QLAND"),
    (21, "QRTL"),
    (22, "QAUTOTUNE"),
    (23, "QACRO"),
    (24, "THERMAL"),
    (25, "LOITER_ALT_QLAND"),
    (26, "AUTOLAND"),
    (27, "GLIDE"),
];

/// The vehicle class a heartbeat's `MAV_TYPE` belongs to.
pub fn kind_from_mav_type(t: MavType) -> VehicleKind {
    match t {
        MavType::MAV_TYPE_QUADROTOR
        | MavType::MAV_TYPE_HEXAROTOR
        | MavType::MAV_TYPE_OCTOROTOR
        | MavType::MAV_TYPE_DECAROTOR
        | MavType::MAV_TYPE_DODECAROTOR
        | MavType::MAV_TYPE_TRICOPTER
        | MavType::MAV_TYPE_COAXIAL
        | MavType::MAV_TYPE_HELICOPTER
        | MavType::MAV_TYPE_GENERIC_MULTIROTOR => VehicleKind::Copter,
        MavType::MAV_TYPE_FIXED_WING
        | MavType::MAV_TYPE_VTOL_TAILSITTER_DUOROTOR
        | MavType::MAV_TYPE_VTOL_TAILSITTER_QUADROTOR
        | MavType::MAV_TYPE_VTOL_TILTROTOR
        | MavType::MAV_TYPE_VTOL_FIXEDROTOR
        | MavType::MAV_TYPE_VTOL_TAILSITTER
        | MavType::MAV_TYPE_VTOL_TILTWING => VehicleKind::Plane,
        MavType::MAV_TYPE_GROUND_ROVER | MavType::MAV_TYPE_SURFACE_BOAT => VehicleKind::Rover,
        MavType::MAV_TYPE_SUBMARINE => VehicleKind::Sub,
        _ => VehicleKind::Other,
    }
}

fn mode_table(kind: VehicleKind) -> &'static [(u32, &'static str)] {
    match kind {
        VehicleKind::Copter => COPTER_MODES,
        VehicleKind::Rover => ROVER_MODES,
        VehicleKind::Plane => PLANE_MODES,
        VehicleKind::Sub | VehicleKind::Other => &[],
    }
}

/// The number of a flight mode name on this kind of vehicle, if it has one.
pub fn mode_number(kind: VehicleKind, name: &str) -> Option<u32> {
    mode_table(kind)
        .iter()
        .find(|(_, known)| *known == name)
        .map(|(number, _)| *number)
}

/// The name of a flight mode number, or `MODE(<n>)` when it is not in the table.
pub fn mode_name(kind: VehicleKind, custom_mode: u32) -> String {
    mode_table(kind)
        .iter()
        .find(|(number, _)| *number == custom_mode)
        .map(|(_, name)| (*name).to_owned())
        .unwrap_or_else(|| format!("MODE({custom_mode})"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ap;

    #[test]
    fn copter_guided_is_named() {
        assert_eq!(mode_name(VehicleKind::Copter, 4), "GUIDED");
    }

    #[test]
    fn rover_guided_is_named() {
        assert_eq!(mode_name(VehicleKind::Rover, 15), "GUIDED");
    }

    #[test]
    fn plane_fbwa_is_named() {
        assert_eq!(mode_name(VehicleKind::Plane, 5), "FBWA");
    }

    #[test]
    fn unknown_numbers_do_not_panic() {
        assert_eq!(mode_name(VehicleKind::Copter, 999), "MODE(999)");
        assert_eq!(mode_name(VehicleKind::Other, 3), "MODE(3)");
    }

    #[test]
    fn quadrotor_is_a_copter() {
        assert_eq!(
            kind_from_mav_type(ap::MavType::MAV_TYPE_QUADROTOR),
            VehicleKind::Copter
        );
    }

    #[test]
    fn ground_rover_is_a_rover() {
        assert_eq!(
            kind_from_mav_type(ap::MavType::MAV_TYPE_GROUND_ROVER),
            VehicleKind::Rover
        );
    }
}
