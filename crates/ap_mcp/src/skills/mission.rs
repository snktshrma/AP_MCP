//! Skills that read and write the mission stored on the vehicle.

use ap_mcp_core::{
    Capability, MissionItem, SafetyClass, Skill, SkillContext, SkillError, SkillInfo, SkillOutput,
    VehicleState,
};
use async_trait::async_trait;
use schemars::JsonSchema;
use serde::Deserialize;
use serde_json::{Value, json};

use super::common::{AUTO, VehicleArgs, invalid_args, offset_m, recent_position, refused};

/// `MAV_CMD` numbers and the names this server gives them. A command without
/// a name here is given and shown by its number.
const COMMANDS: &[(u16, &str)] = &[
    (WAYPOINT, "WAYPOINT"),
    (LOITER_UNLIM, "LOITER_UNLIM"),
    (LOITER_TURNS, "LOITER_TURNS"),
    (LOITER_TIME, "LOITER_TIME"),
    (RETURN_TO_LAUNCH, "RETURN_TO_LAUNCH"),
    (LAND, "LAND"),
    (TAKEOFF, "TAKEOFF"),
    (DELAY, "DELAY"),
    (DO_JUMP, "DO_JUMP"),
    (DO_CHANGE_SPEED, "DO_CHANGE_SPEED"),
    (DO_LAND_START, "DO_LAND_START"),
    (31, "LOITER_TO_ALT"),
    (82, "SPLINE_WAYPOINT"),
    (92, "GUIDED_ENABLE"),
    (94, "PAYLOAD_PLACE"),
    (112, "CONDITION_DELAY"),
    (114, "CONDITION_DISTANCE"),
    (115, "CONDITION_YAW"),
    (179, "DO_SET_HOME"),
    (181, "DO_SET_RELAY"),
    (182, "DO_REPEAT_RELAY"),
    (183, "DO_SET_SERVO"),
    (184, "DO_REPEAT_SERVO"),
    (201, "DO_SET_ROI"),
    (205, "DO_MOUNT_CONTROL"),
    (206, "DO_SET_CAM_TRIGG_DIST"),
    (207, "DO_FENCE_ENABLE"),
    (208, "DO_PARACHUTE"),
    (211, "DO_GRIPPER"),
    (218, "DO_AUX_FUNCTION"),
];
/// Commands whose latitude, longitude and altitude place the vehicle.
const POSITION_COMMANDS: &[u16] = &[
    WAYPOINT,
    LOITER_UNLIM,
    LOITER_TURNS,
    LOITER_TIME,
    LAND,
    TAKEOFF,
];
/// Commands that circle a point, at the radius in parameter 3.
const LOITER_COMMANDS: &[u16] = &[LOITER_UNLIM, LOITER_TURNS, LOITER_TIME];
const WAYPOINT: u16 = 16;
const LOITER_UNLIM: u16 = 17;
const LOITER_TURNS: u16 = 18;
const LOITER_TIME: u16 = 19;
const RETURN_TO_LAUNCH: u16 = 20;
const LAND: u16 = 21;
const TAKEOFF: u16 = 22;
const DELAY: u16 = 93;
const DO_JUMP: u16 = 177;
const DO_CHANGE_SPEED: u16 = 178;
const DO_LAND_START: u16 = 189;

/// `MAV_FRAME` numbers and the names this server gives them when reading a mission.
const FRAMES: &[(u8, &str)] = &[
    (FRAME_RELATIVE, FRAME_RELATIVE_NAME),
    (FRAME_AMSL, "amsl"),
    (FRAME_TERRAIN, "terrain"),
];
const FRAME_AMSL: u8 = 0;
const FRAME_RELATIVE: u8 = 3;
const FRAME_TERRAIN: u8 = 10;
const FRAME_RELATIVE_NAME: &str = "relative";
/// `MAV_FRAME_MISSION`, for commands that have no position.
const FRAME_MISSION: u8 = 2;

/// Refuses to change the mission under a vehicle that is flying it.
fn require_not_flying_the_mission(tool: &str, state: &VehicleState) -> Result<(), SkillError> {
    if state.mode == AUTO && state.armed {
        return Err(refused(
            tool,
            "the vehicle is armed in AUTO, flying the stored mission; change mode first",
        ));
    }
    Ok(())
}

/// The name `table` gives a number, or the number itself when it has none.
fn name_in<T: PartialEq + ToString>(table: &[(T, &str)], number: T) -> String {
    table
        .iter()
        .find(|(known, _)| *known == number)
        .map_or_else(|| number.to_string(), |(_, name)| (*name).to_owned())
}

/// The number `table` gives a name, ignoring case.
fn number_in<T: Copy>(table: &[(T, &str)], wanted: &str) -> Option<T> {
    table
        .iter()
        .find(|(_, name)| name.eq_ignore_ascii_case(wanted))
        .map(|(number, _)| *number)
}

/// One mission item as the tools show it.
fn item_json(item: &MissionItem) -> Value {
    json!({
        "seq": item.seq,
        "command": name_in(COMMANDS, item.command),
        "lat_deg": item.lat_deg,
        "lon_deg": item.lon_deg,
        "alt_m": item.alt_m,
        "frame": name_in(FRAMES, item.frame),
        "param1": item.param1,
        "param2": item.param2,
        "param3": item.param3,
        "param4": item.param4,
    })
}

unit_skill! {
    /// Downloads the mission.
    GetMission = "get_mission"
}

#[async_trait]
impl Skill for GetMission {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Download the mission stored on the vehicle, under `items`. Item 0 \
                is the home position; the mission proper starts at item 1. Each item has a \
                command (a name such as WAYPOINT, or a MAV_CMD number), latitude and \
                longitude in degrees, altitude in metres in its frame (relative to home, \
                amsl or terrain) and the command's four numbered parameters.",
            class: SafetyClass::Read,
            capability: Capability::Mission,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let items = ctx.backend.mission(args.system_id).await?;
        let steps = items.len().saturating_sub(1);
        Ok(SkillOutput {
            summary: match steps {
                0 => "The vehicle has no mission".to_owned(),
                steps => format!("The mission has {steps} item(s) after home"),
            },
            data: json!({ "items": items.iter().map(item_json).collect::<Vec<_>>() }),
        })
    }
}

/// One step of a mission to upload.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MissionItemArg {
    /// What to do, as a name such as WAYPOINT, TAKEOFF, LAND, RETURN_TO_LAUNCH,
    /// LOITER_TIME, DO_CHANGE_SPEED, DO_JUMP, DO_SET_SERVO, DO_SET_RELAY,
    /// DO_FENCE_ENABLE or DO_SET_HOME, or as any MAV_CMD number, for example "183".
    pub command: String,
    /// Latitude in degrees, for commands with a position.
    pub lat_deg: Option<f64>,
    /// Longitude in degrees, for commands with a position.
    pub lon_deg: Option<f64>,
    /// Height in metres, measured from what `frame` says.
    pub alt_m: Option<f32>,
    /// What alt_m is measured from: relative (above home, the default), amsl or terrain.
    pub frame: Option<String>,
    /// Command parameter 1, for example seconds to wait at a WAYPOINT or LOITER_TIME.
    pub param1: Option<f32>,
    /// Command parameter 2.
    pub param2: Option<f32>,
    /// Command parameter 3.
    pub param3: Option<f32>,
    /// Command parameter 4, for example the heading at a WAYPOINT.
    pub param4: Option<f32>,
}

/// Arguments for [`SetMission`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetMissionArgs {
    /// The mission in order. Leave out the home position; it is added automatically.
    pub items: Vec<MissionItemArg>,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

unit_skill! {
    /// Replaces the mission.
    SetMission = "set_mission"
}

impl SetMission {
    /// Turns one argument into a mission item, checking it against the limits.
    fn item(
        ctx: &SkillContext,
        state: &VehicleState,
        seq: u16,
        arg: &MissionItemArg,
    ) -> Result<MissionItem, SkillError> {
        let bad = |reason: String| invalid_args(Self::NAME, format!("item {seq}: {reason}"));
        let wanted = arg.command.trim();
        let Some(command) = number_in(COMMANDS, wanted).or_else(|| wanted.parse().ok()) else {
            let known: Vec<&str> = COMMANDS.iter().map(|(_, name)| *name).collect();
            return Err(bad(format!(
                "'{}' is not a command name or MAV_CMD number; the names are {}",
                arg.command,
                known.join(", ")
            )));
        };
        let wanted_frame = arg
            .frame
            .as_deref()
            .map(str::trim)
            .filter(|frame| !frame.is_empty())
            .unwrap_or(FRAME_RELATIVE_NAME);
        let Some(position_frame) = number_in(FRAMES, wanted_frame) else {
            return Err(bad(format!(
                "frame must be relative, amsl or terrain, got '{wanted_frame}'"
            )));
        };
        let relative = position_frame == FRAME_RELATIVE;
        if !relative && ctx.safety.limits.max_altitude_m.is_some() {
            return Err(refused(
                Self::NAME,
                format!(
                    "item {seq}: a height in the {wanted_frame} frame cannot be checked against \
                     the server's altitude limit; give it relative to home"
                ),
            ));
        }

        let placed = arg.lat_deg.is_some() || arg.lon_deg.is_some() || arg.alt_m.is_some();
        let positioned = POSITION_COMMANDS.contains(&command) || placed;
        let frame = if positioned {
            position_frame
        } else {
            FRAME_MISSION
        };
        let (lat_deg, lon_deg) = (arg.lat_deg.unwrap_or(0.0), arg.lon_deg.unwrap_or(0.0));
        let alt_m = arg.alt_m.unwrap_or(0.0);
        let param2 = arg.param2.unwrap_or(0.0);
        let param3 = arg.param3.unwrap_or(0.0);

        if command == WAYPOINT && (arg.lat_deg.is_none() || arg.lon_deg.is_none()) {
            return Err(bad("a WAYPOINT needs lat_deg and lon_deg".to_owned()));
        }
        if command == DO_CHANGE_SPEED {
            ctx.safety.check_speed(Self::NAME, param2)?;
        }
        // A height of 0 on anything but a take-off means "keep the current height".
        if positioned && relative && (command == TAKEOFF || alt_m != 0.0) {
            ctx.safety.check_altitude(Self::NAME, alt_m)?;
        }
        let has_position = lat_deg != 0.0 || lon_deg != 0.0;
        let radius_m = if LOITER_COMMANDS.contains(&command) {
            param3.abs()
        } else {
            0.0
        };
        if positioned && (has_position || radius_m > 0.0) {
            let (global, local) = recent_position(Self::NAME, state)?;
            // With no position of its own, the item happens where the vehicle is.
            let (north_m, east_m) = if has_position {
                offset_m((global.lat_deg, global.lon_deg), (lat_deg, lon_deg))
            } else {
                (0.0, 0.0)
            };
            let from_start_m = (local.north_m + north_m).hypot(local.east_m + east_m);
            ctx.safety
                .check_distance(Self::NAME, from_start_m + radius_m)?;
        }
        Ok(MissionItem {
            seq,
            command,
            frame,
            param1: arg.param1.unwrap_or(0.0),
            param2,
            param3,
            param4: arg.param4.unwrap_or(0.0),
            lat_deg,
            lon_deg,
            alt_m,
        })
    }
}

#[async_trait]
impl Skill for SetMission {
    type Args = SetMissionArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Replace the mission stored on the vehicle with the given items, \
                in order. The home position is added automatically as item 0, so the first \
                item given becomes item 1. Uploading does not start the mission. Any \
                mission command can be given, by name or MAV_CMD number, with its four \
                numbered parameters. If the server was started with limits, every position \
                and speed is checked against them and the whole mission is refused if any \
                item is outside them. Refused while the vehicle is armed in AUTO. The mission is \
                read back afterwards and returned under `items`.",
            class: SafetyClass::Configure,
            capability: Capability::Mission,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: SetMissionArgs,
    ) -> Result<SkillOutput, SkillError> {
        if args.items.is_empty() {
            return Err(invalid_args(
                Self::NAME,
                "give at least one item, or use clear_mission to remove the mission".to_owned(),
            ));
        }
        let state = ctx.backend.state(args.system_id).await?;
        require_not_flying_the_mission(Self::NAME, &state)?;
        // The vehicle keeps its own home; this placeholder only fills slot 0.
        let home = state.global.as_ref();
        let mut items = vec![MissionItem {
            seq: 0,
            command: WAYPOINT,
            frame: FRAME_AMSL,
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            lat_deg: home.map_or(0.0, |g| g.lat_deg),
            lon_deg: home.map_or(0.0, |g| g.lon_deg),
            alt_m: home.map_or(0.0, |g| g.alt_amsl_m),
        }];
        for (seq, arg) in (1u16..).zip(&args.items) {
            items.push(Self::item(ctx, &state, seq, arg)?);
        }
        ctx.backend.set_mission(args.system_id, &items).await?;
        let stored = ctx.backend.mission(args.system_id).await?;
        Ok(SkillOutput {
            summary: format!(
                "Uploaded {} item(s); the vehicle now holds {} after home",
                args.items.len(),
                stored.len().saturating_sub(1)
            ),
            data: json!({ "items": stored.iter().map(item_json).collect::<Vec<_>>() }),
        })
    }
}

unit_skill! {
    /// Removes the mission.
    ClearMission = "clear_mission"
}

#[async_trait]
impl Skill for ClearMission {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Remove the mission stored on the vehicle. This cannot be undone; \
                download it with get_mission first if it may be wanted again.",
            class: SafetyClass::Configure,
            capability: Capability::Mission,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let state = ctx.backend.state(args.system_id).await?;
        require_not_flying_the_mission(Self::NAME, &state)?;
        ctx.backend.clear_mission(args.system_id).await?;
        Ok(SkillOutput {
            summary: "Mission cleared".to_owned(),
            data: json!({ "cleared": true }),
        })
    }
}

unit_skill! {
    /// Chooses the item the mission continues from.
    SetCurrentMissionItem = "set_current_mission_item"
}

/// Arguments for [`SetCurrentMissionItem`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetCurrentMissionItemArgs {
    /// The item to continue from; 1 is the first item after home.
    pub seq: u16,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for SetCurrentMissionItem {
    type Args = SetCurrentMissionItemArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Choose the mission item the vehicle continues from; 1 is the \
                first item after home. Refused while the vehicle is armed in AUTO, where it \
                would head for that item at once.",
            class: SafetyClass::Actuate,
            capability: Capability::Mission,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: SetCurrentMissionItemArgs,
    ) -> Result<SkillOutput, SkillError> {
        let state = ctx.backend.state(args.system_id).await?;
        require_not_flying_the_mission(Self::NAME, &state)?;
        ctx.backend
            .set_current_mission_item(args.system_id, args.seq)
            .await?;
        Ok(SkillOutput {
            summary: format!("The mission will continue from item {}", args.seq),
            data: json!({ "seq": args.seq }),
        })
    }
}

#[cfg(test)]
mod tests {
    use ap_mcp_core::{FakeBackend, GlobalPosition, LocalPosition, Safety, SkillError};
    use serde_json::json;

    use crate::skills::common::testing::{call_with, fly};

    fn located() -> FakeBackend {
        let mut state = FakeBackend::default_state();
        state.global = Some(GlobalPosition {
            lat_deg: -35.363_262,
            lon_deg: 149.165_237,
            alt_amsl_m: 584.0,
            alt_rel_m: 0.0,
            age_s: 0.0,
        });
        state.local = Some(LocalPosition {
            north_m: 0.0,
            east_m: 0.0,
            down_m: 0.0,
            age_s: 0.0,
        });
        FakeBackend::new().with_state(state)
    }

    fn square() -> serde_json::Value {
        json!({"items": [
            {"command": "TAKEOFF", "alt_m": 10},
            {"command": "waypoint", "lat_deg": -35.362_762, "lon_deg": 149.165_237, "alt_m": 10},
            {"command": "RETURN_TO_LAUNCH"}
        ]})
    }

    #[tokio::test]
    async fn a_mission_is_uploaded_behind_a_home_item_and_read_back() {
        let b = located();
        let out = fly(&b, "set_mission", square()).await.unwrap();
        assert!(
            out.summary.contains("holds 3 after home"),
            "{}",
            out.summary
        );
        let items = out.data["items"].as_array().unwrap();
        assert_eq!(items.len(), 4);
        assert_eq!(items[1]["command"], "TAKEOFF");
        assert_eq!(items[2]["command"], "WAYPOINT");
        assert_eq!(items[2]["frame"], "relative");
        assert_eq!(items[3]["command"], "RETURN_TO_LAUNCH");

        let read = fly(&b, "get_mission", json!({})).await.unwrap();
        assert_eq!(read.data["items"], out.data["items"]);
    }

    #[tokio::test]
    async fn one_item_outside_the_limits_refuses_the_whole_mission() {
        let b = located();
        let too_high = json!({"items": [
            {"command": "TAKEOFF", "alt_m": 10},
            {"command": "WAYPOINT", "lat_deg": -35.3627, "lon_deg": 149.1652, "alt_m": 80}
        ]});
        let e = fly(&b, "set_mission", too_high).await.unwrap_err();
        assert!(e.to_string().contains("altitude limit"), "{e}");
        let too_far = json!({"items": [
            {"command": "WAYPOINT", "lat_deg": -35.3, "lon_deg": 149.1652, "alt_m": 10}
        ]});
        let e = fly(&b, "set_mission", too_far).await.unwrap_err();
        assert!(e.to_string().contains("distance limit"), "{e}");
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn unknown_commands_frames_and_incomplete_waypoints_are_named_by_item() {
        let b = located();
        for (item, expected) in [
            (json!({"command": "FLY_AWAY"}), "not a command"),
            (json!({"command": "70000"}), "not a command"),
            (
                json!({"command": "WAYPOINT", "alt_m": 10}),
                "needs lat_deg and lon_deg",
            ),
            (
                json!({"command": "LAND", "frame": "sideways"}),
                "frame must be relative, amsl or terrain",
            ),
        ] {
            let e = fly(&b, "set_mission", json!({"items": [item]}))
                .await
                .unwrap_err();
            assert!(matches!(e, SkillError::InvalidArgs { .. }), "{e}");
            assert!(e.to_string().contains("item 1"), "{e}");
            assert!(e.to_string().contains(expected), "{e}");
        }
        let e = fly(&b, "set_mission", json!({"items": []}))
            .await
            .unwrap_err();
        assert!(e.to_string().contains("clear_mission"), "{e}");
    }

    #[tokio::test]
    async fn a_mission_is_started_from_the_ground_by_arming_in_guided_first() {
        let b = located();
        let out = fly(&b, "start_mission", json!({})).await.unwrap();
        assert_eq!(
            b.actions(),
            vec!["set_mode GUIDED", "set_armed true", "start_mission"]
        );
        assert!(
            out.summary.starts_with("Mission started"),
            "{}",
            out.summary
        );
        assert_eq!(out.data["state"]["mode"], "AUTO");
    }

    #[tokio::test]
    async fn a_mission_is_started_in_flight_without_arming_again() {
        let mut state = FakeBackend::default_state();
        state.mode = "GUIDED".to_owned();
        state.armed = true;
        state.flying = true;
        let b = FakeBackend::new().with_state(state);
        fly(&b, "start_mission", json!({})).await.unwrap();
        assert_eq!(b.actions(), vec!["start_mission"]);
    }

    #[tokio::test]
    async fn any_command_can_be_uploaded_by_name_or_number() {
        let b = located();
        let items = json!([
            {"command": "do_set_servo", "param1": 9, "param2": 1900},
            {"command": "DO_FENCE_ENABLE", "param1": 0},
            {"command": "DO_SET_HOME", "lat_deg": -35.0, "lon_deg": 149.0, "alt_m": 600,
             "frame": "amsl"},
            {"command": "42600", "param1": 1},
        ]);
        let out = call_with(
            &b,
            Safety::default(),
            "set_mission",
            json!({"items": items}),
        )
        .await
        .unwrap();
        let items = out.data["items"].as_array().unwrap();
        assert_eq!(items[1]["command"], "DO_SET_SERVO");
        assert_eq!(
            (&items[1]["param1"], &items[1]["param2"]),
            (&json!(9.0), &json!(1900.0))
        );
        assert_eq!(items[2]["command"], "DO_FENCE_ENABLE");
        assert_eq!(items[3]["command"], "DO_SET_HOME");
        assert_eq!(items[3]["frame"], "amsl");
        assert_eq!(items[3]["alt_m"], 600.0);
        assert_eq!(items[4]["command"], "42600");
    }

    #[tokio::test]
    async fn a_mission_far_and_high_is_uploaded_when_no_limits_are_set() {
        let b = located();
        let item = json!({"command": "WAYPOINT", "lat_deg": -35.0, "lon_deg": 149.0,
                          "alt_m": 5000, "frame": "terrain"});
        let out = call_with(
            &b,
            Safety::default(),
            "set_mission",
            json!({"items": [item]}),
        )
        .await;
        assert!(out.is_ok(), "{out:?}");
    }

    #[tokio::test]
    async fn heights_the_limit_cannot_judge_are_refused() {
        let b = located();
        for frame in ["amsl", "terrain"] {
            let item = json!({"command": "WAYPOINT", "lat_deg": -35.3627, "lon_deg": 149.1652,
                              "alt_m": 20, "frame": frame});
            let e = fly(&b, "set_mission", json!({"items": [item]}))
                .await
                .unwrap_err();
            assert!(e.to_string().contains("altitude limit"), "{frame}: {e}");
        }
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn mission_speed_loiter_radius_and_takeoff_height_are_limited() {
        let b = located();
        for (item, expected) in [
            (
                json!({"command": "DO_CHANGE_SPEED", "param2": 40}),
                "speed limit of 10 m/s",
            ),
            (json!({"command": "TAKEOFF"}), "above 0 m"),
            (
                json!({"command": "LOITER_TURNS", "lat_deg": -35.363_262, "lon_deg": 149.165_237,
                       "alt_m": 10, "param1": 2, "param3": 500}),
                "distance limit",
            ),
            (
                json!({"command": "LOITER_UNLIM", "alt_m": 10, "param3": -500}),
                "distance limit",
            ),
        ] {
            let e = fly(&b, "set_mission", json!({"items": [item]}))
                .await
                .unwrap_err();
            assert!(e.to_string().contains(expected), "{e}");
        }
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn the_mission_is_not_changed_under_a_vehicle_that_is_flying_it() {
        let b = located();
        fly(&b, "set_mission", square()).await.unwrap();
        let mut state = ap_mcp_core::VehicleBackend::state(&b, None).await.unwrap();
        state.mode = "AUTO".to_owned();
        state.armed = true;
        let b = b.with_state(state);
        for (tool, args) in [
            ("set_mission", square()),
            ("clear_mission", json!({})),
            ("set_current_mission_item", json!({"seq": 2})),
        ] {
            let e = fly(&b, tool, args).await.unwrap_err();
            assert!(e.to_string().contains("AUTO"), "{tool}: {e}");
        }
        assert_eq!(b.actions(), vec!["set_mission 4 items"]);
    }

    #[tokio::test]
    async fn a_mission_is_not_checked_against_an_old_position() {
        let b = located();
        let mut state = ap_mcp_core::VehicleBackend::state(&b, None).await.unwrap();
        state.local.as_mut().unwrap().age_s = 20.0;
        let e = fly(&b.with_state(state), "set_mission", square())
            .await
            .unwrap_err();
        assert!(e.to_string().contains("20 s old"), "{e}");
    }

    #[tokio::test]
    async fn the_mission_can_be_cleared_and_the_current_item_chosen() {
        let b = located();
        fly(&b, "set_mission", square()).await.unwrap();
        fly(&b, "set_current_mission_item", json!({"seq": 2}))
            .await
            .unwrap();
        let e = fly(&b, "set_current_mission_item", json!({"seq": 9})).await;
        assert!(e.unwrap_err().to_string().contains("no such item"));
        fly(&b, "clear_mission", json!({})).await.unwrap();
        let read = fly(&b, "get_mission", json!({})).await.unwrap();
        assert_eq!(read.summary, "The vehicle has no mission");
    }
}
