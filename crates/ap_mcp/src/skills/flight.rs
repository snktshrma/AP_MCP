//! Skills that fly the vehicle. Each acts, then reports the state measured afterwards.

use ap_mcp_core::{
    Capability, MoveTarget, SafetyClass, Skill, SkillContext, SkillError, SkillInfo, SkillOutput,
    VehicleKind, VehicleSelector, VehicleState,
};
use std::time::Duration;

use async_trait::async_trait;
use schemars::JsonSchema;
use serde::Deserialize;

use super::common::{
    ALTITUDE_TOLERANCE_M, AUTO, MAX_POSITION_AGE_S, SETTLE_WAIT, VehicleArgs, offset_m, outcome,
    recent_position, refused, require_live, require_recent, wait_for_state,
};

/// The mode in which a Copter accepts movement commands.
const GUIDED: &str = "GUIDED";
/// A horizontal target counts as reached inside this distance.
const ARRIVAL_RADIUS_M: f32 = 2.0;
const FULL_TURN_DEG: f32 = 360.0;
/// How often a velocity is sent again. A Copter drops one it has not heard
/// repeated for about three seconds.
const VELOCITY_RESEND_PERIOD: Duration = Duration::from_millis(250);
const MAX_VELOCITY_DURATION_S: f32 = 30.0;

fn require_copter(tool: &str, state: &VehicleState) -> Result<(), SkillError> {
    if state.kind == VehicleKind::Copter {
        return Ok(());
    }
    Err(refused(
        tool,
        format!(
            "this is only supported on a Copter so far, and the vehicle is a {:?}",
            state.kind
        ),
    ))
}

/// Refuses a movement the vehicle would silently ignore.
fn require_guided_flight(tool: &str, state: &VehicleState) -> Result<(), SkillError> {
    require_copter(tool, state)?;
    if state.mode != GUIDED {
        return Err(refused(
            tool,
            format!(
                "the vehicle is in {}, and only moves on command in GUIDED; use set_mode first",
                state.mode
            ),
        ));
    }
    if !state.armed {
        return Err(refused(
            tool,
            "the vehicle is not armed; use arm_and_takeoff first",
        ));
    }
    Ok(())
}

/// How long a change that should be immediate is waited for.
fn settle_wait(ctx: &SkillContext) -> std::time::Duration {
    SETTLE_WAIT.min(ctx.motion_wait)
}

/// Switches to a mode and waits for the vehicle to report it. The flag says
/// whether it did; an accepted command is not yet a changed mode.
async fn change_mode(
    ctx: &SkillContext,
    vehicle: VehicleSelector,
    mode: &str,
) -> Result<(VehicleState, bool), SkillError> {
    ctx.backend.set_mode(vehicle, mode).await?;
    wait_for_state(ctx, vehicle, settle_wait(ctx), |s| s.mode == mode).await
}

/// Arms and waits for the vehicle to report it. The flag says whether it did.
async fn arm(
    ctx: &SkillContext,
    vehicle: VehicleSelector,
) -> Result<(VehicleState, bool), SkillError> {
    ctx.backend.set_armed(vehicle, true).await?;
    wait_for_state(ctx, vehicle, settle_wait(ctx), |s| s.armed).await
}

/// The headline for a change: `done` when the vehicle reports it, and
/// otherwise a plain statement that it has not been seen to happen.
fn confirmed(reported: bool, done: &str, asked: &str, awaited: &str) -> String {
    if reported {
        done.to_owned()
    } else {
        format!("{asked} was accepted, but the vehicle does not report {awaited} yet")
    }
}

/// Where a movement stands when the wait for it ends.
enum Progress {
    Arrived,
    /// Still on the way, with this many metres left across and in height.
    OnTheWay {
        across_m: f32,
        height_m: f32,
    },
    /// The vehicle's position is not known, so neither is the distance left.
    PositionUnknown,
}

/// Waits for a movement to finish. `remaining_m` gives the metres still to
/// go across and in height, or `None` when the vehicle has no position.
async fn wait_for_arrival(
    ctx: &SkillContext,
    vehicle: VehicleSelector,
    remaining_m: impl Fn(&VehicleState) -> Option<(f32, f32)>,
) -> Result<(VehicleState, Progress), SkillError> {
    let arrived = |s: &VehicleState| {
        remaining_m(s).is_some_and(|(across_m, height_m)| {
            across_m <= ARRIVAL_RADIUS_M && height_m <= ALTITUDE_TOLERANCE_M
        })
    };
    let (state, reached) = wait_for_state(ctx, vehicle, ctx.motion_wait, arrived).await?;
    let progress = match (reached, remaining_m(&state)) {
        (true, _) => Progress::Arrived,
        (false, Some((across_m, height_m))) => Progress::OnTheWay { across_m, height_m },
        (false, None) => Progress::PositionUnknown,
    };
    Ok((state, progress))
}

/// Where a move along the vehicle's own axes would end, as metres north,
/// east and down of where the position estimate started. Refused when that
/// is outside the limits or the vehicle's position and heading are not known.
fn check_body_offset(
    ctx: &SkillContext,
    tool: &str,
    state: &VehicleState,
    forward_m: f32,
    right_m: f32,
    up_m: f32,
) -> Result<(f32, f32, f32), SkillError> {
    require_live(tool, state)?;
    let (Some(local), Some(attitude)) = (&state.local, &state.attitude) else {
        return Err(refused(tool, "the vehicle has no position estimate yet"));
    };
    require_recent(tool, "position", local.age_s)?;
    require_recent(tool, "heading", attitude.age_s)?;

    let yaw = attitude.yaw_deg.to_radians();
    let north_m = local.north_m + forward_m * yaw.cos() - right_m * yaw.sin();
    let east_m = local.east_m + forward_m * yaw.sin() + right_m * yaw.cos();
    let down_m = local.down_m - up_m;
    ctx.safety.check_altitude(tool, -down_m)?;
    ctx.safety.check_distance(tool, north_m.hypot(east_m))?;
    Ok((north_m, east_m, down_m))
}

/// Why a velocity that is being flown must stop now, if it must.
fn velocity_stop_reason(ctx: &SkillContext, state: &VehicleState) -> Option<String> {
    let limits = &ctx.safety.limits;
    if !state.link_ok {
        return Some("the vehicle's heartbeat stopped".to_owned());
    }
    if state.mode != GUIDED {
        return Some(format!("the vehicle left GUIDED for {}", state.mode));
    }
    if !state.armed {
        return Some("the vehicle disarmed".to_owned());
    }
    let Some(local) = state
        .local
        .as_ref()
        .filter(|l| l.age_s <= MAX_POSITION_AGE_S)
    else {
        return Some("the vehicle's position stopped arriving".to_owned());
    };
    if let Some(max) = limits.max_altitude_m.filter(|max| -local.down_m > *max) {
        return Some(format!("it passed the server's altitude limit of {max} m"));
    }
    let from_start_m = local.north_m.hypot(local.east_m);
    if let Some(max) = limits.max_distance_m.filter(|max| from_start_m > *max) {
        return Some(format!("it passed the server's distance limit of {max} m"));
    }
    None
}

/// Starts a climb and waits for the height to be reached.
async fn climb(
    ctx: &SkillContext,
    tool: &str,
    vehicle: VehicleSelector,
    altitude_m: f32,
) -> Result<SkillOutput, SkillError> {
    ctx.backend.takeoff(vehicle, altitude_m).await?;
    let high_enough = |s: &VehicleState| {
        s.global
            .as_ref()
            .is_some_and(|g| g.alt_rel_m >= altitude_m - ALTITUDE_TOLERANCE_M)
    };
    let (state, reached) = wait_for_state(ctx, vehicle, ctx.motion_wait, high_enough).await?;
    let headline = if reached {
        format!("Took off to {altitude_m} m")
    } else {
        format!("Climbing to {altitude_m} m; call get_vehicle_state to follow it")
    };
    outcome(tool, &headline, &state)
}

unit_skill! {
    /// Arms the vehicle.
    Arm = "arm"
}

#[async_trait]
impl Skill for Arm {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Arm the vehicle's motors. The vehicle's own pre-arm checks apply \
                and are never overridden: if it refuses, the reason it gave is returned. A \
                Copter left armed on the ground disarms itself after a few seconds, so use \
                arm_and_takeoff to fly.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let (state, armed) = arm(ctx, args.system_id).await?;
        let headline = confirmed(armed, "Armed", "Arming", "being armed");
        outcome(Self::NAME, &headline, &state)
    }
}

unit_skill! {
    /// Disarms the vehicle.
    Disarm = "disarm"
}

#[async_trait]
impl Skill for Disarm {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Disarm the vehicle's motors. The vehicle decides: it refuses \
                while it believes it is flying, and the reason it gave is returned. The \
                disarm is never forced.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let before = ctx.backend.state(args.system_id).await?;
        require_live(Self::NAME, &before)?;
        ctx.backend.set_armed(args.system_id, false).await?;
        let (state, disarmed) =
            wait_for_state(ctx, args.system_id, settle_wait(ctx), |s| !s.armed).await?;
        let headline = confirmed(disarmed, "Disarmed", "Disarming", "being disarmed");
        outcome(Self::NAME, &headline, &state)
    }
}

/// Arms or disarms past the vehicle's checks and reports what it then says.
async fn force(
    ctx: &SkillContext,
    tool: &str,
    vehicle: VehicleSelector,
    armed: bool,
) -> Result<SkillOutput, SkillError> {
    ctx.backend.force_armed(vehicle, armed).await?;
    let (state, reported) =
        wait_for_state(ctx, vehicle, settle_wait(ctx), |s| s.armed == armed).await?;
    let (done, asked, awaited) = if armed {
        ("Armed by force", "Forced arming", "being armed")
    } else {
        ("Disarmed by force", "Forced disarming", "being disarmed")
    };
    let headline = confirmed(reported, done, asked, awaited);
    outcome(tool, &headline, &state)
}

unit_skill! {
    /// Arms the vehicle past its pre-arm checks.
    ForceArm = "force_arm"
}

#[async_trait]
impl Skill for ForceArm {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Arm the vehicle's motors even when its pre-arm checks fail. The checks exist \
                to stop an unsafe take-off, so use this only when the user has asked for a \
                forced arm in so many words; otherwise use arm.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        force(ctx, Self::NAME, args.system_id, true).await
    }
}

unit_skill! {
    /// Stops the motors at once, even in flight.
    ForceDisarm = "force_disarm"
}

#[async_trait]
impl Skill for ForceDisarm {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Stop the vehicle's motors at once, even in flight: a flying vehicle falls. \
                This is an emergency motor stop. Use it only when the user has asked for a \
                forced disarm or motor stop in so many words; to end a flight normally use \
                land or return_to_launch.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        force(ctx, Self::NAME, args.system_id, false).await
    }
}

unit_skill! {
    /// Starts the stored mission.
    StartMission = "start_mission"
}

#[async_trait]
impl Skill for StartMission {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Start the mission stored on a Copter, from the ground or in flight. On the \
                ground it switches to GUIDED and arms first; the vehicle's pre-arm checks \
                apply. The vehicle then switches to AUTO and flies the mission, taking off \
                if the mission begins with a take-off. Returns once the mission is running, \
                not when it ends: use wait_until to follow it. Upload a mission with \
                set_mission first.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let state = ctx.backend.state(args.system_id).await?;
        require_copter(Self::NAME, &state)?;
        require_live(Self::NAME, &state)?;
        if !state.armed {
            if state.mode != GUIDED {
                change_mode(ctx, args.system_id, GUIDED).await?;
            }
            arm(ctx, args.system_id).await?;
        }
        ctx.backend.start_mission(args.system_id).await?;
        let (state, running) =
            wait_for_state(ctx, args.system_id, settle_wait(ctx), |s| s.mode == AUTO).await?;
        let headline = confirmed(running, "Mission started", "Starting the mission", AUTO);
        outcome(Self::NAME, &headline, &state)
    }
}

/// Arguments for [`Takeoff`] and [`ArmAndTakeoff`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TakeoffArgs {
    /// Height to climb to, in metres above the take-off point.
    pub altitude_m: f32,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

unit_skill! {
    /// Takes off, for a vehicle that is already armed in GUIDED.
    Takeoff = "takeoff"
}

#[async_trait]
impl Skill for Takeoff {
    type Args = TakeoffArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Take off straight up to a height in metres above the take-off \
                point. The Copter must already be armed and in GUIDED; arm_and_takeoff does \
                all three steps. Waits for the height to be reached and reports the height \
                measured. Heights above the server's altitude limit are refused.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: TakeoffArgs) -> Result<SkillOutput, SkillError> {
        ctx.safety.check_altitude(Self::NAME, args.altitude_m)?;
        let state = ctx.backend.state(args.system_id).await?;
        require_guided_flight(Self::NAME, &state)?;
        climb(ctx, Self::NAME, args.system_id, args.altitude_m).await
    }
}

unit_skill! {
    /// Switches to GUIDED, arms and takes off.
    ArmAndTakeoff = "arm_and_takeoff"
}

#[async_trait]
impl Skill for ArmAndTakeoff {
    type Args = TakeoffArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Switch a Copter to GUIDED, arm it and take off straight up to a \
                height in metres above the take-off point. If the vehicle refuses to arm, \
                the pre-arm reason it gave is returned and nothing else is done. Waits for \
                the height to be reached and reports the height measured. Heights above the \
                server's altitude limit are refused.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: TakeoffArgs) -> Result<SkillOutput, SkillError> {
        ctx.safety.check_altitude(Self::NAME, args.altitude_m)?;
        let state = ctx.backend.state(args.system_id).await?;
        require_copter(Self::NAME, &state)?;
        if state.flying {
            return Err(refused(Self::NAME, "the vehicle is already flying"));
        }
        require_live(Self::NAME, &state)?;
        if state.mode != GUIDED {
            change_mode(ctx, args.system_id, GUIDED).await?;
        }
        if !state.armed {
            arm(ctx, args.system_id).await?;
        }
        climb(ctx, Self::NAME, args.system_id, args.altitude_m).await
    }
}

unit_skill! {
    /// Changes flight mode.
    SetMode = "set_mode"
}

/// Arguments for [`SetMode`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetModeArgs {
    /// Mode name, for example GUIDED, LOITER, BRAKE, RTL or LAND.
    pub mode: String,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for SetMode {
    type Args = SetModeArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Change the vehicle's flight mode, by name, to any mode the vehicle \
                has: for example GUIDED, LOITER, BRAKE, LAND, RTL or AUTO on a Copter. AUTO \
                runs the stored mission. Pilot-flown modes such as STABILIZE and ALT_HOLD \
                hand control to the pilot's sticks, so only select one when a pilot is \
                ready to fly.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: SetModeArgs) -> Result<SkillOutput, SkillError> {
        let mode = args.mode.trim().to_ascii_uppercase();
        let kind = ctx.backend.state(args.system_id).await?.kind;
        ctx.safety.check_mode(Self::NAME, kind, &mode)?;
        let (state, changed) = change_mode(ctx, args.system_id, &mode).await?;
        let done = format!("Mode is now {mode}");
        let headline = confirmed(changed, &done, &format!("The change to {mode}"), &mode);
        outcome(Self::NAME, &headline, &state)
    }
}

unit_skill! {
    /// Flies to a latitude and longitude.
    Goto = "goto"
}

/// Arguments for [`Goto`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GotoArgs {
    /// Latitude in degrees.
    pub lat_deg: f64,
    /// Longitude in degrees.
    pub lon_deg: f64,
    /// Height in metres above home.
    pub alt_rel_m: f32,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for Goto {
    type Args = GotoArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Fly a Copter in a straight line to a latitude and longitude at a \
                height in metres above home. The Copter must be armed and in GUIDED. Waits \
                for it to arrive and reports the distance left if it is still on its way. \
                Targets above the server's altitude limit or beyond its distance limit are \
                refused, not shortened.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: GotoArgs) -> Result<SkillOutput, SkillError> {
        let valid =
            (-90.0..=90.0).contains(&args.lat_deg) && (-180.0..=180.0).contains(&args.lon_deg);
        if !valid {
            return Err(refused(
                Self::NAME,
                format!(
                    "{}, {} is not a latitude and longitude",
                    args.lat_deg, args.lon_deg
                ),
            ));
        }
        ctx.safety.check_altitude(Self::NAME, args.alt_rel_m)?;
        let state = ctx.backend.state(args.system_id).await?;
        require_guided_flight(Self::NAME, &state)?;
        let (global, local) = recent_position(Self::NAME, &state)?;

        let destination = (args.lat_deg, args.lon_deg);
        let (north_m, east_m) = offset_m((global.lat_deg, global.lon_deg), destination);
        // The limit is measured from where the position estimate started.
        let from_start_m = (local.north_m + north_m).hypot(local.east_m + east_m);
        ctx.safety.check_distance(Self::NAME, from_start_m)?;

        let target = MoveTarget::Global {
            lat_deg: args.lat_deg,
            lon_deg: args.lon_deg,
            alt_rel_m: args.alt_rel_m,
        };
        ctx.backend.move_to(args.system_id, target).await?;

        let remaining_m = |s: &VehicleState| {
            s.global.as_ref().map(|g| {
                let (north_m, east_m) = offset_m((g.lat_deg, g.lon_deg), destination);
                (north_m.hypot(east_m), (g.alt_rel_m - args.alt_rel_m).abs())
            })
        };
        let (state, progress) = wait_for_arrival(ctx, args.system_id, remaining_m).await?;
        let headline = match progress {
            Progress::Arrived => "Arrived at the target".to_owned(),
            Progress::OnTheWay { across_m, .. } => {
                format!("On the way; {across_m:.0} m to go. Call get_vehicle_state to follow it")
            }
            Progress::PositionUnknown => {
                "Target sent, but the vehicle's position is unknown".to_owned()
            }
        };
        outcome(Self::NAME, &headline, &state)
    }
}

unit_skill! {
    /// Moves by an offset from where the vehicle is.
    MoveRelative = "move_relative"
}

/// Arguments for [`MoveRelative`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MoveRelativeArgs {
    /// Metres ahead of the nose; negative moves backwards. Defaults to 0.
    pub forward_m: Option<f32>,
    /// Metres to the right; negative moves left. Defaults to 0.
    pub right_m: Option<f32>,
    /// Metres up; negative descends. Defaults to 0.
    pub up_m: Option<f32>,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for MoveRelative {
    type Args = MoveRelativeArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Move a Copter by a distance in metres from where it is now, along \
                its own axes: forward, right and up. The Copter must be armed and in GUIDED. \
                Waits for the move to finish and reports the distance left if it has not. \
                Moves that would end above the server's altitude limit, at or below \
                the height it started from, or beyond its distance limit are refused.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: MoveRelativeArgs,
    ) -> Result<SkillOutput, SkillError> {
        let forward_m = args.forward_m.unwrap_or(0.0);
        let right_m = args.right_m.unwrap_or(0.0);
        let up_m = args.up_m.unwrap_or(0.0);
        if ![forward_m, right_m, up_m].iter().all(|m| m.is_finite()) {
            return Err(refused(Self::NAME, "distances must be numbers"));
        }
        if forward_m == 0.0 && right_m == 0.0 && up_m == 0.0 {
            return Err(refused(
                Self::NAME,
                "give at least one distance that is not 0",
            ));
        }
        let state = ctx.backend.state(args.system_id).await?;
        require_guided_flight(Self::NAME, &state)?;
        let (north_m, east_m, down_m) =
            check_body_offset(ctx, Self::NAME, &state, forward_m, right_m, up_m)?;

        let target = MoveTarget::BodyOffset {
            forward_m,
            right_m,
            down_m: -up_m,
        };
        ctx.backend.move_to(args.system_id, target).await?;

        let remaining_m = |s: &VehicleState| {
            s.local.as_ref().map(|l| {
                let across = (l.north_m - north_m).hypot(l.east_m - east_m);
                (across, (l.down_m - down_m).abs())
            })
        };
        let (state, progress) = wait_for_arrival(ctx, args.system_id, remaining_m).await?;
        let headline = match progress {
            Progress::Arrived => "Move finished".to_owned(),
            Progress::OnTheWay { across_m, height_m } => format!(
                "Moving; {across_m:.0} m across and {height_m:.0} m in height to go. Call \
                 get_vehicle_state to follow it"
            ),
            Progress::PositionUnknown => {
                "Move sent, but the vehicle's position is unknown".to_owned()
            }
        };
        outcome(Self::NAME, &headline, &state)
    }
}

unit_skill! {
    /// Flies at a velocity for a time, then stops.
    MoveVelocity = "move_velocity"
}

/// Arguments for [`MoveVelocity`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MoveVelocityArgs {
    /// Speed ahead of the nose in metres per second; negative flies backwards. Defaults to 0.
    pub forward_m_s: Option<f32>,
    /// Speed to the right in metres per second; negative flies left. Defaults to 0.
    pub right_m_s: Option<f32>,
    /// Climb speed in metres per second; negative descends. Defaults to 0.
    pub up_m_s: Option<f32>,
    /// How long to fly for, in seconds, up to 30.
    pub duration_s: f32,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for MoveVelocity {
    type Args = MoveVelocityArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Fly a Copter at a velocity along its own axes (forward, right, up, \
                in metres per second) for a number of seconds, then stop and hover. The \
                Copter must be armed and in GUIDED. Returns when the time is up. If the \
                server was started with limits, it is refused when the speed is over the \
                speed limit or when flying that long would end outside the altitude or \
                distance limit. The position is watched throughout, and the flight is \
                stopped early if a limit is passed, the mode changes or the vehicle stops \
                being heard. If the server itself stops, the \
                Copter halts within about three seconds.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: MoveVelocityArgs,
    ) -> Result<SkillOutput, SkillError> {
        let forward_m_s = args.forward_m_s.unwrap_or(0.0);
        let right_m_s = args.right_m_s.unwrap_or(0.0);
        let up_m_s = args.up_m_s.unwrap_or(0.0);
        let duration_s = args.duration_s;
        if !(duration_s > 0.0 && duration_s <= MAX_VELOCITY_DURATION_S) {
            return Err(refused(
                Self::NAME,
                format!(
                    "duration_s must be above 0 and at most {MAX_VELOCITY_DURATION_S}, got \
                     {duration_s}"
                ),
            ));
        }
        let speed_m_s = forward_m_s.hypot(right_m_s).hypot(up_m_s);
        ctx.safety.check_speed(Self::NAME, speed_m_s)?;
        let state = ctx.backend.state(args.system_id).await?;
        require_guided_flight(Self::NAME, &state)?;
        check_body_offset(
            ctx,
            Self::NAME,
            &state,
            forward_m_s * duration_s,
            right_m_s * duration_s,
            up_m_s * duration_s,
        )?;

        let vehicle = args.system_id;
        let started = tokio::time::Instant::now();
        let duration = Duration::from_secs_f32(duration_s);
        let fly = async {
            let mut resend = tokio::time::interval(VELOCITY_RESEND_PERIOD);
            loop {
                resend.tick().await;
                if started.elapsed() >= duration {
                    return Ok(None);
                }
                let state = ctx.backend.state(vehicle).await?;
                if let Some(reason) = velocity_stop_reason(ctx, &state) {
                    return Ok::<_, SkillError>(Some(reason));
                }
                ctx.backend
                    .set_velocity(vehicle, forward_m_s, right_m_s, -up_m_s)
                    .await?;
            }
        };
        let flown = fly.await;
        // The stop is sent however the flight ended.
        let stopped = ctx.backend.set_velocity(vehicle, 0.0, 0.0, 0.0).await;
        let stopped_early = flown?;
        stopped?;

        let state = ctx.backend.state(vehicle).await?;
        let headline = match stopped_early {
            None => format!("Flew for {duration_s} s and stopped"),
            Some(reason) => format!(
                "Stopped early after {:.1} s because {reason}",
                started.elapsed().as_secs_f32()
            ),
        };
        outcome(Self::NAME, &headline, &state)
    }
}

unit_skill! {
    /// Turns the vehicle.
    SetYaw = "set_yaw"
}

/// Arguments for [`SetYaw`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetYawArgs {
    /// Heading in degrees clockwise from north, 0 to 360. With relative true,
    /// degrees to turn from the current heading; negative turns left.
    pub yaw_deg: f32,
    /// True to turn by yaw_deg from the current heading. Defaults to false.
    pub relative: Option<bool>,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for SetYaw {
    type Args = SetYawArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Turn a Copter to a compass heading, or by a number of degrees \
                from its current heading. The Copter must be armed and in GUIDED. Returns \
                once the vehicle accepts the turn; read yaw_deg from get_vehicle_state to \
                see it complete.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: SetYawArgs) -> Result<SkillOutput, SkillError> {
        let relative = args.relative.unwrap_or(false);
        let lowest = if relative { -FULL_TURN_DEG } else { 0.0 };
        if !(lowest..=FULL_TURN_DEG).contains(&args.yaw_deg) {
            return Err(refused(
                Self::NAME,
                format!(
                    "yaw_deg must be from {lowest} to {FULL_TURN_DEG}, got {}",
                    args.yaw_deg
                ),
            ));
        }
        let state = ctx.backend.state(args.system_id).await?;
        require_guided_flight(Self::NAME, &state)?;
        ctx.backend
            .set_yaw(args.system_id, args.yaw_deg, relative)
            .await?;
        let state = ctx.backend.state(args.system_id).await?;
        let headline = if relative {
            format!("Turning by {} degrees", args.yaw_deg)
        } else {
            format!("Turning to heading {} degrees", args.yaw_deg)
        };
        outcome(Self::NAME, &headline, &state)
    }
}

unit_skill! {
    /// Sets the speed used for movement.
    SetSpeed = "set_speed"
}

/// Arguments for [`SetSpeed`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetSpeedArgs {
    /// Ground speed in metres per second.
    pub speed_m_s: f32,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for SetSpeed {
    type Args = SetSpeedArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Set the ground speed, in metres per second, that the vehicle uses \
                for goto, move_relative and missions until it is changed again or the \
                vehicle reboots. Speeds above the server's speed limit are refused.",
            class: SafetyClass::Actuate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: SetSpeedArgs) -> Result<SkillOutput, SkillError> {
        ctx.safety.check_speed(Self::NAME, args.speed_m_s)?;
        ctx.backend
            .set_speed(args.system_id, args.speed_m_s)
            .await?;
        let state = ctx.backend.state(args.system_id).await?;
        outcome(
            Self::NAME,
            &format!("Speed set to {} m/s", args.speed_m_s),
            &state,
        )
    }
}

/// The mode that brings each kind of vehicle to a stop where it is.
fn hold_mode(kind: VehicleKind) -> Option<&'static str> {
    match kind {
        VehicleKind::Copter => Some("BRAKE"),
        VehicleKind::Plane => Some("LOITER"),
        VehicleKind::Rover => Some("HOLD"),
        VehicleKind::Sub | VehicleKind::Other => None,
    }
}

/// A skill that makes the vehicle safer by switching to one mode. These are
/// never held back by the movement limits or the settable-mode list.
async fn deescalate(
    ctx: &SkillContext,
    tool: &str,
    vehicle: VehicleSelector,
    mode_for: fn(VehicleKind) -> Option<&'static str>,
    doing: &str,
) -> Result<SkillOutput, SkillError> {
    let kind = ctx.backend.state(vehicle).await?.kind;
    let Some(mode) = mode_for(kind) else {
        return Err(refused(
            tool,
            format!("this is not supported on a {kind:?} yet"),
        ));
    };
    let (state, changed) = change_mode(ctx, vehicle, mode).await?;
    let headline = confirmed(changed, &format!("{doing} ({mode})"), doing, mode);
    outcome(tool, &headline, &state)
}

unit_skill! {
    /// Lands where the vehicle is.
    Land = "land"
}

#[async_trait]
impl Skill for Land {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Land a Copter straight down where it is, by switching to LAND. It \
                disarms itself once on the ground. Returns as soon as the vehicle accepts; \
                follow the descent with get_vehicle_state.",
            class: SafetyClass::Deescalate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let land_mode = |kind| (kind == VehicleKind::Copter).then_some("LAND");
        deescalate(ctx, Self::NAME, args.system_id, land_mode, "Landing").await
    }
}

unit_skill! {
    /// Returns to the launch point.
    ReturnToLaunch = "return_to_launch"
}

#[async_trait]
impl Skill for ReturnToLaunch {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Send the vehicle back to its launch point by switching to RTL. A \
                Copter climbs to its return height, flies home and lands; a Plane returns \
                and circles; a Rover drives back. Returns as soon as the vehicle accepts.",
            class: SafetyClass::Deescalate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let rtl_mode = |kind| hold_mode(kind).map(|_| "RTL");
        deescalate(
            ctx,
            Self::NAME,
            args.system_id,
            rtl_mode,
            "Returning to launch",
        )
        .await
    }
}

unit_skill! {
    /// Stops where the vehicle is.
    Hold = "hold"
}

#[async_trait]
impl Skill for Hold {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Stop the vehicle where it is, cancelling any movement in \
                progress: a Copter brakes and hovers (BRAKE), a Plane circles (LOITER) and \
                a Rover stops (HOLD). Use this whenever the user says stop.",
            class: SafetyClass::Deescalate,
            capability: Capability::Command,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        deescalate(
            ctx,
            Self::NAME,
            args.system_id,
            hold_mode,
            "Holding position",
        )
        .await
    }
}

#[cfg(test)]
mod tests {
    use ap_mcp_core::{
        Attitude, FakeBackend, GlobalPosition, Limits, LocalPosition, Safety, SkillError,
        VehicleKind,
    };
    use serde_json::json;

    use crate::skills::common::testing::{call_with, flight, fly, read_only};

    /// A Copter hovering 10 m above its start point, armed and in GUIDED.
    fn hovering() -> FakeBackend {
        let mut state = FakeBackend::default_state();
        state.mode = "GUIDED".to_owned();
        state.armed = true;
        state.flying = true;
        state.global = Some(GlobalPosition {
            lat_deg: -35.363_262,
            lon_deg: 149.165_237,
            alt_amsl_m: 594.0,
            alt_rel_m: 10.0,
            age_s: 0.0,
        });
        state.local = Some(LocalPosition {
            north_m: 0.0,
            east_m: 0.0,
            down_m: -10.0,
            age_s: 0.0,
        });
        state.attitude = Some(Attitude {
            roll_deg: 0.0,
            pitch_deg: 0.0,
            yaw_deg: 90.0,
            age_s: 0.0,
        });
        FakeBackend::new().with_state(state)
    }

    fn refusal(result: Result<ap_mcp_core::SkillOutput, SkillError>) -> String {
        match result {
            Err(error @ SkillError::Refused { .. }) => error.to_string(),
            other => panic!("expected a refusal, got {other:?}"),
        }
    }

    #[tokio::test]
    async fn arm_and_takeoff_goes_guided_arms_and_climbs() {
        let b = FakeBackend::new();
        let out = fly(&b, "arm_and_takeoff", json!({"altitude_m": 5}))
            .await
            .unwrap();
        assert_eq!(
            b.actions(),
            vec!["set_mode GUIDED", "set_armed true", "takeoff 5"]
        );
        assert!(
            out.summary
                .starts_with("Took off to 5 m. Now: Copter, GUIDED, armed")
        );
        assert_eq!(out.data["state"]["global"]["alt_rel_m"], 5.0);
    }

    #[tokio::test]
    async fn a_takeoff_above_the_limit_is_refused_before_anything_is_sent() {
        let b = FakeBackend::new();
        let text = refusal(fly(&b, "arm_and_takeoff", json!({"altitude_m": 31})).await);
        assert!(text.contains("altitude limit of 30 m"), "{text}");
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn the_limit_is_the_one_the_server_was_started_with() {
        let b = FakeBackend::new();
        let safety = Safety {
            limits: Limits {
                max_altitude_m: Some(100.0),
                ..Limits::default()
            },
            ..flight()
        };
        let out = call_with(&b, safety, "arm_and_takeoff", json!({"altitude_m": 80})).await;
        assert!(out.is_ok());
    }

    #[tokio::test]
    async fn takeoff_alone_needs_guided_and_armed() {
        let text = refusal(fly(&FakeBackend::new(), "takeoff", json!({"altitude_m": 5})).await);
        assert!(text.contains("GUIDED"), "{text}");
    }

    #[tokio::test]
    async fn flying_tools_are_not_offered_or_callable_in_the_read_only_profile() {
        let b = FakeBackend::new();
        let args = json!({"altitude_m": 5});
        let e = read_only(&b, "arm_and_takeoff", args).await;
        assert!(matches!(e, Err(SkillError::NotInProfile(..))));
        let e = read_only(&b, "land", json!({})).await;
        assert!(matches!(e, Err(SkillError::NotInProfile(..))));
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn a_real_vehicle_is_not_flown_when_kept_to_simulators() {
        let b = FakeBackend::new().real_vehicle();
        let text = refusal(fly(&b, "arm", json!({})).await);
        assert!(text.contains("--simulators-only"), "{text}");
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn nothing_is_held_back_unless_the_server_was_started_with_a_restriction() {
        let b = FakeBackend::new().real_vehicle();
        let free = Safety::default();
        let args = json!({"altitude_m": 500});
        let out = call_with(&b, free, "arm_and_takeoff", args).await;
        assert!(out.is_ok(), "{out:?}");
        for mode in ["STABILIZE", "AUTO"] {
            let out = call_with(&b, free, "set_mode", json!({"mode": mode})).await;
            assert!(out.is_ok(), "{mode}: {out:?}");
        }
        let out = call_with(&b, free, "set_speed", json!({"speed_m_s": 40})).await;
        assert!(out.is_ok(), "{out:?}");
    }

    #[tokio::test]
    async fn forcing_is_its_own_tool_and_is_passed_on_as_forced() {
        let b = hovering();
        let out = fly(&b, "force_disarm", json!({})).await.unwrap();
        assert!(
            out.summary.starts_with("Disarmed by force"),
            "{}",
            out.summary
        );
        let out = fly(&b, "force_arm", json!({})).await.unwrap();
        assert!(out.summary.starts_with("Armed by force"), "{}", out.summary);
        assert_eq!(b.actions(), vec!["force_armed false", "force_armed true"]);
        let e = read_only(&b, "force_disarm", json!({})).await;
        assert!(matches!(e, Err(SkillError::NotInProfile(..))));
    }

    #[tokio::test]
    async fn disarming_in_flight_is_left_to_the_vehicle_to_refuse() {
        let b = hovering();
        fly(&b, "disarm", json!({})).await.unwrap();
        assert_eq!(b.actions(), vec!["set_armed false"]);
    }

    #[tokio::test]
    async fn pilot_flown_modes_are_refused_when_only_autonomous_modes_are_allowed() {
        let b = FakeBackend::new();
        for mode in ["STABILIZE", "ALT_HOLD"] {
            refusal(fly(&b, "set_mode", json!({"mode": mode})).await);
        }
        let out = fly(&b, "set_mode", json!({"mode": "loiter"}))
            .await
            .unwrap();
        assert!(
            out.summary.starts_with("Mode is now LOITER"),
            "{}",
            out.summary
        );
        assert_eq!(b.actions(), vec!["set_mode LOITER"]);
    }

    #[tokio::test]
    async fn goto_flies_to_a_point_inside_the_limits() {
        let b = hovering();
        // About 111 m north of the start point.
        let args = json!({"lat_deg": -35.362_262, "lon_deg": 149.165_237, "alt_rel_m": 20});
        let out = fly(&b, "goto", args).await.unwrap();
        assert!(
            out.summary.starts_with("Arrived at the target"),
            "{}",
            out.summary
        );
        assert_eq!(b.actions().len(), 1);
    }

    #[tokio::test]
    async fn goto_refuses_a_point_beyond_the_distance_limit() {
        let b = hovering();
        // About 333 m north of the start point.
        let args = json!({"lat_deg": -35.360_262, "lon_deg": 149.165_237, "alt_rel_m": 20});
        let text = refusal(fly(&b, "goto", args).await);
        assert!(text.contains("distance limit of 200 m"), "{text}");
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn the_distance_limit_is_measured_from_the_start_point_not_the_vehicle() {
        // Already 150 m north of the start point; another 111 m north would pass the limit.
        let b = hovering();
        let mut state = ap_mcp_core::VehicleBackend::state(&b, None).await.unwrap();
        state.local.as_mut().unwrap().north_m = 150.0;
        let b = b.with_state(state);
        let args = json!({"lat_deg": -35.362_262, "lon_deg": 149.165_237, "alt_rel_m": 20});
        let text = refusal(fly(&b, "goto", args).await);
        assert!(text.contains("distance limit"), "{text}");
    }

    #[tokio::test]
    async fn goto_needs_a_position_guided_and_armed() {
        let b = FakeBackend::new();
        let args = json!({"lat_deg": -35.363, "lon_deg": 149.165, "alt_rel_m": 10});
        let text = refusal(fly(&b, "goto", args.clone()).await);
        assert!(text.contains("GUIDED"), "{text}");

        let mut state = FakeBackend::default_state();
        state.mode = "GUIDED".to_owned();
        state.armed = true;
        let no_position = FakeBackend::new().with_state(state);
        let text = refusal(fly(&no_position, "goto", args).await);
        assert!(text.contains("no position estimate"), "{text}");
    }

    #[tokio::test]
    async fn a_relative_move_is_checked_where_it_would_end() {
        let b = hovering();
        // Facing east, 250 m forward ends 250 m east of the start point.
        let text = refusal(fly(&b, "move_relative", json!({"forward_m": 250})).await);
        assert!(text.contains("distance limit"), "{text}");
        let text = refusal(fly(&b, "move_relative", json!({"up_m": 25})).await);
        assert!(text.contains("altitude limit"), "{text}");
        let text = refusal(fly(&b, "move_relative", json!({"up_m": -10})).await);
        assert!(text.contains("above 0 m"), "{text}");
        let text = refusal(fly(&b, "move_relative", json!({})).await);
        assert!(text.contains("at least one"), "{text}");
        assert!(b.actions().is_empty());

        let out = fly(&b, "move_relative", json!({"forward_m": 10, "up_m": 2})).await;
        assert!(out.unwrap().summary.starts_with("Moving"));
        assert_eq!(b.actions().len(), 1);
    }

    #[tokio::test]
    async fn movement_is_not_checked_against_an_old_or_stale_position() {
        let b = hovering();
        let mut old = ap_mcp_core::VehicleBackend::state(&b, None).await.unwrap();
        old.local.as_mut().unwrap().age_s = 12.0;
        let old = hovering().with_state(old);
        let text = refusal(fly(&old, "move_relative", json!({"forward_m": 5})).await);
        assert!(text.contains("12 s old"), "{text}");
        let args = json!({"lat_deg": -35.363_262, "lon_deg": 149.165_237, "alt_rel_m": 10});
        let text = refusal(fly(&old, "goto", args).await);
        assert!(text.contains("12 s old"), "{text}");

        let mut stale = ap_mcp_core::VehicleBackend::state(&b, None).await.unwrap();
        stale.link_ok = false;
        stale.heartbeat_age_s = 9.0;
        let stale = b.with_state(stale);
        let text = refusal(fly(&stale, "move_relative", json!({"forward_m": 5})).await);
        assert!(text.contains("no heartbeat"), "{text}");
        let text = refusal(fly(&stale, "disarm", json!({})).await);
        assert!(text.contains("no heartbeat"), "{text}");
        assert!(stale.actions().is_empty() && old.actions().is_empty());
    }

    #[tokio::test]
    async fn a_change_the_vehicle_never_reports_is_not_called_done() {
        let b = FakeBackend::new().ignoring_commands();
        let out = fly(&b, "arm", json!({})).await.unwrap();
        assert!(
            out.summary
                .starts_with("Arming was accepted, but the vehicle"),
            "{}",
            out.summary
        );
        let out = fly(&b, "land", json!({})).await.unwrap();
        assert!(
            out.summary.contains("does not report LAND yet"),
            "{}",
            out.summary
        );
    }

    #[tokio::test]
    async fn yaw_and_speed_are_range_checked() {
        let b = hovering();
        refusal(fly(&b, "set_yaw", json!({"yaw_deg": 400})).await);
        refusal(fly(&b, "set_yaw", json!({"yaw_deg": -90})).await);
        refusal(fly(&b, "set_speed", json!({"speed_m_s": 25})).await);
        assert!(
            fly(&b, "set_yaw", json!({"yaw_deg": -90, "relative": true}))
                .await
                .is_ok()
        );
        assert!(fly(&b, "set_speed", json!({"speed_m_s": 3})).await.is_ok());
        assert_eq!(
            b.actions(),
            vec!["set_yaw -90 relative=true", "set_speed 3"]
        );
    }

    fn velocities(b: &FakeBackend) -> Vec<String> {
        let sent = b.actions();
        assert!(
            sent.iter().all(|a| a.starts_with("set_velocity")),
            "{sent:?}"
        );
        sent
    }

    #[tokio::test]
    async fn a_velocity_is_repeated_for_its_duration_and_then_stopped() {
        let b = hovering();
        let args = json!({"forward_m_s": 2, "up_m_s": 1, "duration_s": 0.6});
        let out = fly(&b, "move_velocity", args).await.unwrap();
        assert!(
            out.summary.starts_with("Flew for 0.6 s and stopped"),
            "{}",
            out.summary
        );
        let sent = velocities(&b);
        let (stop, moving) = sent.split_last().unwrap();
        assert_eq!(stop, "set_velocity 0 0 0");
        assert!(moving.len() >= 2, "{sent:?}");
        // Up is sent as negative down.
        assert!(
            moving.iter().all(|a| a == "set_velocity 2 0 -1"),
            "{sent:?}"
        );
    }

    #[tokio::test]
    async fn a_velocity_is_stopped_early_when_the_vehicle_leaves_guided() {
        let b = hovering();
        let changer = b.clone();
        tokio::spawn(async move {
            tokio::time::sleep(std::time::Duration::from_millis(300)).await;
            let mut state = ap_mcp_core::VehicleBackend::state(&changer, None)
                .await
                .unwrap();
            state.mode = "LOITER".to_owned();
            changer.with_state(state);
        });
        let started = std::time::Instant::now();
        let args = json!({"right_m_s": 1, "duration_s": 20});
        let out = fly(&b, "move_velocity", args).await.unwrap();
        assert!(started.elapsed() < std::time::Duration::from_secs(3));
        assert!(
            out.summary.starts_with("Stopped early after")
                && out.summary.contains("left GUIDED for LOITER"),
            "{}",
            out.summary
        );
        assert_eq!(velocities(&b).last().unwrap(), "set_velocity 0 0 0");
    }

    #[tokio::test]
    async fn a_velocity_is_stopped_early_when_a_limit_is_passed() {
        let b = hovering();
        let changer = b.clone();
        tokio::spawn(async move {
            tokio::time::sleep(std::time::Duration::from_millis(300)).await;
            let mut state = ap_mcp_core::VehicleBackend::state(&changer, None)
                .await
                .unwrap();
            state.local.as_mut().unwrap().east_m = 201.0;
            changer.with_state(state);
        });
        let args = json!({"forward_m_s": 1, "duration_s": 20});
        let out = fly(&b, "move_velocity", args).await.unwrap();
        assert!(
            out.summary.contains("distance limit of 200 m"),
            "{}",
            out.summary
        );
    }

    #[tokio::test]
    async fn a_velocity_is_checked_where_it_would_end_before_anything_is_sent() {
        let b = hovering();
        let refuse = |args| async { refusal(fly(&b, "move_velocity", args).await) };
        let text = refuse(json!({"forward_m_s": 11, "duration_s": 1})).await;
        assert!(text.contains("speed limit of 10 m/s"), "{text}");
        let text = refuse(json!({"duration_s": 1})).await;
        assert!(text.contains("above 0"), "{text}");
        // Facing east, 10 m/s for 25 s ends 250 m east of the start point.
        let text = refuse(json!({"forward_m_s": 10, "duration_s": 25})).await;
        assert!(text.contains("distance limit"), "{text}");
        let text = refuse(json!({"up_m_s": 2, "duration_s": 15})).await;
        assert!(text.contains("altitude limit"), "{text}");
        let text = refuse(json!({"up_m_s": -2, "duration_s": 6})).await;
        assert!(text.contains("above 0 m"), "{text}");
        for duration_s in [0.0, 31.0] {
            let text = refuse(json!({"forward_m_s": 1, "duration_s": duration_s})).await;
            assert!(text.contains("duration_s"), "{text}");
        }
        assert!(b.actions().is_empty());

        let grounded = FakeBackend::new();
        let args = json!({"forward_m_s": 1, "duration_s": 1});
        let text = refusal(fly(&grounded, "move_velocity", args).await);
        assert!(text.contains("GUIDED"), "{text}");
    }

    #[tokio::test]
    async fn land_return_and_hold_pick_the_mode_for_the_vehicle() {
        let b = hovering();
        for tool in ["hold", "return_to_launch", "land"] {
            fly(&b, tool, json!({})).await.unwrap();
        }
        assert_eq!(
            b.actions(),
            vec!["set_mode BRAKE", "set_mode RTL", "set_mode LAND"]
        );

        let mut rover = FakeBackend::default_state();
        rover.kind = VehicleKind::Rover;
        let rover = FakeBackend::new().with_state(rover);
        fly(&rover, "hold", json!({})).await.unwrap();
        assert_eq!(rover.actions(), vec!["set_mode HOLD"]);
        let text = refusal(fly(&rover, "land", json!({})).await);
        assert!(text.contains("not supported on a Rover"), "{text}");
    }
}
