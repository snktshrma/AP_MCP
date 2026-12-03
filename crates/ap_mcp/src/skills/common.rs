//! Helpers shared by the skills.

use std::time::Duration;

use ap_mcp_core::{
    GlobalPosition, LocalPosition, SkillContext, SkillError, SkillOutput, VehicleSelector,
    VehicleState,
};
use ap_mcp_mavlink::MAX_PARAM_NAME_LEN;
use schemars::JsonSchema;
use serde::Deserialize;
use serde_json::json;

/// A reading older than this is pointed out in the summary.
const OLD_READING_S: f32 = 5.0;
/// How often the vehicle's state is looked at while waiting for it to change.
const POLL_PERIOD: Duration = Duration::from_millis(200);
/// How long a change that should be immediate, such as arming, is waited for.
pub(crate) const SETTLE_WAIT: Duration = Duration::from_secs(5);
/// A position older than this is too old to check a movement against.
pub(crate) const MAX_POSITION_AGE_S: f32 = 3.0;
/// A height counts as reached inside this distance.
pub(crate) const ALTITUDE_TOLERANCE_M: f32 = 1.0;
/// The mode in which the vehicle flies the stored mission.
pub(crate) const AUTO: &str = "AUTO";
/// Metres in one degree of latitude.
const METRES_PER_DEGREE: f64 = 111_319.5;

/// Arguments for the skills that only need to know which vehicle.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VehicleArgs {
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

pub(crate) fn invalid_args(tool: &str, reason: String) -> SkillError {
    SkillError::InvalidArgs {
        tool: tool.to_owned(),
        reason,
    }
}

pub(crate) fn refused(tool: &str, reason: impl Into<String>) -> SkillError {
    SkillError::Refused {
        tool: tool.to_owned(),
        reason: reason.into(),
    }
}

/// Tidies a parameter name the way the vehicle spells it.
pub(crate) fn tidy_name(tool: &str, name: &str) -> Result<String, SkillError> {
    let name = name.trim().to_ascii_uppercase();
    if name.is_empty() || name.len() > MAX_PARAM_NAME_LEN {
        return Err(invalid_args(
            tool,
            format!("name must be 1 to {MAX_PARAM_NAME_LEN} characters, got '{name}'"),
        ));
    }
    Ok(name)
}

/// The number of results a tool was asked for, `default` when none was
/// given, refused unless it is from 1 to `max`.
pub(crate) fn result_limit(
    tool: &str,
    asked: Option<u32>,
    default: u32,
    max: u32,
) -> Result<usize, SkillError> {
    let limit = asked.unwrap_or(default);
    if !(1..=max).contains(&limit) {
        return Err(invalid_args(
            tool,
            format!("limit must be from 1 to {max}, got {limit}"),
        ));
    }
    Ok(limit as usize)
}

pub(crate) fn to_data<T: serde::Serialize>(
    tool: &str,
    value: &T,
) -> Result<serde_json::Value, SkillError> {
    serde_json::to_value(value)
        .map_err(|e| invalid_args(tool, format!("the result could not be encoded: {e}")))
}

/// The vehicle's state in one line.
pub(crate) fn state_summary(state: &VehicleState) -> String {
    let mut parts = vec![
        format!("{:?}", state.kind),
        state.mode.clone(),
        if state.armed { "armed" } else { "disarmed" }.to_owned(),
    ];
    if let Some(global) = &state.global {
        let mut part = format!("{:.1} m above home", global.alt_rel_m);
        if global.age_s > OLD_READING_S {
            part.push_str(&format!(" (position {:.1} s old)", global.age_s));
        }
        parts.push(part);
    }
    let line = parts.join(", ");
    if state.link_ok {
        format!("{line}, link ok")
    } else {
        format!(
            "STALE (no heartbeat for {:.1} s): {line}",
            state.heartbeat_age_s
        )
    }
}

/// Refuses to act on state from a vehicle that has stopped being heard.
pub(crate) fn require_live(tool: &str, state: &VehicleState) -> Result<(), SkillError> {
    if state.link_ok {
        return Ok(());
    }
    Err(refused(
        tool,
        format!(
            "there has been no heartbeat from the vehicle for {:.0} s, so its state is not known",
            state.heartbeat_age_s
        ),
    ))
}

/// Refuses a reading too old to check a movement against.
pub(crate) fn require_recent(tool: &str, what: &str, age_s: f32) -> Result<(), SkillError> {
    if age_s <= MAX_POSITION_AGE_S {
        return Ok(());
    }
    Err(refused(
        tool,
        format!("the vehicle's {what} is {age_s:.0} s old, too old to check this against"),
    ))
}

/// The vehicle's position, when it has one that is recent enough to check
/// a movement against.
pub(crate) fn recent_position<'a>(
    tool: &str,
    state: &'a VehicleState,
) -> Result<(&'a GlobalPosition, &'a LocalPosition), SkillError> {
    require_live(tool, state)?;
    let (Some(global), Some(local)) = (&state.global, &state.local) else {
        return Err(refused(tool, "the vehicle has no position estimate yet"));
    };
    require_recent(tool, "position", global.age_s.max(local.age_s))?;
    Ok((global, local))
}

/// The result of a skill that changed the vehicle: what happened, then the
/// state measured afterwards, so the model never has to assume the outcome.
pub(crate) fn outcome(
    tool: &str,
    headline: &str,
    state: &VehicleState,
) -> Result<SkillOutput, SkillError> {
    Ok(SkillOutput {
        summary: format!("{headline}. Now: {}", state_summary(state)),
        data: json!({ "state": to_data(tool, state)? }),
    })
}

/// Reads the vehicle's state until `accept` is satisfied or `patience` runs
/// out. Returns the last state read and whether it was accepted.
pub(crate) async fn wait_for_state(
    ctx: &SkillContext,
    vehicle: VehicleSelector,
    patience: Duration,
    accept: impl Fn(&VehicleState) -> bool,
) -> Result<(VehicleState, bool), SkillError> {
    let deadline = tokio::time::Instant::now() + patience;
    loop {
        let state = ctx.backend.state(vehicle).await?;
        if accept(&state) {
            return Ok((state, true));
        }
        if tokio::time::Instant::now() >= deadline {
            return Ok((state, false));
        }
        tokio::time::sleep(POLL_PERIOD).await;
    }
}

/// Metres north and east from one latitude and longitude to another (flat-earth).
pub(crate) fn offset_m(from: (f64, f64), to: (f64, f64)) -> (f32, f32) {
    let north_m = (to.0 - from.0) * METRES_PER_DEGREE;
    let east_m = (to.1 - from.1) * METRES_PER_DEGREE * from.0.to_radians().cos();
    (north_m as f32, east_m as f32)
}

#[cfg(test)]
pub(crate) mod testing {
    use std::sync::Arc;
    use std::time::Duration;

    use ap_mcp_core::{
        FakeBackend, Limits, Profile, Safety, SkillContext, SkillError, SkillOutput,
    };
    use serde_json::Value;

    use crate::param_docs::{ParamDocs, tests::sample};
    use crate::skills::builtin_registry;

    /// Every tool, with every optional restriction switched on.
    pub(crate) fn flight() -> Safety {
        Safety {
            profile: Profile::Flight,
            simulators_only: true,
            autonomous_modes_only: true,
            protect_parameters: true,
            limits: Limits {
                max_altitude_m: Some(30.0),
                max_distance_m: Some(200.0),
                max_speed_m_s: Some(10.0),
            },
        }
    }

    /// The read-only profile.
    pub(crate) fn readonly() -> Safety {
        Safety {
            profile: Profile::Readonly,
            ..Safety::default()
        }
    }

    /// Calls a built-in tool on a fake vehicle without waiting for movement.
    pub(crate) async fn call_with(
        backend: &FakeBackend,
        safety: Safety,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        call_with_docs(backend, safety, ParamDocs::fixed(sample()), tool, args).await
    }

    /// As [`call_with`], with the parameter documentation given.
    pub(crate) async fn call_with_docs(
        backend: &FakeBackend,
        safety: Safety,
        docs: ParamDocs,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        let ctx = SkillContext {
            backend: Arc::new(backend.clone()),
            safety,
            motion_wait: Duration::ZERO,
        };
        builtin_registry(Arc::new(docs))
            .unwrap()
            .call(tool, &ctx, args)
            .await
    }

    /// Calls a tool in the read-only profile.
    pub(crate) async fn read_only(
        backend: &FakeBackend,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        call_with(backend, readonly(), tool, args).await
    }

    /// Calls a tool in the flight profile.
    pub(crate) async fn fly(
        backend: &FakeBackend,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        call_with(backend, flight(), tool, args).await
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_are_in_metres_north_and_east() {
        let home = (-35.363_262, 149.165_237);
        let (north, east) = offset_m(home, (home.0 + 0.001, home.1));
        assert!(
            (north - 111.3).abs() < 0.1 && east.abs() < 0.01,
            "{north} {east}"
        );
        let (north, east) = offset_m(home, (home.0, home.1 + 0.001));
        assert!(
            north.abs() < 0.01 && (east - 90.8).abs() < 0.1,
            "{north} {east}"
        );
    }
}
