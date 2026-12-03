//! Skills that watch the vehicle without changing it.

use std::time::Duration;

use ap_mcp_core::{
    Capability, SafetyClass, Skill, SkillContext, SkillError, SkillInfo, SkillOutput, VehicleState,
};
use async_trait::async_trait;
use schemars::JsonSchema;
use serde::Deserialize;
use serde_json::json;

use super::common::{
    ALTITUDE_TOLERANCE_M, VehicleArgs, invalid_args, state_summary, to_data, wait_for_state,
};

/// `MAV_SEVERITY_WARNING`: messages at this level or more severe are quoted.
const WARNING_SEVERITY: u8 = 4;
/// Warnings older than this are no longer quoted as current.
const RECENT_WARNING_S: f32 = 60.0;
/// `GPS_FIX_TYPE_3D_FIX`, the least fix a vehicle can navigate on.
const GPS_3D_FIX: u8 = 3;
const DEFAULT_WAIT_S: f32 = 30.0;
/// Longer waits would outlast the time most MCP hosts allow one call.
const MAX_WAIT_S: f32 = 120.0;

unit_skill! {
    /// Reports whether the vehicle is fit to fly.
    GetHealthSummary = "get_health_summary"
}

#[async_trait]
impl Skill for GetHealthSummary {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Check in one call whether the vehicle is fit to fly: whether its \
                pre-arm checks pass, which sensors report a fault, whether a failsafe is \
                active, GPS fix and battery, plus the warnings it sent in the last minute. \
                Everything wrong is listed under `problems`; an empty list means the \
                vehicle reports nothing wrong, not that flying is safe. Call this before \
                arming, and when arming is refused.",
            class: SafetyClass::Read,
            capability: Capability::VehicleState,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let state = ctx.backend.state(args.system_id).await?;
        let warnings: Vec<String> = ctx
            .backend
            .status_messages(args.system_id)
            .await?
            .into_iter()
            .filter(|m| m.severity <= WARNING_SEVERITY && m.age_s <= RECENT_WARNING_S)
            .map(|m| m.text)
            .collect();
        let problems = problems(&state);
        let summary = if problems.is_empty() {
            format!("No problems reported. {}", state_summary(&state))
        } else {
            format!("{} problem(s): {}", problems.len(), problems.join("; "))
        };
        Ok(SkillOutput {
            summary,
            data: json!({
                "problems": problems,
                "warnings": warnings,
                "prearm_ok": state.health.as_ref().and_then(|h| h.prearm_ok),
                "failsafe": state.failsafe,
                "link_ok": state.link_ok,
                "health": to_data(Self::NAME, &state.health)?,
                "gps": to_data(Self::NAME, &state.gps)?,
                "battery": to_data(Self::NAME, &state.battery)?,
            }),
        })
    }
}

/// Everything the vehicle's own reports say is wrong.
fn problems(state: &VehicleState) -> Vec<String> {
    let mut problems = Vec::new();
    if !state.link_ok {
        problems.push(format!(
            "no heartbeat for {:.0} s, so everything below is out of date",
            state.heartbeat_age_s
        ));
    }
    if state.failsafe {
        problems.push("the vehicle reports a failsafe or critical state".to_owned());
    }
    match &state.health {
        None => problems.push("the vehicle has not reported its sensor health yet".to_owned()),
        Some(health) => {
            if health.prearm_ok == Some(false) {
                problems.push(
                    "pre-arm checks are failing; get_status_messages has the reason".to_owned(),
                );
            }
            for sensor in &health.unhealthy {
                problems.push(format!("{sensor} reports a fault"));
            }
        }
    }
    if let Some(gps) = state.gps.as_ref().filter(|g| g.fix_type < GPS_3D_FIX) {
        problems.push(format!("no 3D GPS fix ({} satellites)", gps.satellites));
    }
    problems
}

unit_skill! {
    /// Waits for the vehicle to reach a state.
    WaitUntil = "wait_until"
}

/// Arguments for [`WaitUntil`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WaitUntilArgs {
    /// Wait until the vehicle is armed (true) or disarmed (false).
    pub armed: Option<bool>,
    /// Wait until the vehicle reports it is flying (true) or on the ground (false).
    pub flying: Option<bool>,
    /// Wait until the vehicle is in this mode, for example LAND.
    pub mode: Option<String>,
    /// Wait until the vehicle is within 1 m of this height above home, in metres.
    pub alt_rel_m: Option<f32>,
    /// Longest time to wait in seconds, up to 120. Defaults to 30.
    pub timeout_s: Option<f32>,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

impl WaitUntilArgs {
    /// The conditions `state` does not meet yet, each with what it is now.
    fn unmet(&self, mode: Option<&str>, state: &VehicleState) -> Vec<String> {
        let armed = |armed| if armed { "armed" } else { "disarmed" };
        let flying = |flying| if flying { "flying" } else { "on the ground" };
        let mut unmet = Vec::new();
        if let Some(wanted) = self.armed.filter(|w| *w != state.armed) {
            unmet.push(format!("{} (now {})", armed(wanted), armed(state.armed)));
        }
        if let Some(wanted) = self.flying.filter(|w| *w != state.flying) {
            unmet.push(format!("{} (now {})", flying(wanted), flying(state.flying)));
        }
        if let Some(wanted) = mode.filter(|w| *w != state.mode) {
            unmet.push(format!("mode {wanted} (now {})", state.mode));
        }
        if let Some(wanted_m) = self.alt_rel_m {
            match &state.global {
                None => unmet.push(format!("{wanted_m} m above home (height unknown)")),
                Some(g) if (g.alt_rel_m - wanted_m).abs() > ALTITUDE_TOLERANCE_M => {
                    unmet.push(format!(
                        "{wanted_m} m above home (now {:.1} m)",
                        g.alt_rel_m
                    ));
                }
                Some(_) => {}
            }
        }
        unmet
    }
}

#[async_trait]
impl Skill for WaitUntil {
    type Args = WaitUntilArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Wait until the vehicle is armed or disarmed, flying or on the \
                ground, in a given mode, or at a given height above home, and then report \
                its state. Give one condition or several; all must hold. Use this in place \
                of calling get_vehicle_state repeatedly, for example after land to wait for \
                the vehicle to disarm. When the timeout runs out first the result says what \
                is still missing; that is not an error. Changes nothing on the vehicle.",
            class: SafetyClass::Read,
            capability: Capability::VehicleState,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: WaitUntilArgs,
    ) -> Result<SkillOutput, SkillError> {
        let mode = args.mode.as_ref().map(|m| m.trim().to_ascii_uppercase());
        let has_condition = args.armed.is_some()
            || args.flying.is_some()
            || mode.is_some()
            || args.alt_rel_m.is_some();
        if !has_condition {
            return Err(invalid_args(
                Self::NAME,
                "give at least one of armed, flying, mode and alt_rel_m".to_owned(),
            ));
        }
        let timeout_s = args.timeout_s.unwrap_or(DEFAULT_WAIT_S);
        if !(timeout_s > 0.0 && timeout_s <= MAX_WAIT_S) {
            return Err(invalid_args(
                Self::NAME,
                format!("timeout_s must be above 0 and at most {MAX_WAIT_S}, got {timeout_s}"),
            ));
        }

        let started = tokio::time::Instant::now();
        let patience = Duration::from_secs_f32(timeout_s);
        let unmet = |s: &VehicleState| args.unmet(mode.as_deref(), s);
        let (state, met) =
            wait_for_state(ctx, args.system_id, patience, |s| unmet(s).is_empty()).await?;
        let waited_s = started.elapsed().as_secs_f32();
        let headline = if met {
            format!("Condition met after {waited_s:.1} s")
        } else {
            format!(
                "Timed out after {timeout_s} s, still waiting for {}",
                unmet(&state).join("; ")
            )
        };
        Ok(SkillOutput {
            summary: format!("{headline}. Now: {}", state_summary(&state)),
            data: json!({
                "met": met,
                "waited_s": waited_s,
                "state": to_data(Self::NAME, &state)?,
            }),
        })
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use ap_mcp_core::{FakeBackend, Gps, Health, SkillError, VehicleState};
    use serde_json::json;

    use crate::skills::common::testing::read_only;

    fn healthy() -> VehicleState {
        let mut state = FakeBackend::default_state();
        state.health = Some(Health {
            prearm_ok: Some(true),
            unhealthy: Vec::new(),
            age_s: 0.0,
        });
        state.gps = Some(Gps {
            fix_type: 3,
            satellites: 10,
            age_s: 0.0,
        });
        state
    }

    #[tokio::test]
    async fn a_healthy_vehicle_has_no_problems() {
        let b = FakeBackend::new().with_state(healthy());
        let out = read_only(&b, "get_health_summary", json!({}))
            .await
            .unwrap();
        assert!(
            out.summary.starts_with("No problems reported"),
            "{}",
            out.summary
        );
        assert_eq!(out.data["problems"], json!([]));
        assert_eq!(out.data["prearm_ok"], true);
    }

    #[tokio::test]
    async fn every_problem_is_listed_with_the_vehicles_own_warnings() {
        let mut state = healthy();
        state.failsafe = true;
        state.health = Some(Health {
            prearm_ok: Some(false),
            unhealthy: vec!["gps".to_owned()],
            age_s: 0.0,
        });
        state.gps.as_mut().unwrap().fix_type = 1;
        let b = FakeBackend::new()
            .with_state(state)
            .with_status(6, "EKF3 IMU0 initialised")
            .with_status(2, "PreArm: Compass not calibrated");
        let out = read_only(&b, "get_health_summary", json!({}))
            .await
            .unwrap();
        assert!(out.summary.starts_with("4 problem(s)"), "{}", out.summary);
        for expected in ["failsafe", "pre-arm", "gps", "no 3D GPS fix"] {
            assert!(out.summary.contains(expected), "{}", out.summary);
        }
        // Only warnings and worse are quoted, not routine messages.
        assert_eq!(
            out.data["warnings"],
            json!(["PreArm: Compass not calibrated"])
        );
    }

    #[tokio::test]
    async fn health_that_was_never_reported_is_a_problem_not_a_pass() {
        let out = read_only(&FakeBackend::new(), "get_health_summary", json!({}))
            .await
            .unwrap();
        assert!(
            out.summary.contains("has not reported its sensor health"),
            "{}",
            out.summary
        );
        assert!(out.data["prearm_ok"].is_null());
    }

    #[tokio::test]
    async fn a_condition_that_already_holds_returns_at_once() {
        let b = FakeBackend::new();
        let args = json!({"armed": false, "mode": "stabilize"});
        let out = read_only(&b, "wait_until", args).await.unwrap();
        assert!(out.summary.starts_with("Condition met"), "{}", out.summary);
        assert_eq!(out.data["met"], true);
    }

    #[tokio::test]
    async fn a_wait_that_runs_out_says_what_is_still_missing() {
        let b = FakeBackend::new();
        let args = json!({"mode": "GUIDED", "armed": false, "timeout_s": 0.3});
        let out = read_only(&b, "wait_until", args).await.unwrap();
        assert!(
            out.summary.starts_with(
                "Timed out after 0.3 s, still waiting for mode GUIDED (now STABILIZE)"
            ),
            "{}",
            out.summary
        );
        assert_eq!(out.data["met"], false);
    }

    #[tokio::test]
    async fn a_wait_ends_when_the_vehicle_changes() {
        let b = FakeBackend::new();
        let changer = b.clone();
        tokio::spawn(async move {
            tokio::time::sleep(Duration::from_millis(100)).await;
            let mut state = FakeBackend::default_state();
            state.mode = "LAND".to_owned();
            changer.with_state(state);
        });
        let args = json!({"mode": "LAND", "timeout_s": 5});
        let out = read_only(&b, "wait_until", args).await.unwrap();
        assert_eq!(out.data["met"], true);
        assert!(out.data["waited_s"].as_f64().unwrap() < 2.0);
    }

    #[tokio::test]
    async fn a_height_is_waited_for_within_a_tolerance() {
        let b = FakeBackend::new();
        let args = json!({"alt_rel_m": 10, "timeout_s": 0.2});
        let out = read_only(&b, "wait_until", args).await.unwrap();
        assert!(out.summary.contains("height unknown"), "{}", out.summary);

        ap_mcp_core::VehicleBackend::set_armed(&b, None, true)
            .await
            .unwrap();
        ap_mcp_core::VehicleBackend::takeoff(&b, None, 9.5)
            .await
            .unwrap();
        let args = json!({"alt_rel_m": 10, "flying": true});
        let out = read_only(&b, "wait_until", args).await.unwrap();
        assert_eq!(out.data["met"], true);
    }

    #[tokio::test]
    async fn a_wait_needs_a_condition_and_a_sane_timeout() {
        let b = FakeBackend::new();
        let e = read_only(&b, "wait_until", json!({})).await.unwrap_err();
        assert!(matches!(e, SkillError::InvalidArgs { .. }), "{e}");
        for timeout_s in [0.0, 500.0] {
            let args = json!({"armed": true, "timeout_s": timeout_s});
            let e = read_only(&b, "wait_until", args).await.unwrap_err();
            assert!(e.to_string().contains("timeout_s"), "{e}");
        }
    }
}
