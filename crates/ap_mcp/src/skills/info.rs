//! Skills that read from the vehicle.

use std::sync::Arc;

use ap_mcp_core::{
    Capability, SafetyClass, Skill, SkillContext, SkillError, SkillInfo, SkillOutput, StatusMessage,
};
use async_trait::async_trait;
use schemars::JsonSchema;
use serde::Deserialize;
use serde_json::json;

use super::common::{VehicleArgs, result_limit, state_summary, tidy_name, to_data};
use super::params::read_parameter;
use crate::param_docs::ParamDocs;

const DEFAULT_STATUS_LIMIT: u32 = 10;
const MAX_STATUS_LIMIT: u32 = 50;

/// `MAV_SEVERITY` names, indexed by value.
const SEVERITY_NAMES: [&str; 8] = [
    "emergency",
    "alert",
    "critical",
    "error",
    "warning",
    "notice",
    "info",
    "debug",
];

unit_skill! {
    /// Reads the vehicle's current state.
    GetVehicleState = "get_vehicle_state"
}

#[async_trait]
impl Skill for GetVehicleState {
    type Args = VehicleArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Read one vehicle's current state: flight mode, armed and flying flags, position \
                (degrees; altitude in metres above sea level and relative to home), local \
                position (metres north, east, down), attitude (degrees), battery, GPS and sensor health. \
                Fields the vehicle has not reported yet are null. Each group has age_s, the \
                seconds since it was last reported; treat a group more than a few seconds \
                old as out of date. Check link_ok and \
                heartbeat_age_s: when link_ok is false the values are stale.",
            class: SafetyClass::Read,
            capability: Capability::VehicleState,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: VehicleArgs) -> Result<SkillOutput, SkillError> {
        let state = ctx.backend.state(args.system_id).await?;
        Ok(SkillOutput {
            summary: state_summary(&state),
            data: to_data(Self::NAME, &state)?,
        })
    }
}

unit_skill! {
    /// Reads recent text messages from the vehicle.
    GetStatusMessages = "get_status_messages"
}

/// Arguments for [`GetStatusMessages`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GetStatusMessagesArgs {
    /// How many of the newest messages to return, from 1 to 50. Defaults to 10.
    pub limit: Option<u32>,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for GetStatusMessages {
    type Args = GetStatusMessagesArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Read the most recent text messages sent by the vehicle, newest \
                first, as a list under `messages`. Pre-arm check failures, failsafes and EKF \
                warnings appear here. Each \
                message has a severity (0 emergency to 7 debug), its text and its age in \
                seconds.",
            class: SafetyClass::Read,
            capability: Capability::StatusMessages,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: GetStatusMessagesArgs,
    ) -> Result<SkillOutput, SkillError> {
        let limit = result_limit(
            Self::NAME,
            args.limit,
            DEFAULT_STATUS_LIMIT,
            MAX_STATUS_LIMIT,
        )?;
        let mut messages = ctx.backend.status_messages(args.system_id).await?;
        messages.truncate(limit);
        Ok(SkillOutput {
            summary: status_summary(&messages),
            data: json!({ "messages": to_data(Self::NAME, &messages)? }),
        })
    }
}

fn status_summary(messages: &[StatusMessage]) -> String {
    match messages.first() {
        None => "The vehicle has sent no status messages yet".to_owned(),
        Some(newest) => {
            let severity = SEVERITY_NAMES
                .get(usize::from(newest.severity))
                .copied()
                .unwrap_or("unknown");
            format!(
                "{} message(s); newest: [{severity}] {}",
                messages.len(),
                newest.text
            )
        }
    }
}

/// Reads one parameter.
pub struct GetParameter {
    /// The documentation used to explain a parameter the vehicle does not have.
    pub docs: Arc<ParamDocs>,
}

impl GetParameter {
    const NAME: &'static str = "get_parameter";
}

/// Arguments for [`GetParameter`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GetParameterArgs {
    /// Full ArduPilot parameter name, at most 16 characters, for example BATT_CAPACITY.
    pub name: String,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for GetParameter {
    type Args = GetParameterArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Read one parameter from the vehicle by its full ArduPilot name. \
                Names are upper-case and at most 16 characters, and differ between ArduPilot \
                versions; for a name the vehicle does not have, the answer lists the similar \
                names it does have. The value is returned as a number in the parameter's own \
                units.",
            class: SafetyClass::Read,
            capability: Capability::ParamRead,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: GetParameterArgs,
    ) -> Result<SkillOutput, SkillError> {
        let name = tidy_name(Self::NAME, &args.name)?;
        let value = read_parameter(ctx, &self.docs, Self::NAME, args.system_id, &name).await?;
        Ok(SkillOutput {
            summary: format!("{name} = {value}"),
            data: json!({ "name": name, "value": value }),
        })
    }
}

#[cfg(test)]
mod tests {
    use ap_mcp_core::{FakeBackend, GlobalPosition, SkillError, SkillOutput};
    use serde_json::{Value, json};

    use crate::skills::common::testing::read_only;

    async fn call(b: FakeBackend, tool: &str, args: Value) -> Result<SkillOutput, SkillError> {
        read_only(&b, tool, args).await
    }

    #[tokio::test]
    async fn a_vehicle_can_be_named_and_a_wrong_name_is_explained() {
        let named = call(
            FakeBackend::new(),
            "get_vehicle_state",
            json!({"system_id": 1}),
        )
        .await;
        assert_eq!(named.unwrap().data["system_id"], 1);
        let e = call(
            FakeBackend::new(),
            "get_vehicle_state",
            json!({"system_id": 9}),
        )
        .await
        .unwrap_err();
        assert!(e.to_string().contains("no vehicle with system id 9"), "{e}");
    }

    #[tokio::test]
    async fn vehicle_state_reports_mode_and_data() {
        let out = call(FakeBackend::new(), "get_vehicle_state", json!({}))
            .await
            .unwrap();
        assert!(out.summary.contains("STABILIZE"));
        assert!(out.summary.contains("disarmed"));
        assert_eq!(out.data["armed"], false);
    }

    #[tokio::test]
    async fn stale_state_says_so_first() {
        let mut s = FakeBackend::default_state();
        s.link_ok = false;
        s.heartbeat_age_s = 6.0;
        let out = call(
            FakeBackend::new().with_state(s),
            "get_vehicle_state",
            json!({}),
        )
        .await
        .unwrap();
        assert!(out.summary.starts_with("STALE (no heartbeat for 6.0 s): "));
    }

    #[tokio::test]
    async fn an_old_position_is_called_out_in_the_summary() {
        let mut s = FakeBackend::default_state();
        s.global = Some(GlobalPosition {
            lat_deg: -35.0,
            lon_deg: 149.0,
            alt_amsl_m: 600.0,
            alt_rel_m: 10.0,
            age_s: 12.0,
        });
        let out = call(
            FakeBackend::new().with_state(s),
            "get_vehicle_state",
            json!({}),
        )
        .await
        .unwrap();
        assert!(out.summary.contains("12.0 s old"), "{}", out.summary);
    }

    #[tokio::test]
    async fn every_tool_explains_a_missing_vehicle() {
        for (tool, args) in [
            ("get_vehicle_state", json!({})),
            ("get_status_messages", json!({})),
            ("get_parameter", json!({"name": "WPNAV_SPEED"})),
        ] {
            let e = call(FakeBackend::disconnected("udpin:0.0.0.0:14550"), tool, args)
                .await
                .unwrap_err();
            assert!(e.to_string().contains("udpin:0.0.0.0:14550"), "{tool}");
        }
    }

    #[tokio::test]
    async fn parameter_names_are_upper_cased_and_length_checked() {
        let b = || FakeBackend::new().with_param("WPNAV_SPEED", 500.0);
        let out = call(b(), "get_parameter", json!({"name": "wpnav_speed"}))
            .await
            .unwrap();
        assert_eq!(out.data["value"], 500.0);
        assert_eq!(out.data["name"], "WPNAV_SPEED");
        for bad in ["", "THIS_NAME_IS_TOO_LONG"] {
            let result = call(b(), "get_parameter", json!({"name": bad})).await;
            assert!(
                matches!(result, Err(SkillError::InvalidArgs { .. })),
                "{bad:?}"
            );
        }
    }

    #[tokio::test]
    async fn a_parameter_the_vehicle_does_not_have_is_said_to_be_missing() {
        let e = call(FakeBackend::new(), "get_parameter", json!({"name": "NOPE"})).await;
        let text = e.unwrap_err().to_string();
        assert!(
            text.contains("NOPE is not a parameter of this vehicle"),
            "{text}"
        );
    }

    #[tokio::test]
    async fn status_messages_respect_the_limit() {
        let b = || {
            FakeBackend::new()
                .with_status(4, "PreArm: Compass not calibrated")
                .with_status(6, "EKF3 IMU0 initialised")
        };
        let out = call(b(), "get_status_messages", json!({"limit": 1}))
            .await
            .unwrap();
        assert_eq!(out.data["messages"].as_array().unwrap().len(), 1);
        let out = call(b(), "get_status_messages", json!({})).await.unwrap();
        assert_eq!(out.data["messages"].as_array().unwrap().len(), 2);
        for bad in [0, 51] {
            let result = call(b(), "get_status_messages", json!({"limit": bad})).await;
            assert!(
                matches!(result, Err(SkillError::InvalidArgs { .. })),
                "{bad}"
            );
        }
    }
}
