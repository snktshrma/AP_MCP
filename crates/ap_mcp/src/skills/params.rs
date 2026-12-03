//! Skills that list, look up and change parameters.

use std::collections::BTreeSet;
use std::sync::Arc;

use ap_mcp_core::{
    BackendError, Capability, SafetyClass, Skill, SkillContext, SkillError, SkillInfo, SkillOutput,
    VehicleKind, VehicleSelector,
};
use async_trait::async_trait;
use schemars::JsonSchema;
use serde::Deserialize;
use serde_json::json;

use super::common::{invalid_args, refused, result_limit, tidy_name, to_data};
use crate::param_docs::{ParamDoc, ParamDocs};

const DEFAULT_LIST_LIMIT: u32 = 100;
const MAX_LIST_LIMIT: u32 = 2000;
const DEFAULT_SEARCH_LIMIT: u32 = 10;
const MAX_SEARCH_LIMIT: u32 = 50;
/// How many similar names a parameter the vehicle does not have is answered with.
const MAX_SIMILAR_NAMES: usize = 12;

/// Reads one parameter, explaining a name the vehicle does not have.
pub(crate) async fn read_parameter(
    ctx: &SkillContext,
    docs: &ParamDocs,
    tool: &str,
    vehicle: VehicleSelector,
    name: &str,
) -> Result<f32, SkillError> {
    match ctx.backend.get_parameter(vehicle, name).await {
        Ok(value) => Ok(value),
        Err(error) => Err(explain_missing(ctx, docs, tool, vehicle, name, error).await),
    }
}

/// Explains a parameter the vehicle did not answer for. A vehicle stays silent
/// about a name it does not have, so its own list settles whether that is why.
async fn explain_missing(
    ctx: &SkillContext,
    docs: &ParamDocs,
    tool: &str,
    vehicle: VehicleSelector,
    name: &str,
    error: BackendError,
) -> SkillError {
    if !matches!(error, BackendError::Timeout { .. }) {
        return error.into();
    }
    let (Ok(state), Ok(known)) = (
        ctx.backend.state(vehicle).await,
        ctx.backend.list_parameters(vehicle).await,
    ) else {
        return error.into();
    };
    if known.iter().any(|parameter| parameter.name == name) {
        return error.into();
    }

    let mut reason = format!("{name} is not a parameter of this vehicle");
    if let Some(firmware) = &state.firmware {
        reason.push_str(&format!(", a {:?} running {firmware}", state.kind));
    }
    reason.push('.');
    let elsewhere = docs.releases_documenting(state.kind, name).await;
    if !elsewhere.is_empty() {
        reason.push_str(&format!(
            " It is documented for ArduPilot {}, so it has probably been renamed or removed.",
            elsewhere.join(", ")
        ));
    }
    // Parameters of one subsystem share the name up to the first underscore.
    let family = name.split_inclusive('_').next().unwrap_or(name);
    let similar: Vec<&str> = known
        .iter()
        .map(|parameter| parameter.name.as_str())
        .filter(|known| known.starts_with(family))
        .take(MAX_SIMILAR_NAMES)
        .collect();
    if similar.is_empty() {
        reason.push_str(" Use search_parameters to find the one you need.");
    } else {
        reason.push_str(&format!(
            " Parameters it does have starting with {family}: {}.",
            similar.join(", ")
        ));
    }
    refused(tool, reason)
}

unit_skill! {
    /// Lists the vehicle's parameters.
    ListParameters = "list_parameters"
}

/// Arguments for [`ListParameters`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ListParametersArgs {
    /// Only parameters whose name starts with this, for example BATT_.
    pub prefix: Option<String>,
    /// The most parameters to return, from 1 to 2000. Defaults to 100.
    pub limit: Option<u32>,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for ListParameters {
    type Args = ListParametersArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "List the parameters stored on the vehicle with their values, \
                sorted by name, under `parameters`. Give a prefix such as BATT_ to narrow \
                the list; `total` is how many matched and `truncated` says whether the \
                limit cut the list short. The first call downloads every parameter, which \
                takes a few seconds on a fast link and longer over a radio.",
            class: SafetyClass::Read,
            capability: Capability::ParamRead,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: ListParametersArgs,
    ) -> Result<SkillOutput, SkillError> {
        let limit = result_limit(Self::NAME, args.limit, DEFAULT_LIST_LIMIT, MAX_LIST_LIMIT)?;
        let prefix = args.prefix.unwrap_or_default().trim().to_ascii_uppercase();
        let mut matching = ctx.backend.list_parameters(args.system_id).await?;
        matching.retain(|parameter| parameter.name.starts_with(&prefix));
        let total = matching.len();
        matching.truncate(limit);
        let truncated = matching.len() < total;
        let shown = matching.len();
        let summary = if truncated {
            format!("{total} parameter(s) match; showing the first {shown}")
        } else {
            format!("{total} parameter(s)")
        };
        Ok(SkillOutput {
            summary,
            data: json!({
                "parameters": to_data(Self::NAME, &matching)?,
                "total": total,
                "truncated": truncated,
            }),
        })
    }
}

/// Searches the parameter documentation.
pub struct SearchParameters {
    /// Where the documentation comes from.
    pub docs: Arc<ParamDocs>,
}

impl SearchParameters {
    const NAME: &'static str = "search_parameters";

    /// The kind of vehicle a `firmware` argument names.
    fn firmware_kind(firmware: &str) -> Result<VehicleKind, SkillError> {
        match firmware.trim().to_ascii_lowercase().as_str() {
            "copter" => Ok(VehicleKind::Copter),
            "plane" => Ok(VehicleKind::Plane),
            "rover" => Ok(VehicleKind::Rover),
            "sub" => Ok(VehicleKind::Sub),
            other => Err(invalid_args(
                Self::NAME,
                format!("firmware must be copter, plane, rover or sub, got '{other}'"),
            )),
        }
    }
}

/// Arguments for [`SearchParameters`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SearchParametersArgs {
    /// Words to look for in parameter names and descriptions, for example
    /// "battery failsafe". Every word must match.
    pub query: String,
    /// The most results to return, from 1 to 50. Defaults to 10.
    pub limit: Option<u32>,
    /// MAVLink system ID of the vehicle whose firmware to search. Leave out
    /// when only one is connected.
    pub system_id: Option<u8>,
    /// Firmware to search when no vehicle is connected: copter, plane, rover or sub.
    pub firmware: Option<String>,
}

#[async_trait]
impl Skill for SearchParameters {
    type Args = SearchParametersArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Search ArduPilot's parameter documentation by words, to find the \
                parameter that controls something. Each result under `results` has the \
                name, a title, a description, units, the documented range, and the meaning \
                of each value or bit. A vehicle on a stable release is searched in that \
                release's documentation, and any other in the latest; `documentation` says \
                which. `on_vehicle` says whether the connected vehicle has the parameter.",
            class: SafetyClass::Read,
            capability: Capability::ParamRead,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: SearchParametersArgs,
    ) -> Result<SkillOutput, SkillError> {
        let limit = result_limit(
            Self::NAME,
            args.limit,
            DEFAULT_SEARCH_LIMIT,
            MAX_SEARCH_LIMIT,
        )?;
        // With a firmware named there is no vehicle to match a release or a list to.
        let (kind, firmware, on_vehicle) = match args.firmware.as_deref() {
            Some(firmware) => (Self::firmware_kind(firmware)?, None, None),
            None => {
                let state = ctx.backend.state(args.system_id).await?;
                let known = ctx.backend.list_parameters(args.system_id).await.ok();
                let names: Option<BTreeSet<String>> =
                    known.map(|all| all.into_iter().map(|parameter| parameter.name).collect());
                (state.kind, state.firmware, names)
            }
        };
        let docs = self
            .docs
            .for_vehicle(kind, firmware.as_ref())
            .await
            .map_err(|reason| refused(Self::NAME, reason))?;
        let documentation = docs.describes();
        let has = |doc: &ParamDoc| on_vehicle.as_ref().map(|names| names.contains(&doc.name));
        let mut found = docs.search(&args.query, usize::MAX);
        // Stable, so parameters the vehicle has come first and each group keeps its ranking.
        found.sort_by_key(|doc| has(doc) == Some(false));
        let mut names = Vec::new();
        let mut results = Vec::new();
        for doc in found.into_iter().take(limit) {
            let has_it = has(doc);
            names.push(match has_it {
                Some(false) => format!("{} (not on this vehicle)", doc.name),
                _ => doc.name.clone(),
            });
            let mut result = to_data(Self::NAME, doc)?;
            if let Some(has_it) = has_it {
                result["on_vehicle"] = json!(has_it);
            }
            results.push(result);
        }
        let summary = if names.is_empty() {
            format!(
                "No {kind:?} parameter documented for {documentation} matches '{}'",
                args.query
            )
        } else {
            format!(
                "{} match(es) in the documentation for {documentation}: {}",
                names.len(),
                names.join(", ")
            )
        };
        Ok(SkillOutput {
            summary,
            data: json!({ "results": results, "documentation": documentation }),
        })
    }
}

/// Changes one parameter.
pub struct SetParameter {
    /// Where the documentation used to check the value comes from.
    pub docs: Arc<ParamDocs>,
}

impl SetParameter {
    const NAME: &'static str = "set_parameter";
}

/// Arguments for [`SetParameter`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetParameterArgs {
    /// Full ArduPilot parameter name, at most 16 characters, for example WP_SPD.
    pub name: String,
    /// The new value, in the parameter's own units.
    pub value: f32,
    /// Set true to store a value outside the documented range or choices.
    /// Only do this when the user has asked for that exact value.
    pub outside_documented_range: Option<bool>,
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

#[async_trait]
impl Skill for SetParameter {
    type Args = SetParameterArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Change one parameter on the vehicle and report the old value and \
                the value the vehicle then holds. The value is checked against ArduPilot's \
                documented range or choices and refused when outside them, unless \
                outside_documented_range is true. `reboot_required` says when the change \
                only takes effect after a reboot.",
            class: SafetyClass::Configure,
            capability: Capability::ParamWrite,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: SetParameterArgs,
    ) -> Result<SkillOutput, SkillError> {
        let name = tidy_name(Self::NAME, &args.name)?;
        if !args.value.is_finite() {
            return Err(invalid_args(
                Self::NAME,
                format!("value must be a number, got {}", args.value),
            ));
        }
        ctx.safety.check_parameter_write(Self::NAME, &name)?;

        let state = ctx.backend.state(args.system_id).await?;
        // Documentation that cannot be loaded does not block the change; the
        // vehicle's own handling of the value still applies.
        let doc = match self
            .docs
            .for_vehicle(state.kind, state.firmware.as_ref())
            .await
        {
            Ok(docs) => docs.get(&name).cloned(),
            Err(_unavailable) => None,
        };
        if let Some(doc) = &doc {
            if doc.read_only {
                return Err(refused(
                    Self::NAME,
                    format!("{name} is documented as read-only; the vehicle sets it itself"),
                ));
            }
            if !args.outside_documented_range.unwrap_or(false) {
                doc.check_value(args.value).map_err(|problem| {
                    refused(
                        Self::NAME,
                        format!(
                            "{problem}. Set outside_documented_range to true only if the user \
                             asked for this exact value"
                        ),
                    )
                })?;
            }
        }

        let old = read_parameter(ctx, &self.docs, Self::NAME, args.system_id, &name).await?;
        let new = ctx
            .backend
            .set_parameter(args.system_id, &name, args.value)
            .await?;
        let reboot_required = doc.as_ref().is_some_and(|doc| doc.reboot_required);
        let mut summary = format!("{name} changed from {old} to {new}");
        if reboot_required {
            summary.push_str("; reboot the vehicle for it to take effect");
        }
        Ok(SkillOutput {
            summary,
            data: json!({
                "name": name,
                "old_value": old,
                "value": new,
                "reboot_required": reboot_required,
                "documented": doc.is_some(),
            }),
        })
    }
}

#[cfg(test)]
mod tests {
    use ap_mcp_core::{FakeBackend, Safety, SkillError};
    use serde_json::json;

    use crate::param_docs::tests::{stable, two_releases};
    use crate::param_docs::{DocSource, ParamDocs};
    use crate::skills::common::testing::{call_with, call_with_docs, fly, read_only};

    fn vehicle() -> FakeBackend {
        FakeBackend::new()
            .with_param("BATT_CAPACITY", 3300.0)
            .with_param("BATT_FS_LOW_ACT", 0.0)
            .with_param("FENCE_ENABLE", 1.0)
            .with_param("FRAME_CLASS", 1.0)
            .with_param("WP_SPD", 5.0)
    }

    #[tokio::test]
    async fn parameters_are_listed_by_prefix_and_limited() {
        let b = vehicle();
        let all = read_only(&b, "list_parameters", json!({})).await;
        assert_eq!(all.unwrap().data["total"], 5);
        let batt = read_only(&b, "list_parameters", json!({"prefix": "batt_"}))
            .await
            .unwrap();
        assert_eq!(batt.data["total"], 2);
        assert_eq!(batt.data["parameters"][0]["name"], "BATT_CAPACITY");
        let one = read_only(&b, "list_parameters", json!({"limit": 1}))
            .await
            .unwrap();
        assert_eq!(one.data["truncated"], true);
        assert_eq!(one.data["parameters"].as_array().unwrap().len(), 1);
    }

    #[tokio::test]
    async fn the_documentation_is_searched_for_the_connected_vehicle() {
        let args = json!({"query": "battery failsafe"});
        let out = read_only(&vehicle(), "search_parameters", args)
            .await
            .unwrap();
        assert_eq!(out.data["results"][0]["name"], "BATT_FS_LOW_ACT");
        assert_eq!(out.data["results"][0]["values"]["1"], "Land");
    }

    #[tokio::test]
    async fn search_results_say_whether_the_vehicle_has_each_parameter() {
        let b = FakeBackend::new().with_param("BATT_CAPACITY", 3300.0);
        let out = read_only(&b, "search_parameters", json!({"query": "battery"}))
            .await
            .unwrap();
        let results = out.data["results"].as_array().unwrap();
        let on_vehicle = |name: &str| {
            let hit = results.iter().find(|r| r["name"] == name).unwrap();
            hit["on_vehicle"].clone()
        };
        assert_eq!(on_vehicle("BATT_CAPACITY"), true);
        assert_eq!(on_vehicle("BATT_FS_LOW_ACT"), false);
        assert!(
            out.summary
                .contains("BATT_FS_LOW_ACT (not on this vehicle)"),
            "{}",
            out.summary
        );
    }

    #[tokio::test]
    async fn parameters_the_vehicle_has_come_first_in_a_search() {
        let b = FakeBackend::new().with_param("BATT_FS_LOW_ACT", 0.0);
        let args = json!({"query": "battery", "limit": 1});
        let out = read_only(&b, "search_parameters", args).await.unwrap();
        assert_eq!(out.data["results"][0]["name"], "BATT_FS_LOW_ACT");
        assert_eq!(out.data["results"].as_array().unwrap().len(), 1);
    }

    #[tokio::test]
    async fn a_missing_parameter_is_explained_from_the_vehicle_and_other_releases() {
        let mut state = FakeBackend::default_state();
        state.firmware = Some(stable(4, 7, 1));
        let b = FakeBackend::new()
            .with_state(state)
            .with_param("ARMING_SKIPCHK", 0.0)
            .with_param("ARMING_REQUIRE", 1.0)
            .with_param("WP_SPD", 5.0);
        let dir = two_releases("missing");
        for (tool, args) in [
            ("get_parameter", json!({"name": "ARMING_CHECK"})),
            ("set_parameter", json!({"name": "ARMING_CHECK", "value": 0})),
        ] {
            let docs = ParamDocs::with_cache_dir(DocSource::Download, Some(dir.clone()));
            let e = call_with_docs(&b, Safety::default(), docs, tool, args)
                .await
                .unwrap_err();
            let text = e.to_string();
            assert!(
                text.contains("ARMING_CHECK is not a parameter of this vehicle"),
                "{text}"
            );
            assert!(text.contains("4.7.1 stable"), "{text}");
            assert!(text.contains("documented for ArduPilot 4.6.3"), "{text}");
            assert!(text.contains("ARMING_REQUIRE, ARMING_SKIPCHK"), "{text}");
            assert!(!text.contains("WP_SPD"), "{text}");
        }
        assert!(b.actions().is_empty());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[tokio::test]
    async fn the_documentation_can_be_searched_with_no_vehicle() {
        let b = FakeBackend::disconnected("udpin:0.0.0.0:14550");
        let args = json!({"query": "speed", "firmware": "copter"});
        let out = read_only(&b, "search_parameters", args).await;
        assert_eq!(out.unwrap().data["results"][0]["name"], "WP_SPD");
    }

    #[tokio::test]
    async fn a_parameter_is_changed_and_both_values_reported() {
        let b = vehicle();
        let out = fly(&b, "set_parameter", json!({"name": "wp_spd", "value": 8}))
            .await
            .unwrap();
        assert_eq!(
            (&out.data["old_value"], &out.data["value"]),
            (&json!(5.0), &json!(8.0))
        );
        assert_eq!(b.actions(), vec!["set_parameter WP_SPD 8"]);
    }

    #[tokio::test]
    async fn a_value_outside_the_documented_range_needs_saying_so() {
        let b = vehicle();
        let e = fly(&b, "set_parameter", json!({"name": "WP_SPD", "value": 50}))
            .await
            .unwrap_err();
        assert!(matches!(e, SkillError::Refused { .. }));
        assert!(e.to_string().contains("0.1 to 20"), "{e}");
        assert!(b.actions().is_empty());

        let args = json!({"name": "WP_SPD", "value": 50, "outside_documented_range": true});
        assert!(fly(&b, "set_parameter", args).await.is_ok());
    }

    #[tokio::test]
    async fn a_guarding_parameter_is_changed_unless_the_server_protects_them() {
        let b = vehicle().with_param("DISARM_DELAY", 10.0).real_vehicle();
        let args = json!({"name": "DISARM_DELAY", "value": 0});
        let out = call_with(&b, Safety::default(), "set_parameter", args).await;
        assert!(out.is_ok(), "{out:?}");
        assert_eq!(b.actions(), vec!["set_parameter DISARM_DELAY 0"]);
    }

    #[tokio::test]
    async fn protected_parameters_cannot_be_changed_even_when_forced() {
        let b = vehicle();
        let args = json!({"name": "FENCE_ENABLE", "value": 0, "outside_documented_range": true});
        let e = fly(&b, "set_parameter", args).await.unwrap_err();
        assert!(e.to_string().contains("FENCE_"), "{e}");
        assert!(b.actions().is_empty());
    }

    #[tokio::test]
    async fn a_change_that_needs_a_reboot_says_so() {
        let out = fly(
            &vehicle(),
            "set_parameter",
            json!({"name": "FRAME_CLASS", "value": 2}),
        )
        .await
        .unwrap();
        assert_eq!(out.data["reboot_required"], true);
        assert!(out.summary.contains("reboot"));
    }

    #[tokio::test]
    async fn parameters_cannot_be_changed_in_the_read_only_profile() {
        let args = json!({"name": "WP_SPD", "value": 8});
        let e = read_only(&vehicle(), "set_parameter", args).await;
        assert!(matches!(e, Err(SkillError::NotInProfile(..))));
    }
}
