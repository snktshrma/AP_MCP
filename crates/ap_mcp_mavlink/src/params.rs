//! The MAVLink parameter protocol: read one, read all, write one.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use ap_mcp_core::{BackendError, Parameter};
use tokio::sync::broadcast::error::RecvError;

use crate::ap::{self, MavMessage};
use crate::options::MAX_PARAM_NAME_LEN;
use crate::target::Target;

/// `PARAM_REQUEST_READ.param_index` value meaning "look the parameter up by name".
const PARAM_INDEX_USE_NAME: i16 = -1;
/// A parameter only a simulated vehicle has.
const SIMULATOR_ONLY_PARAMETER: &str = "SIM_SPEEDUP";
/// A full download is over when nothing has arrived for this long.
const LIST_QUIET_PERIOD: Duration = Duration::from_secs(2);
/// How many times the parameters still missing are asked for one by one.
const LIST_FILL_ROUNDS: u32 = 3;
/// Values this close count as the value the vehicle was asked to store.
const SAME_VALUE_TOLERANCE: f32 = 1e-6;

/// Refuses a malformed name before anything is sent or any vehicle is needed.
pub(crate) fn validate_name(name: &str) -> Result<(), BackendError> {
    if name.is_empty() || name.len() > MAX_PARAM_NAME_LEN || !name.is_ascii() {
        return Err(BackendError::Link(format!(
            "invalid parameter name '{name}': it must be 1 to {MAX_PARAM_NAME_LEN} ASCII characters"
        )));
    }
    Ok(())
}

impl Target {
    /// Reads one parameter and its MAVLink type.
    async fn read_parameter(&self, name: &str) -> Result<(f32, ap::MavParamType), BackendError> {
        validate_name(name)?;
        let request = MavMessage::PARAM_REQUEST_READ(ap::PARAM_REQUEST_READ_DATA {
            param_index: PARAM_INDEX_USE_NAME,
            target_system: self.system,
            target_component: self.component,
            param_id: name.into(),
        });
        self.link
            .request(
                &format!("parameter {name}"),
                &request,
                |header, msg| match msg {
                    MavMessage::PARAM_VALUE(value)
                        if self.sent(header) && value.param_id.to_str() == Ok(name) =>
                    {
                        Some((value.param_value, value.param_type))
                    }
                    _ => None,
                },
            )
            .await
    }

    pub(crate) async fn get_parameter(&self, name: &str) -> Result<f32, BackendError> {
        Ok(self.read_parameter(name).await?.0)
    }

    /// Whether the vehicle is a simulator, told by its `SIM_*` parameters. The answer
    /// is kept only briefly, because real hardware can take a simulator's system ID.
    pub(crate) async fn is_simulator(&self) -> Result<bool, BackendError> {
        let lifetime = self.link.options.simulator_check_lifetime;
        if let Some((known, asked)) = self.link.simulators.lock().await.get(&self.system)
            && asked.elapsed() < lifetime
        {
            return Ok(*known);
        }
        let simulator = match self.read_parameter(SIMULATOR_ONLY_PARAMETER).await {
            Ok(_) => true,
            Err(BackendError::Timeout { .. }) => false,
            Err(other) => return Err(other),
        };
        self.link
            .simulators
            .lock()
            .await
            .insert(self.system, (simulator, Instant::now()));
        Ok(simulator)
    }

    /// Changes one parameter and returns the value the vehicle then reports.
    pub(crate) async fn set_parameter(&self, name: &str, value: f32) -> Result<f32, BackendError> {
        // Reading first proves the parameter exists and gives the type to send back.
        let (_, param_type) = self.read_parameter(name).await?;
        let request = MavMessage::PARAM_SET(ap::PARAM_SET_DATA {
            param_value: value,
            target_system: self.system,
            target_component: self.component,
            param_id: name.into(),
            param_type,
        });
        let stored = self
            .link
            .request(
                &format!("parameter {name} to be set"),
                &request,
                |header, msg| match msg {
                    MavMessage::PARAM_VALUE(reply)
                        if self.sent(header) && reply.param_id.to_str() == Ok(name) =>
                    {
                        Some(reply.param_value)
                    }
                    _ => None,
                },
            )
            .await?;
        if let Some(known) = self.link.parameters.lock().await.get_mut(&self.system) {
            known.insert(name.to_owned(), stored);
        }
        if (stored - value).abs() > SAME_VALUE_TOLERANCE.max(value.abs() * SAME_VALUE_TOLERANCE) {
            return Err(BackendError::Rejected {
                what: format!("setting {name} to {value}"),
                reason: format!("it stored {stored} instead"),
            });
        }
        Ok(stored)
    }

    /// Every parameter, sorted by name. Downloaded once per vehicle and then remembered.
    pub(crate) async fn list_parameters(&self) -> Result<Vec<Parameter>, BackendError> {
        let known = self.link.parameters.lock().await.get(&self.system).cloned();
        let all = match known {
            Some(all) => all,
            None => {
                let all = self.download_parameters().await?;
                self.link
                    .parameters
                    .lock()
                    .await
                    .insert(self.system, all.clone());
                all
            }
        };
        Ok(all
            .into_iter()
            .map(|(name, value)| Parameter { name, value })
            .collect())
    }

    async fn download_parameters(&self) -> Result<BTreeMap<String, f32>, BackendError> {
        let mut messages = self.link.subscribe();
        let mut by_index: BTreeMap<u16, (String, f32)> = BTreeMap::new();
        let mut count: Option<u16> = None;

        let request_all = MavMessage::PARAM_REQUEST_LIST(ap::PARAM_REQUEST_LIST_DATA {
            target_system: self.system,
            target_component: self.component,
        });
        self.link.send(&request_all).await?;

        for round in 0..=LIST_FILL_ROUNDS {
            // Collect until every index is in, or no more of the list arrives. Other
            // traffic does not count, or a busy link would never be seen to go quiet.
            let mut quiet_at = tokio::time::Instant::now() + LIST_QUIET_PERIOD;
            loop {
                if count.is_some_and(|count| by_index.len() >= usize::from(count)) {
                    break;
                }
                match tokio::time::timeout_at(quiet_at, messages.recv()).await {
                    Ok(Ok((header, MavMessage::PARAM_VALUE(value)))) if self.sent(&header) => {
                        // Replies to single reads use index 65535 and are not part of the list.
                        if value.param_index < value.param_count
                            && let Ok(name) = value.param_id.to_str()
                        {
                            count = Some(value.param_count);
                            by_index
                                .insert(value.param_index, (name.to_owned(), value.param_value));
                            quiet_at = tokio::time::Instant::now() + LIST_QUIET_PERIOD;
                        }
                    }
                    Ok(Ok(_)) | Ok(Err(RecvError::Lagged(_))) => {}
                    Ok(Err(RecvError::Closed)) => {
                        return Err(BackendError::Link(
                            "the MAVLink receiver stopped".to_owned(),
                        ));
                    }
                    Err(_quiet) => break,
                }
            }
            let Some(count) = count else {
                return Err(self.link.timeout("the parameter list"));
            };
            let missing: Vec<u16> = (0..count).filter(|i| !by_index.contains_key(i)).collect();
            if missing.is_empty() {
                return Ok(by_index.into_values().collect());
            }
            if round == LIST_FILL_ROUNDS {
                return Err(BackendError::Timeout {
                    what: format!(
                        "the parameter list ({} of {count} parameters never arrived)",
                        missing.len()
                    ),
                    after_s: LIST_QUIET_PERIOD.as_secs_f32() * (LIST_FILL_ROUNDS + 1) as f32,
                });
            }
            tracing::debug!("asking again for {} missing parameters", missing.len());
            for index in missing {
                let by_index_request =
                    MavMessage::PARAM_REQUEST_READ(ap::PARAM_REQUEST_READ_DATA {
                        // Indexes above i16::MAX wrap, which is how MAVLink carries them.
                        param_index: index as i16,
                        target_system: self.system,
                        target_component: self.component,
                        param_id: "".into(),
                    });
                self.link.send(&by_index_request).await?;
            }
        }
        Err(self.link.timeout("the parameter list"))
    }
}
