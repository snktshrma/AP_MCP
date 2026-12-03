//! What a skill is: one thing the host model can ask the vehicle to do.

use std::sync::Arc;
use std::time::Duration;

use async_trait::async_trait;
use schemars::JsonSchema;
use serde::de::DeserializeOwned;

use crate::{Capability, Safety, SkillError, VehicleBackend};

/// How much a skill can change, which decides the profiles that offer it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyClass {
    /// Only reads from the vehicle.
    Read,
    /// Opens or closes a connection; never commands a vehicle.
    Connect,
    /// Makes the vehicle safer, such as stopping or landing.
    Deescalate,
    /// Moves the vehicle or something on it.
    Actuate,
    /// Changes stored configuration.
    Configure,
}

impl SafetyClass {
    /// Whether skills of this class can change what the vehicle does or stores.
    pub fn changes_vehicle(self) -> bool {
        matches!(
            self,
            SafetyClass::Deescalate | SafetyClass::Actuate | SafetyClass::Configure
        )
    }
}

/// The fixed facts about a skill.
#[derive(Debug, Clone)]
pub struct SkillInfo {
    /// Tool name shown to the host.
    pub name: &'static str,
    /// What the tool does, written for the model that will choose it.
    pub description: &'static str,
    /// How much the skill can change.
    pub class: SafetyClass,
    /// What the backend must support for the skill to work.
    pub capability: Capability,
}

/// What a running skill is given to work with.
#[derive(Clone)]
pub struct SkillContext {
    /// The vehicle connection.
    pub backend: Arc<dyn VehicleBackend>,
    /// The safety settings in force.
    pub safety: Safety,
    /// How long a tool waits for a movement to finish before it returns
    /// what has happened so far.
    pub motion_wait: Duration,
}

/// What a skill returns.
#[derive(Debug, Clone, PartialEq)]
pub struct SkillOutput {
    /// One or two sentences for the model to read.
    pub summary: String,
    /// The same result as structured data.
    pub data: serde_json::Value,
}

/// One operation offered to the host as a tool. Its input schema is generated
/// from [`Skill::Args`].
#[async_trait]
pub trait Skill: Send + Sync + 'static {
    /// The arguments the skill takes. Mark the struct
    /// `#[serde(deny_unknown_fields)]` so misspelt arguments are refused.
    type Args: DeserializeOwned + JsonSchema + Send + 'static;

    /// The fixed facts about the skill.
    fn info(&self) -> SkillInfo;

    /// Runs the skill with arguments that have already been validated.
    async fn run(&self, ctx: &SkillContext, args: Self::Args) -> Result<SkillOutput, SkillError>;
}
