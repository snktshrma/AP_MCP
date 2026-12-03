//! Vehicle state, the backend trait and the skill registry shared by every part of AP_MCP.

mod backend;
mod error;
#[cfg(any(test, feature = "test-util"))]
mod fake;
mod profile;
mod registry;
mod safety;
mod skill;
mod state;

pub use backend::{Capability, VehicleBackend, VehicleSelector};
pub use error::{BackendError, RegistryError, SkillError};
#[cfg(any(test, feature = "test-util"))]
pub use fake::{FAKE_SYSTEM_ID, FakeBackend};
pub use profile::Profile;
pub use registry::{SYSTEM_ID_ARG, SkillRegistry, ToolDescriptor};
pub use safety::{Limits, PROTECTED_PARAMETER_PREFIXES, Safety};
pub use skill::{SafetyClass, Skill, SkillContext, SkillInfo, SkillOutput};
pub use state::{
    Attitude, Battery, FirmwareVersion, GlobalPosition, Gps, Health, LinkInfo, LocalPosition,
    MissionItem, MoveTarget, Parameter, ReleaseType, StatusMessage, VehicleKind, VehicleState,
    VehicleSummary,
};
