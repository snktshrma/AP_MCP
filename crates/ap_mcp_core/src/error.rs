//! Errors reported by backends, the registry and skills.

use crate::Profile;

/// Why a backend could not do what was asked.
#[derive(Debug, thiserror::Error)]
pub enum BackendError {
    /// No vehicle has been heard from yet. The text says what the backend is waiting on.
    #[error("not connected to a vehicle: {0}")]
    NotConnected(String),

    /// The vehicle did not answer in time.
    #[error("timed out after {after_s} s waiting for {what}")]
    Timeout {
        /// What was being waited for.
        what: String,
        /// How long the backend waited, in seconds.
        after_s: f32,
    },

    /// This backend has no way to do the operation.
    #[error("the {backend} backend does not support {what}")]
    Unsupported {
        /// Name of the backend.
        backend: &'static str,
        /// The operation that is not supported.
        what: &'static str,
    },

    /// The link to the vehicle failed.
    #[error("link error: {0}")]
    Link(String),

    /// The vehicle answered, and the answer was no.
    #[error("the vehicle refused {what}: {reason}")]
    Rejected {
        /// What was asked of it.
        what: String,
        /// The vehicle's result code, and its own explanation when it gave one.
        reason: String,
    },

    /// The backend was told to change simulators only, and this is not one.
    #[error(
        "the vehicle does not report itself as a simulator, and the server was started \
         with --simulators-only"
    )]
    RealVehicle,

    /// The request does not say which vehicle, or names one that is not there.
    #[error("{0}")]
    NoSuchVehicle(String),
}

/// Why a skill could not be added to the registry.
#[derive(Debug, thiserror::Error)]
pub enum RegistryError {
    /// Two skills share a name.
    #[error("a skill named '{0}' is already registered")]
    Duplicate(&'static str),
}

/// Why a tool call was refused or failed.
#[derive(Debug, thiserror::Error)]
pub enum SkillError {
    /// No skill has this name.
    #[error("unknown tool '{0}'")]
    Unknown(String),

    /// The skill exists but the server's profile does not offer it.
    #[error("tool '{0}' is not available in the {1:?} profile")]
    NotInProfile(String, Profile),

    /// The arguments did not match the skill's schema.
    #[error("invalid arguments for '{tool}': {reason}")]
    InvalidArgs {
        /// The tool that was called.
        tool: String,
        /// What was wrong with the arguments.
        reason: String,
    },

    /// The server's safety rules do not allow the call.
    #[error("'{tool}' was refused: {reason}")]
    Refused {
        /// The tool that was called.
        tool: String,
        /// The rule and the value that broke it.
        reason: String,
    },

    /// The backend failed.
    #[error(transparent)]
    Backend(#[from] BackendError),
}
