//! The interface every vehicle backend implements.

use async_trait::async_trait;

use crate::{
    BackendError, LinkInfo, MissionItem, MoveTarget, Parameter, StatusMessage, VehicleState,
    VehicleSummary,
};

/// Something a backend is able to do. Skills that need a capability the
/// backend lacks are not offered to the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Capability {
    /// Can report vehicle state.
    VehicleState,
    /// Can report the vehicle's text messages.
    StatusMessages,
    /// Can read parameters.
    ParamRead,
    /// Can change parameters.
    ParamWrite,
    /// Can open and close connections while running.
    Links,
    /// Can arm, change mode and move the vehicle.
    Command,
    /// Can read and write missions.
    Mission,
}

/// Which vehicle a request is for: a MAVLink system ID, or `None` for "the
/// only one", which fails when several are heard.
pub type VehicleSelector = Option<u8>;

/// Connections to one or more vehicles.
#[async_trait]
pub trait VehicleBackend: Send + Sync {
    /// Short name used in error messages and logs.
    fn name(&self) -> &'static str;

    /// What this backend can do.
    fn capabilities(&self) -> &[Capability];

    /// The connections that are open or being opened.
    async fn links(&self) -> Vec<LinkInfo>;

    /// Opens another connection.
    async fn connect(&self, address: &str) -> Result<LinkInfo, BackendError>;

    /// Closes a connection.
    async fn disconnect(&self, link_id: u32) -> Result<(), BackendError>;

    /// Every vehicle heard so far.
    async fn vehicles(&self) -> Vec<VehicleSummary>;

    /// The latest known state of a vehicle.
    async fn state(&self, vehicle: VehicleSelector) -> Result<VehicleState, BackendError>;

    /// Recent text messages from a vehicle, newest first.
    async fn status_messages(
        &self,
        vehicle: VehicleSelector,
    ) -> Result<Vec<StatusMessage>, BackendError>;

    /// Whether the vehicle is a simulator and not real hardware.
    async fn is_simulator(&self, vehicle: VehicleSelector) -> Result<bool, BackendError>;

    /// Reads one parameter by its full name.
    async fn get_parameter(
        &self,
        vehicle: VehicleSelector,
        name: &str,
    ) -> Result<f32, BackendError>;

    /// Reads every parameter, sorted by name.
    async fn list_parameters(
        &self,
        vehicle: VehicleSelector,
    ) -> Result<Vec<Parameter>, BackendError>;

    /// Changes one parameter and returns the value the vehicle then reports.
    async fn set_parameter(
        &self,
        vehicle: VehicleSelector,
        name: &str,
        value: f32,
    ) -> Result<f32, BackendError>;

    /// Arms or disarms. Never forces: the vehicle's own checks apply.
    async fn set_armed(&self, vehicle: VehicleSelector, armed: bool) -> Result<(), BackendError>;

    /// Arms or disarms past the vehicle's own checks. A forced disarm stops
    /// the motors even in flight.
    async fn force_armed(&self, vehicle: VehicleSelector, armed: bool) -> Result<(), BackendError>;

    /// Changes flight mode by name.
    async fn set_mode(&self, vehicle: VehicleSelector, mode: &str) -> Result<(), BackendError>;

    /// Starts a climb to a height above the take-off point, in metres.
    async fn takeoff(&self, vehicle: VehicleSelector, altitude_m: f32) -> Result<(), BackendError>;

    /// Starts a move to a target.
    async fn move_to(
        &self,
        vehicle: VehicleSelector,
        target: MoveTarget,
    ) -> Result<(), BackendError>;

    /// Asks for a velocity along the vehicle's own axes, in metres per
    /// second. The vehicle stops by itself unless this is repeated.
    async fn set_velocity(
        &self,
        vehicle: VehicleSelector,
        forward_m_s: f32,
        right_m_s: f32,
        down_m_s: f32,
    ) -> Result<(), BackendError>;

    /// Turns to a heading in degrees; `relative` turns by that much from the current heading.
    async fn set_yaw(
        &self,
        vehicle: VehicleSelector,
        yaw_deg: f32,
        relative: bool,
    ) -> Result<(), BackendError>;

    /// Sets the speed used for moves, in metres per second.
    async fn set_speed(&self, vehicle: VehicleSelector, speed_m_s: f32)
    -> Result<(), BackendError>;

    /// Downloads the mission, home position first.
    async fn mission(&self, vehicle: VehicleSelector) -> Result<Vec<MissionItem>, BackendError>;

    /// Replaces the mission. Item 0 must be the home position.
    async fn set_mission(
        &self,
        vehicle: VehicleSelector,
        items: &[MissionItem],
    ) -> Result<(), BackendError>;

    /// Removes the mission.
    async fn clear_mission(&self, vehicle: VehicleSelector) -> Result<(), BackendError>;

    /// Starts or resumes the stored mission. The vehicle must be armed.
    async fn start_mission(&self, vehicle: VehicleSelector) -> Result<(), BackendError>;

    /// Chooses the mission item the vehicle continues from.
    async fn set_current_mission_item(
        &self,
        vehicle: VehicleSelector,
        seq: u16,
    ) -> Result<(), BackendError>;
}
