//! An in-memory backend for tests.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use async_trait::async_trait;

use crate::{
    BackendError, Capability, GlobalPosition, LinkInfo, MissionItem, MoveTarget, Parameter,
    StatusMessage, VehicleBackend, VehicleKind, VehicleSelector, VehicleState, VehicleSummary,
};

/// System ID of the fake's one vehicle.
pub const FAKE_SYSTEM_ID: u8 = 1;
const FAKE_LINK_ID: u32 = 1;
const FAKE_ADDRESS: &str = "fake:";

#[derive(Debug)]
struct Inner {
    state: VehicleState,
    params: BTreeMap<String, f32>,
    status: Vec<StatusMessage>,
    mission: Vec<MissionItem>,
    links: Vec<LinkInfo>,
    /// One line per call that changed something, in order.
    actions: Vec<String>,
}

/// A backend that answers from values set by the test, with no vehicle involved.
/// Commands take effect at once, and clones share the same vehicle.
#[derive(Debug, Clone)]
pub struct FakeBackend {
    waiting_on: Option<String>,
    simulator: bool,
    ignores_commands: bool,
    capabilities: Vec<Capability>,
    inner: Arc<Mutex<Inner>>,
}

impl FakeBackend {
    /// A connected, disarmed, simulated Copter in `STABILIZE` with every capability.
    pub fn new() -> Self {
        Self {
            waiting_on: None,
            simulator: true,
            ignores_commands: false,
            capabilities: vec![
                Capability::VehicleState,
                Capability::StatusMessages,
                Capability::ParamRead,
                Capability::ParamWrite,
                Capability::Links,
                Capability::Command,
                Capability::Mission,
            ],
            inner: Arc::new(Mutex::new(Inner {
                state: Self::default_state(),
                params: BTreeMap::new(),
                status: Vec::new(),
                mission: Vec::new(),
                links: vec![LinkInfo {
                    id: FAKE_LINK_ID,
                    address: FAKE_ADDRESS.to_owned(),
                    open: true,
                    error: None,
                    vehicles: vec![FAKE_SYSTEM_ID],
                }],
                actions: Vec::new(),
            })),
        }
    }

    /// A backend that has not found a vehicle; every vehicle request fails
    /// with [`BackendError::NotConnected`] carrying `waiting_on`.
    pub fn disconnected(waiting_on: &str) -> Self {
        Self {
            waiting_on: Some(waiting_on.to_owned()),
            ..Self::new()
        }
    }

    /// The state [`FakeBackend::new`] starts with.
    pub fn default_state() -> VehicleState {
        VehicleState {
            system_id: FAKE_SYSTEM_ID,
            kind: VehicleKind::Copter,
            firmware: None,
            armed: false,
            flying: false,
            failsafe: false,
            mode: "STABILIZE".to_owned(),
            link_ok: true,
            heartbeat_age_s: 0.0,
            global: None,
            local: None,
            attitude: None,
            battery: None,
            gps: None,
            health: None,
        }
    }

    /// Replaces the reported state.
    pub fn with_state(self, state: VehicleState) -> Self {
        self.lock().state = state;
        self
    }

    /// Adds a parameter the backend will answer for.
    pub fn with_param(self, name: &str, value: f32) -> Self {
        self.lock().params.insert(name.to_owned(), value);
        self
    }

    /// Appends a status message.
    pub fn with_status(self, severity: u8, text: &str) -> Self {
        self.lock().status.push(StatusMessage {
            severity,
            text: text.to_owned(),
            age_s: 0.0,
        });
        self
    }

    /// Replaces the advertised capabilities.
    pub fn with_capabilities(mut self, caps: &[Capability]) -> Self {
        self.capabilities = caps.to_vec();
        self
    }

    /// Makes the vehicle report itself as real hardware, not a simulator.
    pub fn real_vehicle(mut self) -> Self {
        self.simulator = false;
        self
    }

    /// Makes the vehicle accept arming and mode changes without acting on
    /// them, as one does when its acknowledgement and its state disagree.
    pub fn ignoring_commands(mut self) -> Self {
        self.ignores_commands = true;
        self
    }

    /// Every call that changed something, oldest first, for tests to assert on.
    pub fn actions(&self) -> Vec<String> {
        self.lock().actions.clone()
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        // A test that panicked while holding the lock leaves the data usable.
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Checks a vehicle is there and is the one asked for, then locks the data.
    fn vehicle(&self, vehicle: VehicleSelector) -> Result<MutexGuard<'_, Inner>, BackendError> {
        if let Some(what) = &self.waiting_on {
            return Err(BackendError::NotConnected(what.clone()));
        }
        match vehicle {
            None | Some(FAKE_SYSTEM_ID) => Ok(self.lock()),
            Some(other) => Err(BackendError::NoSuchVehicle(format!(
                "no vehicle with system id {other}; the only one is {FAKE_SYSTEM_ID}"
            ))),
        }
    }
}

/// What a real vehicle's silence about an unknown parameter becomes.
fn unanswered_parameter(name: &str) -> BackendError {
    BackendError::Timeout {
        what: format!("parameter {name}"),
        after_s: 0.0,
    }
}

impl Default for FakeBackend {
    fn default() -> Self {
        Self::new()
    }
}

#[async_trait]
impl VehicleBackend for FakeBackend {
    fn name(&self) -> &'static str {
        "fake"
    }

    fn capabilities(&self) -> &[Capability] {
        &self.capabilities
    }

    async fn links(&self) -> Vec<LinkInfo> {
        self.lock().links.clone()
    }

    async fn connect(&self, address: &str) -> Result<LinkInfo, BackendError> {
        let mut inner = self.lock();
        let link = LinkInfo {
            id: inner.links.iter().map(|l| l.id).max().unwrap_or(0) + 1,
            address: address.to_owned(),
            open: true,
            error: None,
            vehicles: Vec::new(),
        };
        inner.links.push(link.clone());
        inner.actions.push(format!("connect {address}"));
        Ok(link)
    }

    async fn disconnect(&self, link_id: u32) -> Result<(), BackendError> {
        let mut inner = self.lock();
        let before = inner.links.len();
        inner.links.retain(|l| l.id != link_id);
        if inner.links.len() == before {
            return Err(BackendError::Link(format!("no link with id {link_id}")));
        }
        inner.actions.push(format!("disconnect {link_id}"));
        Ok(())
    }

    async fn vehicles(&self) -> Vec<VehicleSummary> {
        if self.waiting_on.is_some() {
            return Vec::new();
        }
        let inner = self.lock();
        vec![VehicleSummary {
            system_id: inner.state.system_id,
            link_id: FAKE_LINK_ID,
            kind: inner.state.kind,
            mode: inner.state.mode.clone(),
            armed: inner.state.armed,
            link_ok: inner.state.link_ok,
        }]
    }

    async fn state(&self, vehicle: VehicleSelector) -> Result<VehicleState, BackendError> {
        Ok(self.vehicle(vehicle)?.state.clone())
    }

    async fn status_messages(
        &self,
        vehicle: VehicleSelector,
    ) -> Result<Vec<StatusMessage>, BackendError> {
        Ok(self.vehicle(vehicle)?.status.clone())
    }

    async fn is_simulator(&self, vehicle: VehicleSelector) -> Result<bool, BackendError> {
        drop(self.vehicle(vehicle)?);
        Ok(self.simulator)
    }

    async fn get_parameter(
        &self,
        vehicle: VehicleSelector,
        name: &str,
    ) -> Result<f32, BackendError> {
        self.vehicle(vehicle)?
            .params
            .get(name)
            .copied()
            .ok_or_else(|| unanswered_parameter(name))
    }

    async fn list_parameters(
        &self,
        vehicle: VehicleSelector,
    ) -> Result<Vec<Parameter>, BackendError> {
        let inner = self.vehicle(vehicle)?;
        Ok(inner
            .params
            .iter()
            .map(|(name, value)| Parameter {
                name: name.clone(),
                value: *value,
            })
            .collect())
    }

    async fn set_parameter(
        &self,
        vehicle: VehicleSelector,
        name: &str,
        value: f32,
    ) -> Result<f32, BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if !inner.params.contains_key(name) {
            return Err(unanswered_parameter(name));
        }
        inner.params.insert(name.to_owned(), value);
        inner.actions.push(format!("set_parameter {name} {value}"));
        Ok(value)
    }

    async fn set_armed(&self, vehicle: VehicleSelector, armed: bool) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if !self.ignores_commands {
            inner.state.armed = armed;
        }
        inner.actions.push(format!("set_armed {armed}"));
        Ok(())
    }

    async fn force_armed(&self, vehicle: VehicleSelector, armed: bool) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if !self.ignores_commands {
            inner.state.armed = armed;
        }
        inner.actions.push(format!("force_armed {armed}"));
        Ok(())
    }

    async fn set_mode(&self, vehicle: VehicleSelector, mode: &str) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if !self.ignores_commands {
            inner.state.mode = mode.to_owned();
        }
        inner.actions.push(format!("set_mode {mode}"));
        Ok(())
    }

    async fn takeoff(&self, vehicle: VehicleSelector, altitude_m: f32) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if !inner.state.armed {
            return Err(BackendError::Rejected {
                what: "take-off".to_owned(),
                reason: "FAILED (the vehicle is not armed)".to_owned(),
            });
        }
        inner.state.flying = true;
        let global = inner.state.global.get_or_insert(GlobalPosition {
            lat_deg: -35.363_262,
            lon_deg: 149.165_237,
            alt_amsl_m: 584.0,
            alt_rel_m: 0.0,
            age_s: 0.0,
        });
        global.alt_amsl_m += altitude_m - global.alt_rel_m;
        global.alt_rel_m = altitude_m;
        inner.actions.push(format!("takeoff {altitude_m}"));
        Ok(())
    }

    async fn move_to(
        &self,
        vehicle: VehicleSelector,
        target: MoveTarget,
    ) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if let (
            MoveTarget::Global {
                lat_deg,
                lon_deg,
                alt_rel_m,
            },
            Some(global),
        ) = (target, inner.state.global.as_mut())
        {
            global.lat_deg = lat_deg;
            global.lon_deg = lon_deg;
            global.alt_rel_m = alt_rel_m;
        }
        inner.actions.push(format!("move_to {target:?}"));
        Ok(())
    }

    async fn set_velocity(
        &self,
        vehicle: VehicleSelector,
        forward_m_s: f32,
        right_m_s: f32,
        down_m_s: f32,
    ) -> Result<(), BackendError> {
        self.vehicle(vehicle)?
            .actions
            .push(format!("set_velocity {forward_m_s} {right_m_s} {down_m_s}"));
        Ok(())
    }

    async fn set_yaw(
        &self,
        vehicle: VehicleSelector,
        yaw_deg: f32,
        relative: bool,
    ) -> Result<(), BackendError> {
        self.vehicle(vehicle)?
            .actions
            .push(format!("set_yaw {yaw_deg} relative={relative}"));
        Ok(())
    }

    async fn set_speed(
        &self,
        vehicle: VehicleSelector,
        speed_m_s: f32,
    ) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        inner.actions.push(format!("set_speed {speed_m_s}"));
        Ok(())
    }

    async fn mission(&self, vehicle: VehicleSelector) -> Result<Vec<MissionItem>, BackendError> {
        Ok(self.vehicle(vehicle)?.mission.clone())
    }

    async fn set_mission(
        &self,
        vehicle: VehicleSelector,
        items: &[MissionItem],
    ) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        inner.mission = items.to_vec();
        inner
            .actions
            .push(format!("set_mission {} items", items.len()));
        Ok(())
    }

    async fn clear_mission(&self, vehicle: VehicleSelector) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        inner.mission.clear();
        inner.actions.push("clear_mission".to_owned());
        Ok(())
    }

    async fn start_mission(&self, vehicle: VehicleSelector) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if !self.ignores_commands {
            inner.state.mode = "AUTO".to_owned();
        }
        inner.actions.push("start_mission".to_owned());
        Ok(())
    }

    async fn set_current_mission_item(
        &self,
        vehicle: VehicleSelector,
        seq: u16,
    ) -> Result<(), BackendError> {
        let mut inner = self.vehicle(vehicle)?;
        if usize::from(seq) >= inner.mission.len() {
            return Err(BackendError::Rejected {
                what: format!("mission item {seq}"),
                reason: "the mission has no such item".to_owned(),
            });
        }
        inner
            .actions
            .push(format!("set_current_mission_item {seq}"));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn new_fake_reports_a_disarmed_copter() {
        let b = FakeBackend::new();
        let s = b.state(None).await.unwrap();
        assert_eq!(s.kind, VehicleKind::Copter);
        assert!(!s.armed);
        assert_eq!(s.mode, "STABILIZE");
        assert!(s.link_ok);
    }

    #[tokio::test]
    async fn disconnected_fake_refuses_everything_with_the_address() {
        let b = FakeBackend::disconnected("udpin:0.0.0.0:14550");
        let e = b.state(None).await.unwrap_err();
        assert!(matches!(e, BackendError::NotConnected(_)));
        assert!(e.to_string().contains("udpin:0.0.0.0:14550"));
        assert!(b.get_parameter(None, "WPNAV_SPEED").await.is_err());
        assert!(b.status_messages(None).await.is_err());
        assert!(b.vehicles().await.is_empty());
    }

    #[tokio::test]
    async fn params_are_found_by_name_and_missing_ones_time_out() {
        let b = FakeBackend::new().with_param("WPNAV_SPEED", 500.0);
        assert_eq!(b.get_parameter(None, "WPNAV_SPEED").await.unwrap(), 500.0);
        assert!(matches!(
            b.get_parameter(None, "NOPE").await,
            Err(BackendError::Timeout { .. })
        ));
    }

    #[tokio::test]
    async fn another_system_id_is_no_such_vehicle() {
        let e = FakeBackend::new().state(Some(7)).await.unwrap_err();
        assert!(matches!(e, BackendError::NoSuchVehicle(_)));
    }

    #[tokio::test]
    async fn commands_change_the_state_and_are_recorded() {
        let b = FakeBackend::new();
        assert!(b.takeoff(None, 5.0).await.is_err());
        b.set_mode(None, "GUIDED").await.unwrap();
        b.set_armed(None, true).await.unwrap();
        b.takeoff(None, 5.0).await.unwrap();
        let s = b.state(None).await.unwrap();
        assert!(s.armed && s.flying);
        assert_eq!(s.global.unwrap().alt_rel_m, 5.0);
        assert_eq!(
            b.actions(),
            vec!["set_mode GUIDED", "set_armed true", "takeoff 5"]
        );
    }

    #[tokio::test]
    async fn a_velocity_is_recorded() {
        let b = FakeBackend::new();
        b.set_velocity(None, 1.0, 0.0, -0.5).await.unwrap();
        assert_eq!(b.actions(), vec!["set_velocity 1 0 -0.5"]);
    }

    #[tokio::test]
    async fn a_backend_can_be_shared_as_a_trait_object() {
        let b: std::sync::Arc<dyn VehicleBackend> = std::sync::Arc::new(FakeBackend::new());
        assert_eq!(b.name(), "fake");
    }

    #[test]
    fn state_serialises_with_unit_suffixed_keys() {
        let s = FakeBackend::default_state();
        let v = serde_json::to_value(&s).unwrap();
        assert!(v.get("heartbeat_age_s").is_some());
        assert!(v.get("mode").is_some());
    }
}
