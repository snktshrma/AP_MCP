//! The MAVLink backend: a set of links and the vehicles heard on them.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::Instant;

use ap_mcp_core::{
    BackendError, Capability, LinkInfo, MissionItem, MoveTarget, Parameter, StatusMessage,
    VehicleBackend, VehicleSelector, VehicleState, VehicleSummary,
};
use async_trait::async_trait;
use tokio::sync::RwLock;

use crate::cache::StateCache;
use crate::link::LinkHandle;
use crate::options::MavlinkOptions;
use crate::params::validate_name;
use crate::target::Target;

const CAPABILITIES: &[Capability] = &[
    Capability::VehicleState,
    Capability::StatusMessages,
    Capability::ParamRead,
    Capability::ParamWrite,
    Capability::Links,
    Capability::Command,
    Capability::Mission,
];

/// Vehicles reached over one or more MAVLink connections.
pub struct MavlinkBackend {
    /// The behaviour every link is opened with; only the address differs.
    options: MavlinkOptions,
    links: RwLock<BTreeMap<u32, LinkHandle>>,
    next_link_id: AtomicU32,
}

impl MavlinkBackend {
    /// Starts the backend with one link and returns at once; the link is opened
    /// and retried in the background. Must be called inside a Tokio runtime.
    pub fn spawn(options: MavlinkOptions) -> Result<Self, BackendError> {
        options.validate().map_err(BackendError::Link)?;
        let first = LinkHandle::spawn(1, options.clone());
        Ok(Self {
            options,
            links: RwLock::new(BTreeMap::from([(1, first)])),
            next_link_id: AtomicU32::new(2),
        })
    }

    /// Why no vehicle can be used right now.
    async fn not_connected(&self) -> BackendError {
        let links = self.links.read().await;
        if links.is_empty() {
            return BackendError::NotConnected(
                "no connection is open; open one with the connect tool".to_owned(),
            );
        }
        let mut reasons = Vec::with_capacity(links.len());
        for handle in links.values() {
            reasons.push(handle.link.waiting_reason().await);
        }
        BackendError::NotConnected(reasons.join("; "))
    }

    /// Every vehicle on every link, with when it was last heard.
    async fn targets(&self) -> Vec<(Target, Instant)> {
        let links = self.links.read().await;
        let mut found = Vec::new();
        for handle in links.values() {
            let fleet = handle.link.fleet.read().await;
            for system in fleet.system_ids() {
                let Some(cache) = fleet.vehicle(system) else {
                    continue;
                };
                if let (Some((system, component)), Some(kind), Some(heard)) =
                    (cache.target(), cache.kind(), cache.last_heartbeat())
                {
                    let target = Target {
                        link: handle.link.clone(),
                        system,
                        component,
                        kind,
                    };
                    found.push((target, heard));
                }
            }
        }
        found
    }

    /// Reads what has been heard from the vehicle a request is for.
    async fn read_cache<T>(
        &self,
        vehicle: VehicleSelector,
        read: impl FnOnce(&StateCache) -> Result<T, BackendError>,
    ) -> Result<T, BackendError> {
        let target = self.resolve(vehicle).await?;
        let fleet = target.link.fleet.read().await;
        match fleet.vehicle(target.system) {
            Some(cache) => read(cache),
            None => Err(self.not_connected().await),
        }
    }

    /// Picks the vehicle for a request that changes it, refusing real hardware
    /// unless allowed. The check is made on the link the command will use.
    async fn resolve_for_change(&self, vehicle: VehicleSelector) -> Result<Target, BackendError> {
        let target = self.resolve(vehicle).await?;
        if self.options.simulators_only && !target.is_simulator().await? {
            return Err(BackendError::RealVehicle);
        }
        Ok(target)
    }

    /// Picks the vehicle a request is for. A system ID heard on two links always
    /// means the lowest-numbered link, so two vehicles sharing an ID are never mixed.
    async fn resolve(&self, vehicle: VehicleSelector) -> Result<Target, BackendError> {
        let targets = self.targets().await;
        if targets.is_empty() {
            return Err(self.not_connected().await);
        }
        let mut heard: Vec<u8> = targets.iter().map(|(target, _)| target.system).collect();
        heard.sort_unstable();
        heard.dedup();
        let listed = heard
            .iter()
            .map(u8::to_string)
            .collect::<Vec<_>>()
            .join(", ");

        let wanted = match (vehicle, heard.as_slice()) {
            (Some(id), _) => id,
            (None, [only]) => *only,
            (None, _) => {
                return Err(BackendError::NoSuchVehicle(format!(
                    "several vehicles are connected (system ids {listed}); say which one with \
                     system_id"
                )));
            }
        };
        // `targets` is in link order.
        targets
            .into_iter()
            .map(|(target, _)| target)
            .find(|target| target.system == wanted)
            .ok_or_else(|| {
                BackendError::NoSuchVehicle(format!(
                    "no vehicle with system id {wanted}; connected system ids: {listed}"
                ))
            })
    }
}

#[async_trait]
impl VehicleBackend for MavlinkBackend {
    fn name(&self) -> &'static str {
        "mavlink"
    }

    fn capabilities(&self) -> &[Capability] {
        CAPABILITIES
    }

    async fn links(&self) -> Vec<LinkInfo> {
        let links = self.links.read().await;
        let mut infos = Vec::with_capacity(links.len());
        for handle in links.values() {
            infos.push(handle.link.info().await);
        }
        infos
    }

    async fn connect(&self, address: &str) -> Result<LinkInfo, BackendError> {
        let options = self.options.at(address);
        options.validate().map_err(BackendError::Link)?;
        let mut links = self.links.write().await;
        if let Some(existing) = links
            .values()
            .find(|handle| handle.link.options.address == address)
        {
            return Err(BackendError::Link(format!(
                "{address} is already open as link {}",
                existing.link.id
            )));
        }
        let id = self.next_link_id.fetch_add(1, Ordering::Relaxed);
        let handle = LinkHandle::spawn(id, options);
        let info = handle.link.info().await;
        links.insert(id, handle);
        Ok(info)
    }

    async fn disconnect(&self, link_id: u32) -> Result<(), BackendError> {
        // Dropping the handle stops the link's tasks and closes the connection.
        match self.links.write().await.remove(&link_id) {
            Some(_closed) => Ok(()),
            None => Err(BackendError::Link(format!("no link with id {link_id}"))),
        }
    }

    async fn vehicles(&self) -> Vec<VehicleSummary> {
        let now = Instant::now();
        // A system ID heard on two links is listed once, on the link requests for it use.
        let mut listed: BTreeMap<u8, VehicleSummary> = BTreeMap::new();
        for (target, _) in self.targets().await {
            if listed.contains_key(&target.system) {
                continue;
            }
            let fleet = target.link.fleet.read().await;
            let Some(Ok(summary)) = fleet
                .vehicle(target.system)
                .map(|cache| cache.summary(target.link.id, now))
            else {
                continue;
            };
            listed.insert(target.system, summary);
        }
        listed.into_values().collect()
    }

    async fn state(&self, vehicle: VehicleSelector) -> Result<VehicleState, BackendError> {
        self.read_cache(vehicle, |cache| cache.state(Instant::now()))
            .await
    }

    async fn status_messages(
        &self,
        vehicle: VehicleSelector,
    ) -> Result<Vec<StatusMessage>, BackendError> {
        self.read_cache(vehicle, |cache| cache.status_messages(Instant::now()))
            .await
    }

    async fn is_simulator(&self, vehicle: VehicleSelector) -> Result<bool, BackendError> {
        self.resolve(vehicle).await?.is_simulator().await
    }

    async fn get_parameter(
        &self,
        vehicle: VehicleSelector,
        name: &str,
    ) -> Result<f32, BackendError> {
        // A bad name is reported as such even when no vehicle is there to ask.
        validate_name(name)?;
        self.resolve(vehicle).await?.get_parameter(name).await
    }

    async fn list_parameters(
        &self,
        vehicle: VehicleSelector,
    ) -> Result<Vec<Parameter>, BackendError> {
        self.resolve(vehicle).await?.list_parameters().await
    }

    async fn set_parameter(
        &self,
        vehicle: VehicleSelector,
        name: &str,
        value: f32,
    ) -> Result<f32, BackendError> {
        validate_name(name)?;
        self.resolve_for_change(vehicle)
            .await?
            .set_parameter(name, value)
            .await
    }

    async fn set_armed(&self, vehicle: VehicleSelector, armed: bool) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .set_armed(armed, false)
            .await
    }

    async fn force_armed(&self, vehicle: VehicleSelector, armed: bool) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .set_armed(armed, true)
            .await
    }

    async fn start_mission(&self, vehicle: VehicleSelector) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .start_mission()
            .await
    }

    async fn set_mode(&self, vehicle: VehicleSelector, mode: &str) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle).await?.set_mode(mode).await
    }

    async fn takeoff(&self, vehicle: VehicleSelector, altitude_m: f32) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .takeoff(altitude_m)
            .await
    }

    async fn move_to(
        &self,
        vehicle: VehicleSelector,
        target: MoveTarget,
    ) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .move_to(target)
            .await
    }

    async fn set_velocity(
        &self,
        vehicle: VehicleSelector,
        forward_m_s: f32,
        right_m_s: f32,
        down_m_s: f32,
    ) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .set_velocity(forward_m_s, right_m_s, down_m_s)
            .await
    }

    async fn set_yaw(
        &self,
        vehicle: VehicleSelector,
        yaw_deg: f32,
        relative: bool,
    ) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .set_yaw(yaw_deg, relative)
            .await
    }

    async fn set_speed(
        &self,
        vehicle: VehicleSelector,
        speed_m_s: f32,
    ) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .set_speed(speed_m_s)
            .await
    }

    async fn mission(&self, vehicle: VehicleSelector) -> Result<Vec<MissionItem>, BackendError> {
        self.resolve(vehicle).await?.mission().await
    }

    async fn set_mission(
        &self,
        vehicle: VehicleSelector,
        items: &[MissionItem],
    ) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .set_mission(items)
            .await
    }

    async fn clear_mission(&self, vehicle: VehicleSelector) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .clear_mission()
            .await
    }

    async fn set_current_mission_item(
        &self,
        vehicle: VehicleSelector,
        seq: u16,
    ) -> Result<(), BackendError> {
        self.resolve_for_change(vehicle)
            .await?
            .set_current_mission_item(seq)
            .await
    }
}
