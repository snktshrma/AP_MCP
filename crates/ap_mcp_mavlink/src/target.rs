//! One vehicle on one link, the thing every request is aimed at.

use std::sync::Arc;

use ap_mcp_core::VehicleKind;
use mavlink::MavHeader;

use crate::link::{Link, is_from};

/// A vehicle and the link it is reached on.
#[derive(Clone)]
pub(crate) struct Target {
    pub(crate) link: Arc<Link>,
    pub(crate) system: u8,
    pub(crate) component: u8,
    pub(crate) kind: VehicleKind,
}

impl Target {
    /// Whether a received message came from this vehicle's autopilot.
    pub(crate) fn sent(&self, header: &MavHeader) -> bool {
        is_from(header, self.system, self.component)
    }
}
