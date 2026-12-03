//! Skills that manage connections and say which vehicles are on them.

use ap_mcp_core::{
    Capability, SafetyClass, Skill, SkillContext, SkillError, SkillInfo, SkillOutput,
};
use ap_mcp_mavlink::validate_address;
use async_trait::async_trait;
use schemars::JsonSchema;
use serde::Deserialize;
use serde_json::json;

use super::common::{invalid_args, to_data};

/// Arguments for the skills that take none.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NoArgs {}

unit_skill! {
    /// Lists every vehicle heard on any connection.
    ListVehicles = "list_vehicles"
}

#[async_trait]
impl Skill for ListVehicles {
    type Args = NoArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "List every vehicle the server can hear, under `vehicles`: its \
                system_id (pass this to other tools when more than one vehicle is connected), \
                the link it is on, its kind, mode, armed flag and whether its link is ok.",
            class: SafetyClass::Read,
            capability: Capability::VehicleState,
        }
    }

    async fn run(&self, ctx: &SkillContext, _args: NoArgs) -> Result<SkillOutput, SkillError> {
        let vehicles = ctx.backend.vehicles().await;
        let summary = match vehicles.as_slice() {
            [] => "No vehicle has been heard yet; see list_links for why".to_owned(),
            vehicles => vehicles
                .iter()
                .map(|v| {
                    let armed = if v.armed { "armed" } else { "disarmed" };
                    format!("system {}: {:?}, {}, {armed}", v.system_id, v.kind, v.mode)
                })
                .collect::<Vec<_>>()
                .join("; "),
        };
        Ok(SkillOutput {
            summary,
            data: json!({ "vehicles": to_data(Self::NAME, &vehicles)? }),
        })
    }
}

unit_skill! {
    /// Lists the connections the server has open or is trying to open.
    ListLinks = "list_links"
}

#[async_trait]
impl Skill for ListLinks {
    type Args = NoArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "List the MAVLink connections, under `links`: id, address, whether \
                it is open, the error if it could not be opened, and the system ids of the \
                vehicles heard on it.",
            class: SafetyClass::Read,
            capability: Capability::Links,
        }
    }

    async fn run(&self, ctx: &SkillContext, _args: NoArgs) -> Result<SkillOutput, SkillError> {
        let links = ctx.backend.links().await;
        let summary = match links.as_slice() {
            [] => "No connection is open; open one with connect".to_owned(),
            links => links
                .iter()
                .map(|link| {
                    let status = match (&link.error, link.vehicles.len()) {
                        (Some(error), _) => format!("could not open ({error})"),
                        (None, 0) => "no vehicle heard yet".to_owned(),
                        (None, n) => format!("{n} vehicle(s)"),
                    };
                    format!("link {} {}: {status}", link.id, link.address)
                })
                .collect::<Vec<_>>()
                .join("; "),
        };
        Ok(SkillOutput {
            summary,
            data: json!({ "links": to_data(Self::NAME, &links)? }),
        })
    }
}

unit_skill! {
    /// Lists the serial ports on this computer.
    ListSerialPorts = "list_serial_ports"
}

#[async_trait]
impl Skill for ListSerialPorts {
    type Args = NoArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "List the serial ports on the computer running the server, under \
                `ports`, to find the one a flight controller or telemetry radio is plugged \
                into. Connect to one with connect, using serial:<port>:<baud>.",
            class: SafetyClass::Read,
            capability: Capability::Links,
        }
    }

    async fn run(&self, _ctx: &SkillContext, _args: NoArgs) -> Result<SkillOutput, SkillError> {
        let ports = serialport::available_ports()
            .map_err(|e| invalid_args(Self::NAME, format!("could not list serial ports: {e}")))?;
        let ports: Vec<_> = ports
            .into_iter()
            .map(|port| {
                let description = match port.port_type {
                    serialport::SerialPortType::UsbPort(usb) => {
                        let product = usb.product.unwrap_or_else(|| "USB device".to_owned());
                        match usb.manufacturer {
                            Some(maker) => format!("{product} ({maker})"),
                            None => product,
                        }
                    }
                    serialport::SerialPortType::BluetoothPort => "Bluetooth".to_owned(),
                    serialport::SerialPortType::PciPort => "built-in".to_owned(),
                    serialport::SerialPortType::Unknown => "unknown".to_owned(),
                };
                json!({ "port": port.port_name, "description": description })
            })
            .collect();
        Ok(SkillOutput {
            summary: format!("{} serial port(s) found", ports.len()),
            data: json!({ "ports": ports }),
        })
    }
}

unit_skill! {
    /// Opens another connection.
    Connect = "connect"
}

/// Arguments for [`Connect`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConnectArgs {
    /// MAVLink connection string: udpin:<ip>:<port>, udpout:<ip>:<port>,
    /// tcpout:<ip>:<port>, tcpin:<ip>:<port> or serial:<device>:<baud>, for
    /// example udpin:0.0.0.0:14550, tcpout:127.0.0.1:5760 or serial:/dev/ttyACM0:115200.
    pub address: String,
}

#[async_trait]
impl Skill for Connect {
    type Args = ConnectArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Open another MAVLink connection. It returns at once with the new \
                link's id; the vehicle appears in list_vehicles a second or two later, once \
                its heartbeat is heard. If nothing appears, list_links says why.",
            class: SafetyClass::Connect,
            capability: Capability::Links,
        }
    }

    async fn run(&self, ctx: &SkillContext, args: ConnectArgs) -> Result<SkillOutput, SkillError> {
        let address = args.address.trim();
        validate_address(address).map_err(|reason| invalid_args(Self::NAME, reason))?;
        let link = ctx.backend.connect(address).await?;
        Ok(SkillOutput {
            summary: format!(
                "Opening {address} as link {}; check list_vehicles in a moment",
                link.id
            ),
            data: json!({ "link": to_data(Self::NAME, &link)? }),
        })
    }
}

unit_skill! {
    /// Closes a connection.
    Disconnect = "disconnect"
}

/// Arguments for [`Disconnect`].
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DisconnectArgs {
    /// The link's id, from list_links or connect.
    pub link_id: u32,
}

#[async_trait]
impl Skill for Disconnect {
    type Args = DisconnectArgs;

    fn info(&self) -> SkillInfo {
        SkillInfo {
            name: Self::NAME,
            description: "Close a MAVLink connection by its link id. The vehicles on it \
                stop being reachable through this server; nothing is sent to them.",
            class: SafetyClass::Connect,
            capability: Capability::Links,
        }
    }

    async fn run(
        &self,
        ctx: &SkillContext,
        args: DisconnectArgs,
    ) -> Result<SkillOutput, SkillError> {
        ctx.backend.disconnect(args.link_id).await?;
        Ok(SkillOutput {
            summary: format!("Closed link {}", args.link_id),
            data: json!({ "link_id": args.link_id }),
        })
    }
}

#[cfg(test)]
mod tests {
    use ap_mcp_core::{FakeBackend, SkillError};
    use serde_json::json;

    use crate::skills::common::testing::read_only;

    #[tokio::test]
    async fn vehicles_and_links_are_listed() {
        let b = FakeBackend::new();
        let vehicles = read_only(&b, "list_vehicles", json!({})).await;
        let vehicles = vehicles.unwrap();
        assert_eq!(vehicles.data["vehicles"][0]["system_id"], 1);
        assert!(
            vehicles
                .summary
                .contains("system 1: Copter, STABILIZE, disarmed")
        );
        let links = read_only(&b, "list_links", json!({})).await;
        assert_eq!(links.unwrap().data["links"][0]["vehicles"], json!([1]));
    }

    #[tokio::test]
    async fn no_vehicle_yet_points_at_the_links() {
        let b = FakeBackend::disconnected("udpin:0.0.0.0:14550");
        let out = read_only(&b, "list_vehicles", json!({})).await;
        assert!(out.unwrap().summary.contains("list_links"));
    }

    #[tokio::test]
    async fn connecting_works_in_the_read_only_profile_and_checks_the_address() {
        let b = FakeBackend::new();
        let args = json!({"address": "tcpout:127.0.0.1:5760"});
        let out = read_only(&b, "connect", args).await.unwrap();
        assert_eq!(out.data["link"]["id"], 2);
        assert_eq!(b.actions(), vec!["connect tcpout:127.0.0.1:5760"]);

        let bad = read_only(&b, "connect", json!({"address": "COM5"})).await;
        assert!(matches!(bad, Err(SkillError::InvalidArgs { .. })));
    }

    #[tokio::test]
    async fn disconnecting_an_unknown_link_is_an_error() {
        let b = FakeBackend::new();
        let gone = read_only(&b, "disconnect", json!({"link_id": 1})).await;
        assert!(gone.is_ok());
        let again = read_only(&b, "disconnect", json!({"link_id": 1})).await;
        assert!(again.unwrap_err().to_string().contains("no link with id 1"));
    }

    #[tokio::test]
    async fn serial_ports_can_be_listed() {
        let b = FakeBackend::new();
        let out = read_only(&b, "list_serial_ports", json!({})).await;
        assert!(out.unwrap().data["ports"].is_array());
    }
}
