//! The skills this server offers as MCP tools.

/// Declares a skill that holds no data, with `NAME` as its tool name.
macro_rules! unit_skill {
    ($(#[$doc:meta])* $skill:ident = $name:literal) => {
        $(#[$doc])*
        pub struct $skill;

        impl $skill {
            const NAME: &'static str = $name;
        }
    };
}

mod common;
mod flight;
mod info;
mod links;
mod mission;
mod monitor;
mod params;

use std::sync::Arc;

use ap_mcp_core::{RegistryError, SkillRegistry};

pub use flight::{
    Arm, ArmAndTakeoff, Disarm, ForceArm, ForceDisarm, Goto, Hold, Land, MoveRelative,
    MoveVelocity, ReturnToLaunch, SetMode, SetSpeed, SetYaw, StartMission, Takeoff,
};
pub use info::{GetParameter, GetStatusMessages, GetVehicleState};
pub use links::{Connect, Disconnect, ListLinks, ListSerialPorts, ListVehicles};
pub use mission::{ClearMission, GetMission, SetCurrentMissionItem, SetMission};
pub use monitor::{GetHealthSummary, WaitUntil};
pub use params::{ListParameters, SearchParameters, SetParameter};

use crate::param_docs::ParamDocs;

/// A registry holding every skill built into the server.
pub fn builtin_registry(docs: Arc<ParamDocs>) -> Result<SkillRegistry, RegistryError> {
    let mut registry = SkillRegistry::new();
    registry.register(GetVehicleState)?;
    registry.register(GetStatusMessages)?;
    registry.register(GetHealthSummary)?;
    registry.register(WaitUntil)?;
    registry.register(GetParameter {
        docs: Arc::clone(&docs),
    })?;
    registry.register(ListParameters)?;
    registry.register(SearchParameters {
        docs: Arc::clone(&docs),
    })?;
    registry.register(SetParameter { docs })?;

    registry.register(ListVehicles)?;
    registry.register(ListLinks)?;
    registry.register(ListSerialPorts)?;
    registry.register(Connect)?;
    registry.register(Disconnect)?;

    registry.register(Arm)?;
    registry.register(Disarm)?;
    registry.register(ForceArm)?;
    registry.register(ForceDisarm)?;
    registry.register(Takeoff)?;
    registry.register(ArmAndTakeoff)?;
    registry.register(SetMode)?;
    registry.register(Goto)?;
    registry.register(MoveRelative)?;
    registry.register(MoveVelocity)?;
    registry.register(SetYaw)?;
    registry.register(SetSpeed)?;
    registry.register(Land)?;
    registry.register(ReturnToLaunch)?;
    registry.register(Hold)?;

    registry.register(GetMission)?;
    registry.register(SetMission)?;
    registry.register(ClearMission)?;
    registry.register(SetCurrentMissionItem)?;
    registry.register(StartMission)?;
    Ok(registry)
}

#[cfg(test)]
mod tests {
    use ap_mcp_core::{Capability, Profile, SafetyClass};

    use super::*;
    use crate::param_docs::DocSource;

    const ALL: &[Capability] = &[
        Capability::VehicleState,
        Capability::StatusMessages,
        Capability::ParamRead,
        Capability::ParamWrite,
        Capability::Links,
        Capability::Command,
        Capability::Mission,
    ];

    fn registry() -> SkillRegistry {
        builtin_registry(Arc::new(ParamDocs::new(DocSource::Off))).unwrap()
    }

    #[test]
    fn the_read_only_profile_offers_only_tools_that_cannot_change_a_vehicle() {
        let registry = registry();
        let tools = registry.tools(Profile::Readonly, ALL);
        let names: Vec<_> = tools.iter().map(|t| t.info.name).collect();
        assert_eq!(
            names,
            vec![
                "connect",
                "disconnect",
                "get_health_summary",
                "get_mission",
                "get_parameter",
                "get_status_messages",
                "get_vehicle_state",
                "list_links",
                "list_parameters",
                "list_serial_ports",
                "list_vehicles",
                "search_parameters",
                "wait_until",
            ]
        );
        assert!(tools.iter().all(|t| !t.info.class.changes_vehicle()));
    }

    #[test]
    fn the_flight_profile_adds_the_tools_that_fly_and_configure() {
        let registry = registry();
        let tools = registry.tools(Profile::Flight, ALL);
        assert_eq!(tools.len(), 33);
        let of_class = |class: SafetyClass| -> Vec<&str> {
            tools
                .iter()
                .filter(|t| t.info.class == class)
                .map(|t| t.info.name)
                .collect()
        };
        assert_eq!(
            of_class(SafetyClass::Deescalate),
            vec!["hold", "land", "return_to_launch"]
        );
        assert_eq!(
            of_class(SafetyClass::Configure),
            vec!["clear_mission", "set_mission", "set_parameter"]
        );
    }

    #[test]
    fn no_description_has_lost_a_line_break() {
        for tool in registry().tools(Profile::Flight, ALL) {
            let description = tool.info.description;
            assert!(
                !description.contains("  "),
                "{}: {description}",
                tool.info.name
            );
        }
    }

    #[test]
    fn every_vehicle_tool_takes_a_system_id_and_describes_its_arguments() {
        let registry = registry();
        for tool in registry.tools(Profile::Flight, ALL) {
            let empty = serde_json::Value::Null;
            let properties = tool.input_schema.get("properties").unwrap_or(&empty);
            if tool.info.capability != Capability::Links && tool.info.name != "list_vehicles" {
                assert!(
                    properties.get(ap_mcp_core::SYSTEM_ID_ARG).is_some(),
                    "{} has no system_id",
                    tool.info.name
                );
            }
            for (name, schema) in properties.as_object().into_iter().flatten() {
                assert!(
                    schema.get("description").is_some(),
                    "{}.{name} has no description",
                    tool.info.name
                );
            }
        }
    }
}
