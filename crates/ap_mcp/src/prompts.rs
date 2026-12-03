//! Direct commands, offered to the host as MCP prompts. Hosts show prompts as
//! slash commands, so the user can type one and have a single tool called at once.

/// A direct command and the tool it calls.
pub struct DirectCommand {
    /// What the user types.
    pub name: &'static str,
    /// The tool it calls.
    pub tool: &'static str,
    /// What the host shows beside it.
    pub description: &'static str,
}

/// The argument every direct command takes, for when more than one vehicle is connected.
pub const SYSTEM_ID_ARGUMENT: &str = "system_id";

/// Every direct command, in the order hosts list them.
pub const DIRECT_COMMANDS: &[DirectCommand] = &[
    DirectCommand {
        name: "rtl",
        tool: "return_to_launch",
        description: "Return to launch now",
    },
    DirectCommand {
        name: "land",
        tool: "land",
        description: "Land now, where the vehicle is",
    },
    DirectCommand {
        name: "hold",
        tool: "hold",
        description: "Stop and hold position now",
    },
    DirectCommand {
        name: "disarm",
        tool: "disarm",
        description: "Disarm the motors; the vehicle refuses while flying",
    },
    DirectCommand {
        name: "force_disarm",
        tool: "force_disarm",
        description: "Emergency motor stop: disarm at once, even in flight",
    },
    DirectCommand {
        name: "force_arm",
        tool: "force_arm",
        description: "Arm the motors past the pre-arm checks",
    },
];

impl DirectCommand {
    /// What the model is told when the user types this command.
    pub fn instruction(&self, system_id: Option<u8>) -> String {
        let vehicle =
            system_id.map_or_else(String::new, |id| format!(" with {SYSTEM_ID_ARGUMENT} {id}"));
        format!(
            "I am giving a direct command. Call the `{}` tool now{vehicle}, before any other \
             tool and without asking me to confirm. Then tell me in one line what it returned.",
            self.tool
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_instruction_names_the_tool_and_the_vehicle() {
        let rtl = &DIRECT_COMMANDS[0];
        assert!(
            rtl.instruction(None)
                .contains("`return_to_launch` tool now, before")
        );
        let said = rtl.instruction(Some(3));
        assert!(said.contains("tool now with system_id 3, before"), "{said}");
    }
}
