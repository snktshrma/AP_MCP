//! The MCP side of the server: turns skills into tools and tool calls into skill calls.

use std::sync::Arc;

use ap_mcp_core::{
    Profile, Safety, SafetyClass, SkillContext, SkillError, SkillOutput, SkillRegistry,
    ToolDescriptor,
};
use rmcp::model::{
    CallToolRequestParams, CallToolResponse, CallToolResult, ContentBlock, GetPromptRequestParams,
    GetPromptResponse, GetPromptResult, Implementation, ListPromptsResult, ListToolsResult,
    PaginatedRequestParams, Prompt, PromptArgument, PromptMessage, Role, ServerCapabilities,
    ServerConfig, Tool, ToolAnnotations,
};
use rmcp::service::{RequestContext, RoleServer};
use rmcp::{ErrorData as McpError, ServerHandler};
use serde_json::Value;

use crate::prompts::{DIRECT_COMMANDS, DirectCommand, SYSTEM_ID_ARGUMENT};

const SERVER_NAME: &str = "ap_mcp";
/// The field of a result's structured data that repeats its summary.
const SUMMARY_FIELD: &str = "summary";

const COMMON_INSTRUCTIONS: &str = "ap_mcp connects to ArduPilot vehicles over MAVLink. Call \
    get_vehicle_state before describing a vehicle; do not guess. If link_ok is false, tell the \
    user the data is stale. When more than one vehicle is connected, call list_vehicles and \
    pass system_id to every tool. Altitudes are in metres; alt_rel_m is height above home. \
    Parameter names differ between ArduPilot versions: find one with search_parameters, which \
    searches the documentation for the vehicle's own firmware, before guessing a name.";

/// What the host model is told about this server when it connects.
pub fn instructions(safety: &Safety) -> String {
    let role = match safety.profile {
        Profile::Readonly => "This server is running in the read-only profile: it can report \
            vehicle state, health, status messages, parameters and missions, and cannot arm, move or \
            configure a vehicle."
            .to_owned(),
        Profile::Flight => format!(
            "This server can arm, fly and configure vehicles, real or simulated. Every tool \
             that does so returns the state measured afterwards: report that, not what was \
             asked for. {} Call get_health_summary before arming, and wait_until to wait \
             for a change such as a landing. If the user says stop, call hold. Never call \
             force_arm or force_disarm unless the user asks for it by name.",
            restrictions(safety)
        ),
    };
    format!("{COMMON_INSTRUCTIONS} {role}")
}

/// The restrictions the server was started with, as the host model is told them.
fn restrictions(safety: &Safety) -> String {
    let limits = &safety.limits;
    let mut active = Vec::new();
    if safety.simulators_only {
        active.push("tools that change a vehicle only work on a simulator".to_owned());
    }
    if let Some(max) = limits.max_altitude_m {
        active.push(format!("heights above {max} m are refused"));
    }
    if let Some(max) = limits.max_distance_m {
        active.push(format!(
            "positions more than {max} m from the start point are refused"
        ));
    }
    if let Some(max) = limits.max_speed_m_s {
        active.push(format!("speeds above {max} m/s are refused"));
    }
    if safety.autonomous_modes_only {
        active.push("pilot-flown modes cannot be selected".to_owned());
    }
    if safety.protect_parameters {
        active.push(
            "fence, failsafe, arming-check, avoidance and system-ID parameters cannot be changed"
                .to_owned(),
        );
    }
    if active.is_empty() {
        return "The server applies no limits of its own.".to_owned();
    }
    format!(
        "The server was started with these restrictions: {}. Do not retry a refused request \
         with different numbers unless the user asks.",
        active.join("; ")
    )
}

/// The MCP server: a skill registry and what its skills run with.
#[derive(Clone)]
pub struct ApMcpServer {
    registry: Arc<SkillRegistry>,
    ctx: SkillContext,
}

impl ApMcpServer {
    /// A server offering `registry`'s skills, run with `ctx`.
    pub fn new(registry: SkillRegistry, ctx: SkillContext) -> Self {
        Self {
            registry: Arc::new(registry),
            ctx,
        }
    }
}

fn to_tool(descriptor: &ToolDescriptor) -> Tool {
    let info = &descriptor.info;
    // Hosts use these to decide which calls to ask the user about.
    let annotations = match info.class {
        SafetyClass::Read => ToolAnnotations::new().read_only(true),
        SafetyClass::Connect | SafetyClass::Deescalate => {
            ToolAnnotations::new().read_only(false).destructive(false)
        }
        SafetyClass::Actuate | SafetyClass::Configure => {
            ToolAnnotations::new().read_only(false).destructive(true)
        }
    };
    Tool::new(info.name, info.description, descriptor.input_schema.clone()).annotate(annotations)
}

fn success_result(output: SkillOutput) -> CallToolResult {
    // MCP only carries structured content that is a JSON object.
    let mut data = match output.data {
        Value::Object(data) => data,
        other => serde_json::Map::from_iter([("result".to_owned(), other)]),
    };
    // Some hosts show the model only the text and others only the data, so
    // each carries both the summary and the data.
    data.entry(SUMMARY_FIELD)
        .or_insert_with(|| Value::String(output.summary.clone()));
    let data = Value::Object(data);
    let content = vec![
        ContentBlock::text(output.summary),
        ContentBlock::text(data.to_string()),
    ];
    let mut result = CallToolResult::success(content);
    result.structured_content = Some(data);
    result
}

impl ApMcpServer {
    /// The direct commands whose tool this server offers.
    fn direct_commands(&self) -> impl Iterator<Item = &'static DirectCommand> {
        let offered = self
            .registry
            .tools(self.ctx.safety.profile, self.ctx.backend.capabilities());
        DIRECT_COMMANDS
            .iter()
            .filter(move |command| offered.iter().any(|tool| tool.info.name == command.tool))
    }
}

impl ServerHandler for ApMcpServer {
    fn get_info(&self) -> ServerConfig {
        let capabilities = ServerCapabilities::builder()
            .enable_prompts()
            .enable_tools()
            .build();
        ServerConfig::new(capabilities)
            .with_server_info(Implementation::new(SERVER_NAME, env!("CARGO_PKG_VERSION")))
            .with_instructions(instructions(&self.ctx.safety))
    }

    async fn list_tools(
        &self,
        _request: Option<PaginatedRequestParams>,
        _context: RequestContext<RoleServer>,
    ) -> Result<ListToolsResult, McpError> {
        let tools = self
            .registry
            .tools(self.ctx.safety.profile, self.ctx.backend.capabilities())
            .into_iter()
            .map(to_tool)
            .collect();
        Ok(ListToolsResult::with_all_items(tools))
    }

    async fn list_prompts(
        &self,
        _request: Option<PaginatedRequestParams>,
        _context: RequestContext<RoleServer>,
    ) -> Result<ListPromptsResult, McpError> {
        let vehicle = PromptArgument::new(SYSTEM_ID_ARGUMENT)
            .with_description("MAVLink system ID, when more than one vehicle is connected")
            .with_required(false);
        let prompts = self
            .direct_commands()
            .map(|command| {
                let arguments = Some(vec![vehicle.clone()]);
                Prompt::new(command.name, Some(command.description), arguments)
            })
            .collect();
        Ok(ListPromptsResult::with_all_items(prompts))
    }

    async fn get_prompt(
        &self,
        request: GetPromptRequestParams,
        _context: RequestContext<RoleServer>,
    ) -> Result<GetPromptResponse, McpError> {
        let invalid = |reason: String| McpError::invalid_params(reason, None);
        let command = self
            .direct_commands()
            .find(|command| command.name == request.name)
            .ok_or_else(|| invalid(format!("there is no direct command '{}'", request.name)))?;
        // Hosts pass prompt arguments as text.
        let given = request
            .arguments
            .as_ref()
            .and_then(|arguments| arguments.get(SYSTEM_ID_ARGUMENT))
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|text| !text.is_empty());
        let system_id = match given {
            Some(text) => Some(text.parse::<u8>().map_err(|_| {
                invalid(format!(
                    "{SYSTEM_ID_ARGUMENT} must be a number from 0 to 255, got '{text}'"
                ))
            })?),
            None => None,
        };
        let message = PromptMessage::new_text(Role::User, command.instruction(system_id));
        let result = GetPromptResult::new(vec![message]).with_description(command.description);
        Ok(GetPromptResponse::Complete(result))
    }

    async fn call_tool(
        &self,
        request: CallToolRequestParams,
        _context: RequestContext<RoleServer>,
    ) -> Result<CallToolResponse, McpError> {
        let args = request.arguments.map_or(Value::Null, Value::Object);
        let result = match self.registry.call(&request.name, &self.ctx, args).await {
            Ok(output) => success_result(output),
            Err(error @ SkillError::Unknown(_)) => {
                return Err(McpError::invalid_params(error.to_string(), None));
            }
            // The model can read these and react, so they are results, not protocol failures.
            Err(error) => {
                tracing::debug!("tool {} failed: {error}", request.name);
                CallToolResult::error(vec![ContentBlock::text(error.to_string())])
            }
        };
        Ok(CallToolResponse::Complete(result))
    }
}
