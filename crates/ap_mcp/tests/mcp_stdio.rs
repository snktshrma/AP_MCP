//! Talks to the server with a real MCP client over an in-memory pipe.

// Helper functions in an integration test are not seen as test code by clippy.
#![allow(clippy::unwrap_used)]

use std::sync::Arc;

use std::time::Duration;

use ap_mcp::param_docs::{DocSource, ParamDocs};
use ap_mcp::server::{ApMcpServer, instructions};
use ap_mcp::skills::builtin_registry;
use ap_mcp_core::{FakeBackend, Limits, Profile, Safety, SkillContext};
use rmcp::model::{CallToolRequestParams, CallToolResult};
use rmcp::service::{RoleClient, RunningService};
use rmcp::{ServiceError, ServiceExt};
use serde_json::{Value, json};

const PIPE_BYTES: usize = 64 * 1024;

async fn connect(backend: FakeBackend) -> RunningService<RoleClient, ()> {
    connect_with(backend, readonly()).await
}

fn readonly() -> Safety {
    Safety {
        profile: Profile::Readonly,
        ..Safety::default()
    }
}

/// Every tool, with every optional restriction switched on.
fn flight() -> Safety {
    Safety {
        profile: Profile::Flight,
        simulators_only: true,
        autonomous_modes_only: true,
        protect_parameters: true,
        limits: Limits {
            max_altitude_m: Some(30.0),
            max_distance_m: Some(200.0),
            max_speed_m_s: Some(10.0),
        },
    }
}

async fn connect_with(backend: FakeBackend, safety: Safety) -> RunningService<RoleClient, ()> {
    let (server_end, client_end) = tokio::io::duplex(PIPE_BYTES);
    let ctx = SkillContext {
        backend: Arc::new(backend),
        safety,
        motion_wait: Duration::ZERO,
    };
    let docs = Arc::new(ParamDocs::new(DocSource::Off));
    let server = ApMcpServer::new(builtin_registry(docs).unwrap(), ctx);
    tokio::spawn(async move {
        let running = server.serve(server_end).await.unwrap();
        let _ = running.waiting().await;
    });
    ().serve(client_end).await.unwrap()
}

async fn call(
    client: &RunningService<RoleClient, ()>,
    tool: &'static str,
    args: Value,
) -> Result<CallToolResult, ServiceError> {
    let Value::Object(args) = args else {
        panic!("arguments must be an object")
    };
    client
        .call_tool(CallToolRequestParams::new(tool).with_arguments(args))
        .await
}

fn text(result: &CallToolResult) -> String {
    result
        .content
        .iter()
        .filter_map(|c| c.as_text())
        .map(|t| t.text.clone())
        .collect()
}

#[tokio::test]
async fn the_read_only_profile_lists_only_tools_that_cannot_change_a_vehicle() {
    let client = connect(FakeBackend::new()).await;
    let tools = client.list_all_tools().await.unwrap();
    assert_eq!(tools.len(), 13);
    for tool in &tools {
        let annotations = tool.annotations.as_ref().unwrap();
        assert_ne!(annotations.destructive_hint, Some(true), "{}", tool.name);
        assert_eq!(tool.input_schema["type"], "object", "{}", tool.name);
        assert!(tool.description.is_some(), "{}", tool.name);
    }
    let read_only = |name: &str| {
        let tool = tools.iter().find(|t| t.name == name).unwrap();
        tool.annotations.as_ref().unwrap().read_only_hint
    };
    assert_eq!(read_only("get_vehicle_state"), Some(true));
    // Opening a connection is not a read, but it does not touch a vehicle either.
    assert_eq!(read_only("connect"), Some(false));
}

#[tokio::test]
async fn the_flight_profile_marks_the_tools_a_host_should_ask_about() {
    let client = connect_with(FakeBackend::new(), flight()).await;
    let tools = client.list_all_tools().await.unwrap();
    assert_eq!(tools.len(), 33);
    let destructive = |name: &str| {
        let tool = tools.iter().find(|t| t.name == name).unwrap();
        tool.annotations.as_ref().unwrap().destructive_hint
    };
    assert_eq!(destructive("arm_and_takeoff"), Some(true));
    assert_eq!(destructive("set_parameter"), Some(true));
    // Stopping and landing must never be held up by a confirmation.
    assert_eq!(destructive("hold"), Some(false));
    assert_eq!(destructive("land"), Some(false));
}

#[tokio::test]
async fn a_client_flies_a_simulated_vehicle_in_the_flight_profile() {
    let backend = FakeBackend::new();
    let client = connect_with(backend.clone(), flight()).await;
    let result = call(&client, "arm_and_takeoff", json!({"altitude_m": 5}))
        .await
        .unwrap();
    assert_ne!(result.is_error, Some(true), "{}", text(&result));
    assert!(text(&result).starts_with("Took off to 5 m"));
    assert_eq!(result.structured_content.unwrap()["state"]["armed"], true);

    let refused = call(&client, "arm_and_takeoff", json!({"altitude_m": 500}))
        .await
        .unwrap();
    assert_eq!(refused.is_error, Some(true));
    assert!(text(&refused).contains("altitude limit"));
}

#[tokio::test]
async fn a_flying_tool_called_in_the_read_only_profile_is_refused_not_run() {
    let backend = FakeBackend::new();
    let client = connect(backend.clone()).await;
    let result = call(&client, "arm", json!({})).await.unwrap();
    assert_eq!(result.is_error, Some(true));
    assert!(
        text(&result).contains("Readonly profile"),
        "{}",
        text(&result)
    );
    assert!(backend.actions().is_empty());
}

#[tokio::test]
async fn the_server_introduces_itself_and_its_restrictions() {
    let client = connect(FakeBackend::new()).await;
    let info = client.peer_info().unwrap();
    assert_eq!(info.server_info.as_ref().unwrap().name, "ap_mcp");
    let told = info.instructions.clone().unwrap();
    assert_eq!(told, instructions(&readonly()));
    assert!(told.contains("read-only"));

    let client = connect_with(FakeBackend::new(), flight()).await;
    let told = client.peer_info().unwrap().instructions.clone().unwrap();
    assert!(told.contains("above 30 m"));
    assert!(told.contains("only work on a simulator"));
    assert!(told.contains("pilot-flown modes cannot be selected"));

    let client = connect_with(FakeBackend::new(), Safety::default()).await;
    let told = client.peer_info().unwrap().instructions.clone().unwrap();
    assert!(told.contains("arm, fly and configure vehicles, real or simulated"));
    assert!(told.contains("applies no limits of its own"));
}

#[tokio::test]
async fn direct_commands_are_offered_as_prompts_that_name_one_tool() {
    let client = connect_with(FakeBackend::new(), Safety::default()).await;
    let prompts = client.list_all_prompts().await.unwrap();
    let names: Vec<&str> = prompts.iter().map(|p| p.name.as_str()).collect();
    assert_eq!(
        names,
        vec!["rtl", "land", "hold", "disarm", "force_disarm", "force_arm"]
    );

    let mut request = rmcp::model::GetPromptRequestParams::new("rtl");
    request.arguments = json!({"system_id": "3"}).as_object().cloned();
    let prompt = client.get_prompt(request).await.unwrap();
    let said = format!("{:?}", prompt.messages);
    assert!(said.contains("return_to_launch"), "{said}");
    assert!(said.contains("system_id 3"), "{said}");

    let unknown = rmcp::model::GetPromptRequestParams::new("fly_to_the_moon");
    assert!(client.get_prompt(unknown).await.is_err());

    // A server that cannot change the vehicle offers none of them.
    let client = connect(FakeBackend::new()).await;
    assert!(client.list_all_prompts().await.unwrap().is_empty());
}

#[tokio::test]
async fn a_client_reads_vehicle_state() {
    let client = connect(FakeBackend::new()).await;
    let result = call(&client, "get_vehicle_state", json!({})).await.unwrap();
    assert_ne!(result.is_error, Some(true));
    assert!(text(&result).contains("STABILIZE"));
    assert_eq!(result.structured_content.unwrap()["armed"], false);
}

#[tokio::test]
async fn every_successful_tool_returns_a_summary_and_a_structured_object() {
    let backend = FakeBackend::new()
        .with_param("BATT_CAPACITY", 3300.0)
        .with_status(4, "PreArm: Compass not calibrated");
    let client = connect(backend).await;
    for (tool, args) in [
        ("get_vehicle_state", json!({})),
        ("get_status_messages", json!({})),
        ("get_parameter", json!({"name": "BATT_CAPACITY"})),
    ] {
        let result = call(&client, tool, args).await.unwrap();
        // MCP only carries structured content that is a JSON object.
        assert!(
            result
                .structured_content
                .as_ref()
                .is_some_and(Value::is_object),
            "{tool}"
        );
        // Hosts that pass only text to the model must still get all the data.
        let blocks: Vec<_> = result.content.iter().filter_map(|c| c.as_text()).collect();
        assert_eq!(blocks.len(), 2, "{tool}");
        assert!(
            !blocks[0].text.starts_with(['{', '[']),
            "{tool}: {}",
            blocks[0].text
        );
        let as_text: Value = serde_json::from_str(&blocks[1].text).unwrap();
        assert_eq!(Some(&as_text), result.structured_content.as_ref(), "{tool}");
        // Hosts that pass only the structured data must still get the summary.
        assert_eq!(as_text["summary"], blocks[0].text, "{tool}");
    }
    let status = call(&client, "get_status_messages", json!({}))
        .await
        .unwrap();
    assert!(text(&status).contains("PreArm"));
    assert_eq!(
        status.structured_content.unwrap()["messages"][0]["severity"],
        4
    );
}

#[tokio::test]
async fn a_missing_vehicle_is_a_readable_tool_error_not_a_crash() {
    let client = connect(FakeBackend::disconnected("udpin:0.0.0.0:14550")).await;
    assert_eq!(client.list_all_tools().await.unwrap().len(), 13);
    let result = call(&client, "get_vehicle_state", json!({})).await.unwrap();
    assert_eq!(result.is_error, Some(true));
    assert!(text(&result).contains("udpin:0.0.0.0:14550"));
}

#[tokio::test]
async fn bad_arguments_are_a_readable_tool_error() {
    let client = connect(FakeBackend::new()).await;
    let result = call(&client, "get_parameter", json!({"name": 5}))
        .await
        .unwrap();
    assert_eq!(result.is_error, Some(true));
    assert!(text(&result).contains("get_parameter"));
}

#[tokio::test]
async fn an_unknown_tool_is_a_protocol_error() {
    let client = connect(FakeBackend::new()).await;
    assert!(call(&client, "self_destruct", json!({})).await.is_err());
}
