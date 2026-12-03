//! Runs the server against ArduCopter SITL, one simulated vehicle per test.
//! Ignored unless `AP_MCP_SITL_BIN` is set and `--ignored` is passed; see `tests/run_sitl_tests.sh`.

// Helper functions in an integration test are not seen as test code by clippy.
#![allow(clippy::unwrap_used)]

use std::fs::{self, File};
use std::future::Future;

use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::Duration;

use ap_mcp::param_docs::{DocSource, ParamDocs};
use ap_mcp::server::ApMcpServer;
use ap_mcp::skills::builtin_registry;
use ap_mcp_core::{Limits, Profile, Safety, SkillContext};
use ap_mcp_mavlink::{MavlinkBackend, MavlinkOptions, Role, ap};
use mavlink::{AsyncMavConnection, MavHeader};
use rmcp::ServiceExt;
use rmcp::model::{CallToolRequestParams, CallToolResult};
use rmcp::service::{RoleClient, RunningService};
use serde_json::{Value, json};

const SITL_BIN_VAR: &str = "AP_MCP_SITL_BIN";
const PIPE_BYTES: usize = 64 * 1024;
/// ArduPilot's usual simulated home, at Canberra Model Aircraft Club.
const HOME: &str = "-35.363262,149.165237,584,90";
const HOME_LAT_DEG: f64 = -35.363262;
const HOME_LON_DEG: f64 = 149.165237;
/// A value no default parameter file uses, so a read proves it came from the vehicle.
const TEST_BATT_CAPACITY: f64 = 4321.0;
const ALT_HOLD: f32 = 2.0;
/// Simulation speeds: flights are run faster than real time to keep the tests short.
const REAL_TIME: u32 = 1;
const FAST: u32 = 5;
/// Each test's vehicle gets its own instance number so their simulator ports differ.
/// They start well above 0 to stay clear of a simulator the developer has running.
static NEXT_INSTANCE: AtomicU8 = AtomicU8::new(20);
/// The identity of this test's stand-in ground station on the second link.
const TEST_GCS: MavHeader = MavHeader {
    system_id: 255,
    component_id: 190,
    sequence: 0,
};

/// The TCP port of simulator instance 0's first serial port. Fixed ports are used
/// because ports the system handed out were sometimes taken again before use.
const SITL_BASE_PORT: u16 = 5760;
const PORTS_PER_INSTANCE: u16 = 10;
const SECOND_SERIAL_PORT_OFFSET: u16 = 2;

/// A running ArduCopter simulator. Dropping it stops the simulator.
struct Sitl {
    child: Child,
    /// Where the server connects.
    server_port: u16,
    /// A second link, for the test to act as a ground station.
    gcs_port: u16,
}

impl Sitl {
    /// Starts a simulator whose files and log go in `target/tmp/sitl/<name>`.
    fn start(name: &str) -> Self {
        Self::start_as(name, 1, REAL_TIME)
    }

    /// As `start`, with a MAVLink system ID and a simulation speed.
    fn start_as(name: &str, system_id: u8, speedup: u32) -> Self {
        let binary = std::env::var(SITL_BIN_VAR).unwrap_or_else(|_| {
            panic!("set {SITL_BIN_VAR} to an arducopter SITL binary to run these tests")
        });
        let binary = PathBuf::from(binary);
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join("sitl")
            .join(name);
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let test_params = dir.join("test.parm");
        fs::write(
            &test_params,
            format!("BATT_CAPACITY {TEST_BATT_CAPACITY}\n"),
        )
        .unwrap();
        let mut defaults = Vec::new();
        // ArduPilot's own simulator defaults, when the binary sits in its build tree.
        if let Some(stock) = binary
            .ancestors()
            .nth(4)
            .map(|root| root.join("Tools/autotest/default_params/copter.parm"))
            .filter(|path| path.exists())
        {
            defaults.push(stock.display().to_string());
        }
        defaults.push(test_params.display().to_string());

        let instance = NEXT_INSTANCE.fetch_add(1, Ordering::Relaxed);
        let server_port = SITL_BASE_PORT + PORTS_PER_INSTANCE * u16::from(instance);
        let gcs_port = server_port + SECOND_SERIAL_PORT_OFFSET;
        let log = File::create(dir.join("arducopter.log")).unwrap();
        let child = Command::new(&binary)
            .args(["--wipe", "--model", "quad", "--home", HOME])
            .args(["--speedup", &speedup.to_string()])
            .args(["--sysid", &system_id.to_string()])
            .args(["--instance", &instance.to_string()])
            // The vehicle waits for the server before it boots, so no message is missed.
            .args(["--serial0", &format!("tcp:{server_port}:wait")])
            .args(["--serial1", &format!("tcp:{gcs_port}")])
            .args(["--serial2", "none"])
            .args(["--defaults", &defaults.join(",")])
            .current_dir(&dir)
            .stdin(Stdio::null())
            .stdout(log.try_clone().unwrap())
            .stderr(log)
            .spawn()
            .unwrap_or_else(|e| panic!("could not start {}: {e}", binary.display()));
        Self {
            child,
            server_port,
            gcs_port,
        }
    }

    /// The address the server reaches this vehicle on.
    fn server_address(&self) -> String {
        format!("tcpout:127.0.0.1:{}", self.server_port)
    }

    /// Starts a backend that presents itself to this vehicle as a ground station.
    fn gcs_backend(&self) -> Arc<MavlinkBackend> {
        let options = MavlinkOptions::with_role(self.server_address(), Role::Gcs);
        Arc::new(MavlinkBackend::spawn(options).unwrap())
    }

    /// Starts the server's MAVLink backend against this vehicle.
    fn backend(&self) -> Arc<MavlinkBackend> {
        self.backend_at(ap_mcp_mavlink::DEFAULT_TELEMETRY_HZ)
    }

    /// As `backend`, asking the vehicle for telemetry at `telemetry_hz`.
    fn backend_at(&self, telemetry_hz: f32) -> Arc<MavlinkBackend> {
        let options = MavlinkOptions {
            telemetry_hz,
            ..MavlinkOptions::new(self.server_address())
        };
        Arc::new(MavlinkBackend::spawn(options).unwrap())
    }

    /// Connects to the vehicle's second link, as a ground station would.
    async fn gcs_link(&self) -> impl AsyncMavConnection<ap::MavMessage> {
        let address = format!("tcpout:127.0.0.1:{}", self.gcs_port);
        wait_for(
            "the vehicle's second link",
            Duration::from_secs(30),
            || async {
                mavlink::connect_async::<ap::MavMessage>(&address)
                    .await
                    .ok()
            },
        )
        .await
    }

    /// The heartbeat the server sends, as the vehicle forwards it to its second link.
    async fn server_heartbeat(&self) -> (MavHeader, ap::HEARTBEAT_DATA) {
        let gcs = self.gcs_link().await;
        let hello = ap::MavMessage::HEARTBEAT(ap::HEARTBEAT_DATA {
            mavtype: ap::MavType::MAV_TYPE_GCS,
            autopilot: ap::MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: ap::MavModeFlag::empty(),
            ..Default::default()
        });
        wait_for("the server's heartbeat", BOOT, || async {
            gcs.send(&TEST_GCS, &hello).await.unwrap();
            match gcs.recv().await {
                Ok((header, ap::MavMessage::HEARTBEAT(data))) if header.system_id != 1 => {
                    Some((header, data))
                }
                _ => None,
            }
        })
        .await
    }

    fn stop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for Sitl {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Connects an MCP client to a read-only server that uses `backend`.
async fn connect(backend: Arc<MavlinkBackend>) -> RunningService<RoleClient, ()> {
    connect_with(backend, readonly()).await
}

/// The read-only profile.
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

/// Connects an MCP client to a server that uses `backend` under `safety`.
async fn connect_with(
    backend: Arc<MavlinkBackend>,
    safety: Safety,
) -> RunningService<RoleClient, ()> {
    let (server_end, client_end) = tokio::io::duplex(PIPE_BYTES);
    let ctx = SkillContext {
        backend,
        safety,
        motion_wait: MOTION_WAIT,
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
) -> CallToolResult {
    let Value::Object(args) = args else {
        panic!("arguments must be an object")
    };
    client
        .call_tool(CallToolRequestParams::new(tool).with_arguments(args))
        .await
        .unwrap()
}

fn text(result: &CallToolResult) -> String {
    result
        .content
        .iter()
        .filter_map(|c| c.as_text())
        .map(|t| t.text.clone())
        .collect::<Vec<_>>()
        .join("\n")
}

async fn wait_for<T, F, Fut>(what: &str, deadline: Duration, mut probe: F) -> T
where
    F: FnMut() -> Fut,
    Fut: Future<Output = Option<T>>,
{
    let start = tokio::time::Instant::now();
    loop {
        if let Some(value) = probe().await {
            return value;
        }
        assert!(
            start.elapsed() < deadline,
            "{what} did not happen within {deadline:?}"
        );
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
}

/// Calls `get_vehicle_state` until its data satisfies `accept`.
async fn state_where(
    client: &RunningService<RoleClient, ()>,
    what: &str,
    deadline: Duration,
    accept: impl Fn(&Value) -> bool,
) -> CallToolResult {
    wait_for(what, deadline, || async {
        let result = call(client, "get_vehicle_state", json!({})).await;
        let data = result.structured_content.as_ref()?;
        (result.is_error != Some(true) && accept(data)).then_some(result)
    })
    .await
}

const BOOT: Duration = Duration::from_secs(30);
/// How long the simulated vehicle may take to settle on a position estimate.
const POSITION_FIX: Duration = Duration::from_secs(120);
/// How long a movement tool waits for the simulated vehicle to arrive.
const MOTION_WAIT: Duration = Duration::from_secs(60);

/// Waits until the vehicle reports both a global and a local position, as
/// every movement and mission check needs.
async fn wait_until_located(client: &RunningService<RoleClient, ()>) {
    let located = |s: &Value| !s["global"].is_null() && !s["local"].is_null();
    state_where(client, "a position", POSITION_FIX, located).await;
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn the_state_tool_describes_a_real_copter() {
    let sitl = Sitl::start("state");
    let client = connect(sitl.backend()).await;
    // Attitude only arrives once the vehicle acts on the server's stream request.
    let result = state_where(&client, "attitude", BOOT, |s| !s["attitude"].is_null()).await;
    let state = result.structured_content.as_ref().unwrap();
    assert_eq!(state["kind"], "Copter");
    assert_eq!(state["mode"], "STABILIZE");
    assert_eq!(state["armed"], false);
    assert_eq!(state["link_ok"], true);
    // The simulated battery is a full 3S pack; this catches a wrong unit.
    let voltage_v = state["battery"]["voltage_v"].as_f64().unwrap();
    assert!((10.0..17.0).contains(&voltage_v), "{state}");
    assert!(text(&result).starts_with("Copter, STABILIZE, disarmed"));
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_telemetry_rate_of_zero_leaves_the_vehicle_streams_alone() {
    let sitl = Sitl::start("no-requests");
    let client = connect(sitl.backend_at(0.0)).await;
    state_where(&client, "the vehicle", BOOT, |_| true).await;
    // With the default rate, attitude arrives well inside this time.
    tokio::time::sleep(Duration::from_secs(5)).await;
    let result = call(&client, "get_vehicle_state", json!({})).await;
    let state = result.structured_content.unwrap();
    assert_eq!(state["link_ok"], true);
    assert!(state["attitude"].is_null(), "{state}");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_position_is_reported_once_the_vehicle_has_one() {
    let sitl = Sitl::start("position");
    let client = connect(sitl.backend()).await;
    let has_position = |s: &Value| !s["global"].is_null();
    let result = state_where(&client, "a position", POSITION_FIX, has_position).await;
    let global = &result.structured_content.unwrap()["global"];
    let lat_deg = global["lat_deg"].as_f64().unwrap();
    assert!((lat_deg - HOME_LAT_DEG).abs() < 0.001, "{global}");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_parameter_is_read_from_the_vehicle() {
    let sitl = Sitl::start("parameter");
    let client = connect(sitl.backend()).await;
    state_where(&client, "the vehicle", BOOT, |_| true).await;
    // Lower case on purpose: the tool tidies the name before asking.
    let result = call(&client, "get_parameter", json!({"name": "batt_capacity"})).await;
    assert_ne!(result.is_error, Some(true), "{}", text(&result));
    let data = result.structured_content.unwrap();
    assert_eq!(data["name"], "BATT_CAPACITY");
    assert_eq!(data["value"], TEST_BATT_CAPACITY);
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_parameter_the_vehicle_does_not_have_is_explained() {
    let sitl = Sitl::start("missing-parameter");
    let client = connect(sitl.backend()).await;
    state_where(&client, "the vehicle", BOOT, |_| true).await;
    // ArduPilot renamed this one, so a name from an older release is not there.
    let result = call(&client, "get_parameter", json!({"name": "ARMING_CHECK"})).await;
    assert_eq!(result.is_error, Some(true));
    let said = text(&result);
    assert!(
        said.contains("ARMING_CHECK is not a parameter of this vehicle"),
        "{said}"
    );
    assert!(said.contains("ARMING_SKIPCHK"), "{said}");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn the_vehicle_reports_its_firmware_version() {
    let sitl = Sitl::start("firmware-version");
    let client = connect(sitl.backend()).await;
    let result = state_where(&client, "the firmware version", BOOT, |s| {
        !s["firmware"].is_null()
    })
    .await;
    let firmware = &result.structured_content.as_ref().unwrap()["firmware"];
    assert!(number(&firmware["major"]) >= 4.0, "{firmware}");
    // The simulator is built from the development branch.
    assert_eq!(firmware["release"], "Dev", "{firmware}");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn status_messages_from_the_vehicle_are_listed() {
    let sitl = Sitl::start("status");
    let client = connect(sitl.backend()).await;
    let messages = wait_for("a status message", BOOT, || async {
        let result = call(&client, "get_status_messages", json!({})).await;
        let messages = result.structured_content?["messages"].as_array()?.clone();
        (!messages.is_empty()).then_some(messages)
    })
    .await;
    for message in &messages {
        assert!(message["severity"].is_u64(), "{message}");
        assert!(!message["text"].as_str().unwrap().is_empty(), "{message}");
    }
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_mode_change_made_by_a_ground_station_is_seen() {
    let sitl = Sitl::start("mode");
    let client = connect(sitl.backend()).await;
    state_where(&client, "the vehicle", BOOT, |s| s["mode"] == "STABILIZE").await;

    let gcs = sitl.gcs_link().await;
    let set_mode = ap::MavMessage::COMMAND_LONG(ap::COMMAND_LONG_DATA {
        target_system: 1,
        target_component: 1,
        command: ap::MavCmd::MAV_CMD_DO_SET_MODE,
        param1: 1.0, // the mode number in param2 is ArduPilot's own
        param2: ALT_HOLD,
        ..Default::default()
    });
    gcs.send(&TEST_GCS, &set_mode).await.unwrap();

    state_where(&client, "ALT_HOLD", BOOT, |s| s["mode"] == "ALT_HOLD").await;
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn the_vehicle_sees_the_server_as_an_onboard_computer_never_a_ground_station() {
    let sitl = Sitl::start("identity");
    let client = connect(sitl.backend()).await;
    state_where(&client, "the vehicle", BOOT, |_| true).await;

    let (header, heartbeat) = sitl.server_heartbeat().await;
    assert_eq!((header.system_id, header.component_id), (250, 191));
    assert_eq!(heartbeat.mavtype, ap::MavType::MAV_TYPE_ONBOARD_CONTROLLER);
    assert_eq!(heartbeat.autopilot, ap::MavAutopilot::MAV_AUTOPILOT_INVALID);
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_vehicle_that_goes_away_is_reported_stale() {
    let mut sitl = Sitl::start("stale");
    let client = connect(sitl.backend()).await;
    state_where(&client, "the vehicle", BOOT, |s| s["link_ok"] == true).await;

    sitl.stop();

    let result = state_where(&client, "a stale link", BOOT, |s| s["link_ok"] == false).await;
    assert!(text(&result).starts_with("STALE"), "{}", text(&result));
}

/// Calls a tool and returns its text and data, failing the test if the tool reported an error.
async fn done(
    client: &RunningService<RoleClient, ()>,
    tool: &'static str,
    args: Value,
) -> (String, Value) {
    let result = call(client, tool, args).await;
    let said = text(&result);
    assert_ne!(result.is_error, Some(true), "{tool} failed: {said}");
    (said, result.structured_content.unwrap())
}

/// Calls a tool that must be refused, and returns what it said.
async fn refused(
    client: &RunningService<RoleClient, ()>,
    tool: &'static str,
    args: Value,
) -> String {
    let result = call(client, tool, args).await;
    assert_eq!(result.is_error, Some(true), "{tool} was not refused");
    text(&result)
}

fn number(value: &Value) -> f64 {
    value
        .as_f64()
        .unwrap_or_else(|| panic!("{value} is not a number"))
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn parameters_are_listed_changed_and_protected() {
    let sitl = Sitl::start("parameters");
    let client = connect_with(sitl.backend(), flight()).await;
    state_where(&client, "the vehicle", BOOT, |_| true).await;

    let (_, all) = done(&client, "list_parameters", json!({"limit": 5})).await;
    assert!(all["total"].as_u64().unwrap() > 500, "{}", all["total"]);
    assert_eq!(all["truncated"], true);
    let (_, batt) = done(&client, "list_parameters", json!({"prefix": "BATT_CAP"})).await;
    assert_eq!(batt["parameters"][0]["name"], "BATT_CAPACITY");
    assert_eq!(batt["parameters"][0]["value"], TEST_BATT_CAPACITY);

    let change = json!({"name": "BATT_CAPACITY", "value": 5000});
    let (said, changed) = done(&client, "set_parameter", change).await;
    assert_eq!(
        said.lines().next(),
        Some("BATT_CAPACITY changed from 4321 to 5000")
    );
    assert_eq!(changed["value"], 5000.0);
    let (_, read) = done(&client, "get_parameter", json!({"name": "BATT_CAPACITY"})).await;
    assert_eq!(read["value"], 5000.0);
    // The list is remembered, so it must follow the change.
    let (_, batt) = done(&client, "list_parameters", json!({"prefix": "BATT_CAP"})).await;
    assert_eq!(batt["parameters"][0]["value"], 5000.0);

    let fence = json!({"name": "FENCE_ENABLE", "value": 0});
    let said = refused(&client, "set_parameter", fence).await;
    assert!(said.contains("FENCE_"), "{said}");
    let missing = json!({"name": "NOT_A_PARAM", "value": 1});
    let said = refused(&client, "set_parameter", missing).await;
    assert!(
        said.contains("is not a parameter of this vehicle"),
        "{said}"
    );
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_copter_is_flown_within_the_limits_and_landed() {
    let sitl = Sitl::start_as("flight", 1, FAST);
    let client = connect_with(sitl.backend(), flight()).await;
    wait_until_located(&client).await;

    // Nothing flies while the limits say no.
    let said = refused(&client, "arm_and_takeoff", json!({"altitude_m": 100})).await;
    assert!(said.contains("altitude limit of 30 m"), "{said}");
    let said = refused(&client, "set_mode", json!({"mode": "STABILIZE"})).await;
    assert!(said.contains("may select"), "{said}");

    let (_, health) = done(&client, "get_health_summary", json!({})).await;
    assert_eq!(health["failsafe"], false, "{health}");
    assert!(health["prearm_ok"].is_boolean(), "{health}");

    // The vehicle refuses to arm until its own checks pass, and says why.
    let refusals = std::sync::Mutex::new(Vec::new());
    let took_off = wait_for("take-off", Duration::from_secs(120), || async {
        let result = call(&client, "arm_and_takeoff", json!({"altitude_m": 5})).await;
        if result.is_error == Some(true) {
            refusals.lock().unwrap().push(text(&result));
            tokio::time::sleep(Duration::from_secs(2)).await;
            return None;
        }
        Some(result)
    })
    .await;
    for said in refusals.lock().unwrap().iter() {
        assert!(said.contains("the vehicle refused"), "{said}");
    }
    let said = text(&took_off);
    assert!(said.starts_with("Took off to 5 m"), "{said}");
    let state = &took_off.structured_content.unwrap()["state"];
    assert_eq!(state["mode"], "GUIDED");
    assert_eq!(
        (&state["armed"], &state["flying"]),
        (&json!(true), &json!(true))
    );
    assert!(number(&state["global"]["alt_rel_m"]) > 3.5, "{state}");

    // The server passes a disarm on; it is the Copter that refuses it in flight.
    refused(&client, "disarm", json!({})).await;
    let (said, state) = done(&client, "get_vehicle_state", json!({})).await;
    assert_eq!(state["armed"], true, "{said}");
    let (said, health) = done(&client, "get_health_summary", json!({})).await;
    assert_eq!(health["prearm_ok"], true, "{said}");

    // About 22 m north of home, 10 m up.
    let target_lat_deg = HOME_LAT_DEG + 0.0002;
    let north = json!({"lat_deg": target_lat_deg, "lon_deg": HOME_LON_DEG, "alt_rel_m": 10});
    let (said, there) = done(&client, "goto", north).await;
    assert!(said.starts_with("Arrived at the target"), "{said}");
    let reached = &there["state"]["global"];
    assert!(
        (number(&reached["lat_deg"]) - target_lat_deg).abs() < 0.00003,
        "{reached}"
    );
    assert!(
        (number(&reached["alt_rel_m"]) - 10.0).abs() < 1.5,
        "{reached}"
    );

    let far = json!({"lat_deg": HOME_LAT_DEG + 0.01, "lon_deg": HOME_LON_DEG, "alt_rel_m": 10});
    let said = refused(&client, "goto", far).await;
    assert!(said.contains("distance limit of 200 m"), "{said}");

    let before = there["state"]["local"].clone();
    let step = json!({"forward_m": 8, "up_m": 3});
    let (said, moved) = done(&client, "move_relative", step).await;
    assert!(said.starts_with("Move finished"), "{said}");
    let after = &moved["state"]["local"];
    let travelled_m = (number(&after["north_m"]) - number(&before["north_m"]))
        .hypot(number(&after["east_m"]) - number(&before["east_m"]));
    assert!((travelled_m - 8.0).abs() < 3.0, "moved {travelled_m} m");
    let climbed_m = number(&before["down_m"]) - number(&after["down_m"]);
    assert!((climbed_m - 3.0).abs() < 1.5, "climbed {climbed_m} m");

    let fast = json!({"forward_m_s": 2, "duration_s": 40});
    let said = refused(&client, "move_velocity", fast).await;
    assert!(said.contains("duration_s"), "{said}");
    let before = moved["state"]["local"].clone();
    let (said, flown) = done(
        &client,
        "move_velocity",
        json!({"forward_m_s": 2, "duration_s": 3}),
    )
    .await;
    assert!(said.starts_with("Flew for 3 s and stopped"), "{said}");
    let after = &flown["state"]["local"];
    let flown_m = (number(&after["north_m"]) - number(&before["north_m"]))
        .hypot(number(&after["east_m"]) - number(&before["east_m"]));
    // The simulator runs faster than the clock, so only a lower bound is known.
    assert!(flown_m > 3.0, "flew {flown_m} m");
    // Once stopped it stays put.
    tokio::time::sleep(Duration::from_secs(2)).await;
    let (_, later) = done(&client, "get_vehicle_state", json!({})).await;
    let drift_m = (number(&later["local"]["north_m"]) - number(&after["north_m"]))
        .hypot(number(&later["local"]["east_m"]) - number(&after["east_m"]));
    assert!(drift_m < 4.0, "drifted {drift_m} m after the stop");

    done(&client, "set_speed", json!({"speed_m_s": 3})).await;
    done(&client, "set_yaw", json!({"yaw_deg": 180})).await;
    let facing_south = |s: &Value| {
        s["attitude"]["yaw_deg"]
            .as_f64()
            .is_some_and(|yaw| (yaw - 180.0).abs() < 10.0)
    };
    state_where(&client, "the turn", Duration::from_secs(60), facing_south).await;

    let (said, _) = done(&client, "hold", json!({})).await;
    assert!(said.starts_with("Holding position (BRAKE)"), "{said}");
    state_where(&client, "BRAKE", BOOT, |s| s["mode"] == "BRAKE").await;

    let (said, _) = done(&client, "land", json!({})).await;
    assert!(said.starts_with("Landing (LAND)"), "{said}");
    let down = json!({"armed": false, "flying": false, "timeout_s": 120});
    let (said, landed) = done(&client, "wait_until", down).await;
    assert_eq!(landed["met"], true, "{said}");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn with_no_restrictions_the_vehicle_accepts_what_the_server_once_refused() {
    let sitl = Sitl::start_as("unrestricted", 1, FAST);
    let client = connect_with(sitl.backend(), Safety::default()).await;
    wait_until_located(&client).await;

    for (name, value) in [("DISARM_DELAY", 0.0), ("ARMING_SKIPCHK", -1.0)] {
        let args = json!({"name": name, "value": value});
        let (said, changed) = done(&client, "set_parameter", args).await;
        assert_eq!(changed["value"], value, "{said}");
    }

    // A servo command, and a waypoint about 1.1 km away and 150 m up.
    let mission = json!({"items": [
        {"command": "TAKEOFF", "alt_m": 150},
        {"command": "DO_SET_SERVO", "param1": 9, "param2": 1900},
        {"command": "WAYPOINT", "lat_deg": HOME_LAT_DEG + 0.01, "lon_deg": HOME_LON_DEG,
         "alt_m": 150}
    ]});
    let (said, uploaded) = done(&client, "set_mission", mission).await;
    assert!(said.contains("holds 3 after home"), "{said}");
    let (_, read) = done(&client, "get_mission", json!({})).await;
    assert_eq!(read["items"], uploaded["items"]);
    let servo = &read["items"][2];
    assert_eq!(servo["command"], "DO_SET_SERVO");
    assert_eq!(
        (&servo["param1"], &servo["param2"]),
        (&json!(9.0), &json!(1900.0))
    );

    let (said, _) = done(&client, "arm", json!({})).await;
    assert!(said.starts_with("Armed"), "{said}");
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_mission_is_started_from_the_ground_and_the_motors_can_be_stopped_by_force() {
    let sitl = Sitl::start_as("start-mission", 1, FAST);
    let client = connect_with(sitl.backend(), Safety::default()).await;
    wait_until_located(&client).await;

    let mission = json!({"items": [
        {"command": "TAKEOFF", "alt_m": 10},
        {"command": "LOITER_UNLIM"}
    ]});
    done(&client, "set_mission", mission).await;
    // The vehicle refuses to arm until its own checks pass.
    let started = wait_for("the mission to start", Duration::from_secs(120), || async {
        let result = call(&client, "start_mission", json!({})).await;
        if result.is_error == Some(true) {
            tokio::time::sleep(Duration::from_secs(2)).await;
            return None;
        }
        Some(result)
    })
    .await;
    assert!(
        text(&started).starts_with("Mission started"),
        "{}",
        text(&started)
    );
    assert_eq!(started.structured_content.unwrap()["state"]["mode"], "AUTO");
    let climbing = json!({"flying": true, "alt_rel_m": 10, "timeout_s": 60});
    let (said, climbed) = done(&client, "wait_until", climbing).await;
    assert_eq!(climbed["met"], true, "{said}");

    // An ordinary disarm is refused in flight; a forced one stops the motors.
    refused(&client, "disarm", json!({})).await;
    let (said, stopped) = done(&client, "force_disarm", json!({})).await;
    assert!(said.starts_with("Disarmed by force"), "{said}");
    assert_eq!(stopped["state"]["armed"], false);
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn a_mission_is_uploaded_read_back_and_cleared() {
    let sitl = Sitl::start_as("mission", 1, FAST);
    let client = connect_with(sitl.backend(), flight()).await;
    wait_until_located(&client).await;

    let waypoint_lat_deg = HOME_LAT_DEG + 0.0003;
    let loiter_lon_deg = HOME_LON_DEG + 0.0003;
    let mission = json!({"items": [
        {"command": "TAKEOFF", "alt_m": 10},
        {"command": "WAYPOINT", "lat_deg": waypoint_lat_deg, "lon_deg": HOME_LON_DEG,
         "alt_m": 15, "param1": 2},
        {"command": "LOITER_TIME", "lat_deg": HOME_LAT_DEG, "lon_deg": loiter_lon_deg,
         "alt_m": 15, "param1": 5},
        {"command": "RETURN_TO_LAUNCH"}
    ]});
    let (said, uploaded) = done(&client, "set_mission", mission).await;
    assert!(said.contains("holds 4 after home"), "{said}");

    let (_, read) = done(&client, "get_mission", json!({})).await;
    assert_eq!(read["items"], uploaded["items"]);
    let items = read["items"].as_array().unwrap();
    let commands: Vec<&str> = items
        .iter()
        .skip(1)
        .map(|item| item["command"].as_str().unwrap())
        .collect();
    assert_eq!(
        commands,
        vec!["TAKEOFF", "WAYPOINT", "LOITER_TIME", "RETURN_TO_LAUNCH"]
    );
    let waypoint = &items[2];
    assert!((number(&waypoint["lat_deg"]) - waypoint_lat_deg).abs() < 1e-6);
    assert_eq!(waypoint["alt_m"], 15.0);
    assert_eq!(waypoint["frame"], "relative");
    assert_eq!(waypoint["param1"], 2.0);

    done(&client, "set_current_mission_item", json!({"seq": 2})).await;

    let too_far = json!({"items": [
        {"command": "WAYPOINT", "lat_deg": HOME_LAT_DEG + 0.01, "lon_deg": HOME_LON_DEG,
         "alt_m": 15}
    ]});
    let said = refused(&client, "set_mission", too_far).await;
    assert!(said.contains("distance limit"), "{said}");
    // A refused upload leaves the stored mission alone.
    let (_, kept) = done(&client, "get_mission", json!({})).await;
    assert_eq!(kept["items"].as_array().unwrap().len(), 5);

    done(&client, "clear_mission", json!({})).await;
    let (said, _) = done(&client, "get_mission", json!({})).await;
    assert_eq!(said.lines().next(), Some("The vehicle has no mission"));
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn two_vehicles_on_two_links_are_told_apart() {
    let first = Sitl::start_as("fleet-1", 1, REAL_TIME);
    let second = Sitl::start_as("fleet-2", 2, REAL_TIME);
    let client = connect(first.backend()).await;
    state_where(&client, "the first vehicle", BOOT, |s| s["system_id"] == 1).await;

    let address = json!({"address": second.server_address()});
    let (said, opened) = done(&client, "connect", address.clone()).await;
    assert_eq!(opened["link"]["id"], 2, "{said}");
    let both = wait_for("the second vehicle", BOOT, || async {
        let (_, listed) = done(&client, "list_vehicles", json!({})).await;
        let vehicles = listed["vehicles"].as_array()?.clone();
        (vehicles.len() == 2).then_some(vehicles)
    })
    .await;
    let ids: Vec<_> = both
        .iter()
        .map(|v| (&v["system_id"], &v["link_id"]))
        .collect();
    assert_eq!(ids, vec![(&json!(1), &json!(1)), (&json!(2), &json!(2))]);

    // With two vehicles, a tool must be told which one.
    let said = refused(&client, "get_vehicle_state", json!({})).await;
    assert!(said.contains("system ids 1, 2"), "{said}");
    let (_, state) = done(&client, "get_vehicle_state", json!({"system_id": 2})).await;
    assert_eq!(state["system_id"], 2);
    let said = refused(&client, "get_vehicle_state", json!({"system_id": 7})).await;
    assert!(said.contains("no vehicle with system id 7"), "{said}");

    let (_, links) = done(&client, "list_links", json!({})).await;
    assert_eq!(links["links"][1]["vehicles"], json!([2]));
    let again = refused(&client, "connect", address).await;
    assert!(again.contains("already open as link 2"), "{again}");

    done(&client, "disconnect", json!({"link_id": 2})).await;
    let (_, state) = done(&client, "get_vehicle_state", json!({})).await;
    assert_eq!(state["system_id"], 1);
}

#[tokio::test(flavor = "multi_thread")]
#[ignore = "needs ArduCopter SITL"]
async fn in_the_ground_station_role_the_vehicle_sees_a_ground_station() {
    let sitl = Sitl::start("gcs-role");
    let client = connect(sitl.gcs_backend()).await;
    state_where(&client, "the vehicle", BOOT, |_| true).await;

    let (header, heartbeat) = sitl.server_heartbeat().await;
    assert_eq!((header.system_id, header.component_id), (254, 190));
    assert_eq!(heartbeat.mavtype, ap::MavType::MAV_TYPE_GCS);
}
