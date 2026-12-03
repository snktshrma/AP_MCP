//! Starts the built `ap_mcp` executable and talks MCP to it over its own
//! stdin and stdout, as an MCP host does.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::io::{BufRead, BufReader, Write};
use std::net::UdpSocket;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

use serde_json::{Value, json};

struct Server {
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
}

impl Server {
    /// Starts the executable with the connection given the way `set` chooses.
    fn start(set: impl FnOnce(&mut Command, &str)) -> Self {
        // A port nothing else is using, found by binding and letting go of it.
        let port = UdpSocket::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let mut command = Command::new(env!("CARGO_BIN_EXE_ap_mcp"));
        command
            .arg("--no-param-docs")
            .env_remove("AP_MCP_CONNECTION")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null());
        set(&mut command, &format!("udpin:127.0.0.1:{port}"));
        let mut child = command.spawn().unwrap();
        let stdin = child.stdin.take().unwrap();
        let stdout = BufReader::new(child.stdout.take().unwrap());
        Self {
            child,
            stdin,
            stdout,
        }
    }

    fn send(&mut self, message: &Value) {
        writeln!(self.stdin, "{message}").unwrap();
        self.stdin.flush().unwrap();
    }

    /// The next line the server writes, which must be one JSON message.
    fn receive(&mut self) -> Value {
        let mut line = String::new();
        self.stdout.read_line(&mut line).unwrap();
        serde_json::from_str(&line).unwrap_or_else(|e| panic!("not JSON ({e}): {line:?}"))
    }

    fn initialize(&mut self) -> Value {
        self.send(&json!({
            "jsonrpc": "2.0", "id": 1, "method": "initialize",
            "params": {
                "protocolVersion": "2025-06-18",
                "capabilities": {},
                "clientInfo": {"name": "test", "version": "0"}
            }
        }));
        let reply = self.receive();
        self.send(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"}));
        reply
    }

    fn request(&mut self, id: u32, method: &str, params: &Value) -> Value {
        self.send(&json!({"jsonrpc": "2.0", "id": id, "method": method, "params": params}));
        self.receive()
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

#[test]
fn the_executable_lists_every_tool_and_answers_without_a_vehicle() {
    let mut server = Server::start(|command, address| {
        command.args(["--connection", address]);
    });
    let hello = server.initialize();
    assert_eq!(hello["result"]["serverInfo"]["name"], "ap_mcp");
    let told = hello["result"]["instructions"].as_str().unwrap();
    assert!(told.contains("applies no limits of its own"), "{told}");

    let listed = server.request(2, "tools/list", &json!({}));
    let tools = listed["result"]["tools"].as_array().unwrap();
    let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    for expected in ["get_vehicle_state", "arm_and_takeoff", "set_parameter"] {
        assert!(
            names.contains(&expected),
            "{expected} missing from {names:?}"
        );
    }

    let call = json!({"name": "get_vehicle_state", "arguments": {}});
    let answer = server.request(3, "tools/call", &call);
    assert_eq!(answer["result"]["isError"], true, "{answer}");
    let said = answer["result"]["content"][0]["text"].as_str().unwrap();
    assert!(said.contains("udpin:127.0.0.1:"), "{said}");
}

#[test]
fn the_connection_is_taken_from_the_environment() {
    let mut server = Server::start(|command, address| {
        command.env("AP_MCP_CONNECTION", address);
    });
    server.initialize();
    let call = json!({"name": "list_links", "arguments": {}});
    let answer = server.request(2, "tools/call", &call);
    let said = answer["result"]["content"][0]["text"].as_str().unwrap();
    assert!(said.contains("udpin:127.0.0.1:"), "{said}");
}

#[test]
fn the_read_only_profile_hides_tools_that_change_the_vehicle() {
    let mut server = Server::start(|command, address| {
        command.args(["--connection", address, "--profile", "readonly"]);
    });
    server.initialize();
    let listed = server.request(2, "tools/list", &json!({}));
    let tools = listed["result"]["tools"].as_array().unwrap();
    assert!(tools.iter().all(|t| t["name"] != "arm"), "{tools:?}");
    assert!(tools.iter().any(|t| t["name"] == "get_vehicle_state"));
}
