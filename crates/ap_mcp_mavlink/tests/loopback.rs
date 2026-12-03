//! Runs the backend against a small fake vehicle over UDP on localhost.

// Helper functions in an integration test are not seen as test code by clippy.
#![allow(clippy::unwrap_used)]

use std::future::Future;
use std::net::UdpSocket;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use ap_mcp_core::{BackendError, VehicleBackend, VehicleKind, VehicleState};
use ap_mcp_mavlink::{MavlinkBackend, MavlinkOptions, ap};
use mavlink::{AsyncMavConnection, MavHeader, MessageData};
use tokio::task::JoinSet;

const LOITER: u32 = 5;
const VEHICLE: MavHeader = MavHeader {
    system_id: 1,
    component_id: 1,
    sequence: 0,
};

fn free_udp_port() -> u16 {
    let socket = UdpSocket::bind("127.0.0.1:0").unwrap();
    socket.local_addr().unwrap().port()
}

/// Quick options that, like the tests below, keep changes to simulators.
fn options(port: u16) -> MavlinkOptions {
    MavlinkOptions {
        stream_check_delay: Duration::from_millis(200),
        simulators_only: true,
        ..MavlinkOptions::new(format!("udpin:127.0.0.1:{port}"))
    }
}

#[derive(Clone, Copy)]
struct FakeConfig {
    streams_attitude: bool,
    /// Whether it has the parameter only simulators have.
    simulator: bool,
    /// How it answers commands; `None` leaves them unanswered.
    ack: Option<ap::MavResult>,
}

/// Real hardware that never answers a command.
const PLAIN: FakeConfig = FakeConfig {
    streams_attitude: false,
    simulator: false,
    ack: None,
};

/// A simulator that accepts every command.
const SIMULATOR: FakeConfig = FakeConfig {
    streams_attitude: false,
    simulator: true,
    ack: Some(ap::MavResult::MAV_RESULT_ACCEPTED),
};

/// Commands the server sends by itself, which are not commands to the vehicle to act.
fn is_housekeeping(command: ap::MavCmd) -> bool {
    matches!(
        command,
        ap::MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL | ap::MavCmd::MAV_CMD_REQUEST_MESSAGE
    )
}

/// A vehicle that sends heartbeats as system 1 component 1, answers reads of
/// `WPNAV_SPEED` and records everything it is sent. Dropping it stops it.
struct FakeVehicle {
    _tasks: JoinSet<()>,
    received: Arc<Mutex<Vec<(MavHeader, ap::MavMessage)>>>,
}

impl FakeVehicle {
    async fn start(port: u16, config: FakeConfig) -> Self {
        let conn = mavlink::connect_async::<ap::MavMessage>(&format!("udpout:127.0.0.1:{port}"))
            .await
            .unwrap();
        let conn = Arc::new(conn);
        let received = Arc::new(Mutex::new(Vec::new()));
        let mut tasks = JoinSet::new();

        let sender = Arc::clone(&conn);
        tasks.spawn(async move {
            let heartbeat = ap::MavMessage::HEARTBEAT(ap::HEARTBEAT_DATA {
                custom_mode: LOITER,
                mavtype: ap::MavType::MAV_TYPE_QUADROTOR,
                autopilot: ap::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                // The crate's default flags are not empty, so "disarmed" has to be said.
                base_mode: ap::MavModeFlag::empty(),
                ..Default::default()
            });
            let attitude = ap::MavMessage::ATTITUDE(ap::ATTITUDE_DATA::default());
            loop {
                let _ = sender.send(&VEHICLE, &heartbeat).await;
                if config.streams_attitude {
                    let _ = sender.send(&VEHICLE, &attitude).await;
                }
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
        });

        let log = Arc::clone(&received);
        tasks.spawn(async move {
            loop {
                let (header, msg) = match conn.recv().await {
                    Ok(frame) => frame,
                    Err(_) => {
                        tokio::time::sleep(Duration::from_millis(20)).await;
                        continue;
                    }
                };
                let known = |name| {
                    name == Ok("WPNAV_SPEED") || (config.simulator && name == Ok("SIM_SPEEDUP"))
                };
                if let ap::MavMessage::COMMAND_LONG(command) = &msg
                    && command.command == ap::MavCmd::MAV_CMD_REQUEST_MESSAGE
                {
                    let version = ap::MavMessage::AUTOPILOT_VERSION(ap::AUTOPILOT_VERSION_DATA {
                        // 4.7.1, official release.
                        flight_sw_version: 0x0407_01FF,
                        ..Default::default()
                    });
                    let _ = conn.send(&VEHICLE, &version).await;
                }
                if let ap::MavMessage::COMMAND_LONG(command) = &msg
                    && !is_housekeeping(command.command)
                    && let Some(result) = config.ack
                {
                    if result != ap::MavResult::MAV_RESULT_ACCEPTED {
                        let why = ap::MavMessage::STATUSTEXT(ap::STATUSTEXT_DATA {
                            severity: ap::MavSeverity::MAV_SEVERITY_CRITICAL,
                            text: "PreArm: Compass not calibrated".into(),
                        });
                        let _ = conn.send(&VEHICLE, &why).await;
                    }
                    let ack = ap::MavMessage::COMMAND_ACK(ap::COMMAND_ACK_DATA {
                        command: command.command,
                        result,
                    });
                    let _ = conn.send(&VEHICLE, &ack).await;
                }
                if let ap::MavMessage::PARAM_REQUEST_LIST(_) = &msg {
                    // Two of three parameters: the third is lost and never resent.
                    for index in 0..2 {
                        let value = ap::MavMessage::PARAM_VALUE(ap::PARAM_VALUE_DATA {
                            param_value: 1.0,
                            param_count: 3,
                            param_index: index,
                            param_id: format!("LISTED_{index}").as_str().into(),
                            ..Default::default()
                        });
                        let _ = conn.send(&VEHICLE, &value).await;
                    }
                }
                if let ap::MavMessage::PARAM_REQUEST_READ(request) = &msg
                    && known(request.param_id.to_str())
                {
                    let reply = ap::MavMessage::PARAM_VALUE(ap::PARAM_VALUE_DATA {
                        param_value: 500.0,
                        param_id: request.param_id,
                        ..Default::default()
                    });
                    let _ = conn.send(&VEHICLE, &reply).await;
                }
                log.lock().unwrap().push((header, msg));
            }
        });
        Self {
            _tasks: tasks,
            received,
        }
    }

    fn received(&self) -> Vec<(MavHeader, ap::MavMessage)> {
        self.received.lock().unwrap().clone()
    }

    /// `(message id, interval in microseconds)` of every stream request received.
    fn stream_requests(&self) -> Vec<(u32, f32)> {
        self.received()
            .into_iter()
            .filter_map(|(_, msg)| match msg {
                ap::MavMessage::COMMAND_LONG(c)
                    if c.command == ap::MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL =>
                {
                    Some((c.param1 as u32, c.param2))
                }
                _ => None,
            })
            .collect()
    }

    /// Every command received that is not a telemetry request.
    fn commands(&self) -> Vec<ap::COMMAND_LONG_DATA> {
        self.received()
            .into_iter()
            .filter_map(|(_, msg)| match msg {
                ap::MavMessage::COMMAND_LONG(c) if !is_housekeeping(c.command) => Some(c),
                _ => None,
            })
            .collect()
    }
}

async fn wait_for<T, F, Fut>(deadline: Duration, mut probe: F) -> T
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
            "nothing arrived within {deadline:?}"
        );
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
}

async fn adopted(backend: &MavlinkBackend) -> VehicleState {
    wait_for(Duration::from_secs(5), || async {
        backend.state(None).await.ok()
    })
    .await
}

/// Starts a backend with `options`, then a fake vehicle on `port`, and waits
/// until the backend has found the vehicle.
async fn connected(
    options: MavlinkOptions,
    port: u16,
    config: FakeConfig,
) -> (MavlinkBackend, FakeVehicle) {
    let backend = MavlinkBackend::spawn(options).unwrap();
    let vehicle = FakeVehicle::start(port, config).await;
    adopted(&backend).await;
    (backend, vehicle)
}

#[tokio::test(flavor = "multi_thread")]
async fn the_firmware_version_is_asked_for_when_a_vehicle_appears() {
    let port = free_udp_port();
    let (backend, _vehicle) = connected(options(port), port, PLAIN).await;
    let mut firmware = None;
    for _ in 0..40 {
        firmware = backend.state(None).await.unwrap().firmware;
        if firmware.is_some() {
            break;
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    assert_eq!(firmware.unwrap().to_string(), "4.7.1 stable");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_forced_arm_and_a_mission_start_are_sent_as_their_own_commands() {
    let port = free_udp_port();
    let (backend, vehicle) = connected(options(port), port, SIMULATOR).await;
    backend.set_armed(None, true).await.unwrap();
    backend.force_armed(None, false).await.unwrap();
    backend.start_mission(None).await.unwrap();
    let sent: Vec<(ap::MavCmd, f32, f32)> = vehicle
        .commands()
        .iter()
        .map(|c| (c.command, c.param1, c.param2))
        .collect();
    let arm = ap::MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    assert_eq!(
        sent,
        vec![
            (arm, 1.0, 0.0),
            (arm, 0.0, 21196.0),
            (ap::MavCmd::MAV_CMD_MISSION_START, 0.0, 0.0),
        ]
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_parameter_list_with_a_lost_entry_gives_up_even_on_a_busy_link() {
    let port = free_udp_port();
    // The vehicle's heartbeats keep arriving, so the link is never silent.
    let (backend, _vehicle) = connected(options(port), port, PLAIN).await;
    let listing = tokio::time::timeout(Duration::from_secs(20), backend.list_parameters(None));
    let error = listing
        .await
        .expect("the download never gave up")
        .unwrap_err();
    assert!(
        error
            .to_string()
            .contains("1 of 3 parameters never arrived"),
        "{error}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn connects_decodes_state_and_reads_a_parameter() {
    let port = free_udp_port();
    let backend = MavlinkBackend::spawn(options(port)).unwrap();
    assert!(matches!(
        backend.state(None).await,
        Err(BackendError::NotConnected(_))
    ));

    let _vehicle = FakeVehicle::start(port, PLAIN).await;
    let state = adopted(&backend).await;
    assert_eq!(
        (state.kind, state.mode.as_str(), state.armed),
        (VehicleKind::Copter, "LOITER", false)
    );

    assert_eq!(
        backend.get_parameter(None, "WPNAV_SPEED").await.unwrap(),
        500.0
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn the_server_announces_itself_as_an_onboard_computer_never_a_ground_station() {
    let port = free_udp_port();
    let (backend, vehicle) = connected(options(port), port, PLAIN).await;

    let heartbeat = wait_for(Duration::from_secs(5), || async {
        vehicle
            .received()
            .into_iter()
            .find_map(|(header, msg)| match msg {
                ap::MavMessage::HEARTBEAT(data) => Some((header, data)),
                _ => None,
            })
    })
    .await;
    assert_eq!(
        (heartbeat.0.system_id, heartbeat.0.component_id),
        (250, 191)
    );
    assert_eq!(
        heartbeat.1.mavtype,
        ap::MavType::MAV_TYPE_ONBOARD_CONTROLLER
    );
    assert_eq!(
        heartbeat.1.autopilot,
        ap::MavAutopilot::MAV_AUTOPILOT_INVALID
    );
    assert!(heartbeat.1.base_mode.is_empty());

    let _ = backend.get_parameter(None, "WPNAV_SPEED").await;
    tokio::time::sleep(Duration::from_millis(400)).await;
    assert!(
        vehicle
            .received()
            .iter()
            .all(|(header, _)| header.system_id == 250)
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn only_telemetry_that_is_not_already_arriving_is_requested() {
    let port = free_udp_port();
    let streaming = FakeConfig {
        streams_attitude: true,
        ..PLAIN
    };
    let (_backend, vehicle) = connected(options(port), port, streaming).await;

    wait_for(Duration::from_secs(5), || async {
        (vehicle.stream_requests().len() >= 4).then_some(())
    })
    .await;
    tokio::time::sleep(Duration::from_millis(300)).await;

    let requests = vehicle.stream_requests();
    let mut ids: Vec<u32> = requests.iter().map(|(id, _)| *id).collect();
    ids.sort_unstable();
    let mut expected = vec![
        ap::GLOBAL_POSITION_INT_DATA::ID,
        ap::LOCAL_POSITION_NED_DATA::ID,
        ap::SYS_STATUS_DATA::ID,
        ap::GPS_RAW_INT_DATA::ID,
    ];
    expected.sort_unstable();
    // ATTITUDE is already streaming, so its rate is left as the ground station set it.
    assert_eq!(ids, expected);
    assert!(
        requests
            .iter()
            .all(|(_, interval_us)| *interval_us == 250_000.0),
        "{requests:?}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_telemetry_rate_of_zero_requests_nothing() {
    let port = free_udp_port();
    let silent = MavlinkOptions {
        telemetry_hz: 0.0,
        ..options(port)
    };
    let (_backend, vehicle) = connected(silent, port, PLAIN).await;
    tokio::time::sleep(Duration::from_millis(700)).await;
    assert_eq!(vehicle.stream_requests(), vec![]);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_parameter_the_vehicle_never_answers_times_out_by_name() {
    let port = free_udp_port();
    let options = MavlinkOptions {
        request_timeout: Duration::from_millis(100),
        request_attempts: 2,
        ..options(port)
    };
    let (backend, _vehicle) = connected(options, port, PLAIN).await;

    let error = backend
        .get_parameter(None, "NOT_A_PARAM")
        .await
        .unwrap_err();
    match error {
        BackendError::Timeout { what, after_s } => {
            assert!(what.contains("NOT_A_PARAM"));
            assert!((after_s - 0.2).abs() < 0.01);
        }
        other => panic!("expected a timeout, got {other}"),
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn over_long_parameter_names_are_refused_without_sending() {
    let port = free_udp_port();
    let backend = MavlinkBackend::spawn(options(port)).unwrap();

    // No vehicle is present, so a NotConnected error here would mean the name was not checked first.
    let error = backend
        .get_parameter(None, "THIS_NAME_IS_TOO_LONG")
        .await
        .unwrap_err();
    assert!(matches!(error, BackendError::Link(_)));
    assert!(error.to_string().contains("THIS_NAME_IS_TOO_LONG"));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_parameter_read_before_any_vehicle_reports_not_connected() {
    let port = free_udp_port();
    let backend = MavlinkBackend::spawn(options(port)).unwrap();

    let error = backend
        .get_parameter(None, "WPNAV_SPEED")
        .await
        .unwrap_err();
    assert!(matches!(error, BackendError::NotConnected(_)));
    assert!(
        error
            .to_string()
            .contains(&format!("udpin:127.0.0.1:{port}"))
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_port_that_cannot_be_opened_is_named_with_the_reason() {
    // Another program, such as a ground station, already holds the port.
    let holder = UdpSocket::bind("127.0.0.1:0").unwrap();
    let port = holder.local_addr().unwrap().port();
    let backend = MavlinkBackend::spawn(options(port)).unwrap();

    let message = wait_for(Duration::from_secs(5), || async {
        let text = backend.state(None).await.unwrap_err().to_string();
        text.contains("could not open").then_some(text)
    })
    .await;
    assert!(
        message.contains(&format!("udpin:127.0.0.1:{port}")),
        "{message}"
    );
}

#[tokio::test]
async fn options_that_could_harm_the_link_are_refused() {
    let with = |change: fn(&mut MavlinkOptions)| {
        let mut o = MavlinkOptions::new("udpin:127.0.0.1:14999");
        change(&mut o);
        MavlinkBackend::spawn(o).err().map(|e| e.to_string())
    };
    assert!(with(|o| o.source_system = 255).unwrap().contains("255"));
    assert!(with(|o| o.source_system = 0).is_some());
    assert!(with(|o| o.telemetry_hz = f32::NAN).is_some());
    assert!(with(|o| o.telemetry_hz = -1.0).is_some());
    assert!(
        with(|o| o.address = "udp:127.0.0.1:14550".to_owned())
            .unwrap()
            .contains("udpin:")
    );
}

/// Options with a short wait, so a test of an unanswered command is quick.
fn quick(port: u16) -> MavlinkOptions {
    MavlinkOptions {
        request_timeout: Duration::from_millis(150),
        ..options(port)
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn real_hardware_is_never_sent_a_command_when_kept_to_simulators() {
    let port = free_udp_port();
    let (backend, vehicle) = connected(quick(port), port, PLAIN).await;

    assert!(!backend.is_simulator(None).await.unwrap());
    let error = backend.set_armed(None, true).await.unwrap_err();
    assert!(matches!(error, BackendError::RealVehicle), "{error}");
    assert!(backend.set_mode(None, "GUIDED").await.is_err());
    assert!(
        backend
            .set_parameter(None, "WPNAV_SPEED", 1.0)
            .await
            .is_err()
    );
    assert!(backend.clear_mission(None).await.is_err());
    tokio::time::sleep(Duration::from_millis(200)).await;
    assert!(vehicle.commands().is_empty());
    let sent_anything_that_changes = vehicle.received().iter().any(|(_, msg)| {
        matches!(
            msg,
            ap::MavMessage::PARAM_SET(_) | ap::MavMessage::MISSION_CLEAR_ALL(_)
        )
    });
    assert!(!sent_anything_that_changes);
}

#[tokio::test(flavor = "multi_thread")]
async fn real_hardware_is_commanded_by_default() {
    let port = free_udp_port();
    let allowing = MavlinkOptions {
        stream_check_delay: Duration::from_millis(200),
        request_timeout: Duration::from_millis(150),
        ..MavlinkOptions::new(format!("udpin:127.0.0.1:{port}"))
    };
    let config = FakeConfig {
        ack: Some(ap::MavResult::MAV_RESULT_ACCEPTED),
        ..PLAIN
    };
    let (backend, vehicle) = connected(allowing, port, config).await;

    backend.set_armed(None, true).await.unwrap();
    let commands = vehicle.commands();
    assert_eq!(commands.len(), 1);
    assert_eq!(
        commands[0].command,
        ap::MavCmd::MAV_CMD_COMPONENT_ARM_DISARM
    );
    // Parameter 2 is the force flag and must never be set.
    assert_eq!((commands[0].param1, commands[0].param2), (1.0, 0.0));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_refused_command_carries_the_vehicles_own_reason() {
    let port = free_udp_port();
    let config = FakeConfig {
        ack: Some(ap::MavResult::MAV_RESULT_FAILED),
        ..SIMULATOR
    };
    let (backend, _vehicle) = connected(quick(port), port, config).await;

    let error = backend.set_armed(None, true).await.unwrap_err();
    assert_eq!(
        error.to_string(),
        "the vehicle refused arming: FAILED (PreArm: Compass not calibrated)"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_command_that_must_not_happen_twice_is_sent_once() {
    let port = free_udp_port();
    let silent = FakeConfig {
        ack: None,
        ..SIMULATOR
    };
    let (backend, vehicle) = connected(quick(port), port, silent).await;

    // A take-off or a relative turn repeated after a lost reply would act twice.
    assert!(matches!(
        backend.takeoff(None, 5.0).await,
        Err(BackendError::Timeout { .. })
    ));
    assert!(backend.set_yaw(None, 90.0, true).await.is_err());
    // Arming again is harmless, so it is repeated until answered.
    assert!(backend.set_armed(None, true).await.is_err());
    tokio::time::sleep(Duration::from_millis(200)).await;

    let sent = |command| {
        vehicle
            .commands()
            .iter()
            .filter(|c| c.command == command)
            .count()
    };
    assert_eq!(sent(ap::MavCmd::MAV_CMD_NAV_TAKEOFF), 1);
    assert_eq!(sent(ap::MavCmd::MAV_CMD_CONDITION_YAW), 1);
    assert_eq!(sent(ap::MavCmd::MAV_CMD_COMPONENT_ARM_DISARM), 3);
}

#[tokio::test(flavor = "multi_thread")]
async fn an_absolute_turn_takes_the_shortest_way() {
    let port = free_udp_port();
    let (backend, vehicle) = connected(quick(port), port, SIMULATOR).await;

    backend.set_yaw(None, 350.0, false).await.unwrap();
    backend.set_yaw(None, -30.0, true).await.unwrap();
    let turns = vehicle.commands();
    // Parameter 3 is the direction: 0 lets the vehicle pick, -1 is anticlockwise.
    assert_eq!(
        (turns[0].param1, turns[0].param3, turns[0].param4),
        (350.0, 0.0, 0.0)
    );
    assert_eq!(
        (turns[1].param1, turns[1].param3, turns[1].param4),
        (30.0, -1.0, 1.0)
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_velocity_is_sent_along_the_vehicles_own_axes_with_nothing_else_set() {
    let port = free_udp_port();
    let (backend, vehicle) = connected(quick(port), port, SIMULATOR).await;

    backend.set_velocity(None, 2.0, -1.0, 0.5).await.unwrap();
    let target = wait_for(Duration::from_secs(2), || async {
        vehicle
            .received()
            .into_iter()
            .find_map(|(_, msg)| match msg {
                ap::MavMessage::SET_POSITION_TARGET_LOCAL_NED(target) => Some(target),
                _ => None,
            })
    })
    .await;
    assert_eq!((target.vx, target.vy, target.vz), (2.0, -1.0, 0.5));
    assert_eq!((target.x, target.y, target.z), (0.0, 0.0, 0.0));
    // Position, acceleration, yaw and yaw rate are all marked as not given.
    assert_eq!(target.type_mask.bits(), 0x0DC7);
    #[allow(deprecated)]
    let body = ap::MavFrame::MAV_FRAME_BODY_OFFSET_NED;
    assert_eq!(target.coordinate_frame, body);
    assert_eq!((target.target_system, target.target_component), (1, 1));
}

#[tokio::test(flavor = "multi_thread")]
async fn two_vehicles_sharing_a_system_id_are_never_mixed_up() {
    let (sim_port, real_port) = (free_udp_port(), free_udp_port());
    let (backend, simulator) = connected(quick(sim_port), sim_port, SIMULATOR).await;
    // Real hardware with the same default system ID appears on a second link.
    backend
        .connect(&format!("udpin:127.0.0.1:{real_port}"))
        .await
        .unwrap();
    let real = FakeVehicle::start(real_port, PLAIN).await;
    wait_for(Duration::from_secs(5), || async {
        (backend
            .links()
            .await
            .iter()
            .filter(|l| l.vehicles == [1])
            .count()
            == 2)
            .then_some(())
    })
    .await;

    // Heartbeats from the two alternate, so "heard last" changes every moment.
    for _ in 0..20 {
        backend.set_armed(None, true).await.unwrap();
        tokio::time::sleep(Duration::from_millis(30)).await;
    }
    assert_eq!(simulator.commands().len(), 20);
    assert!(real.commands().is_empty());
    assert_eq!(backend.vehicles().await.len(), 1);
    assert_eq!(backend.vehicles().await[0].link_id, 1);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_vehicle_that_replaces_a_simulator_is_asked_again() {
    let port = free_udp_port();
    let short_lived = MavlinkOptions {
        simulator_check_lifetime: Duration::from_millis(300),
        ..quick(port)
    };
    let (backend, simulator) = connected(short_lived, port, SIMULATOR).await;
    assert!(backend.is_simulator(None).await.unwrap());

    // The simulator goes and real hardware with the same system ID takes its place.
    drop(simulator);
    let real = FakeVehicle::start(port, PLAIN).await;
    tokio::time::sleep(Duration::from_millis(400)).await;
    assert!(backend.set_armed(None, true).await.is_err());
    assert!(real.commands().is_empty());
}
