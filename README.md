# AP_MCP

**Talk to an [ArduPilot](https://ardupilot.org) vehicle through an AI assistant.**

AP_MCP is a [Model Context Protocol](https://modelcontextprotocol.io) (MCP) server. It connects
an assistant such as Claude to a vehicle over MAVLink, so you can ask in plain words:

- "What state is the drone in? Is it safe to arm?"
- "Take off to 10 metres, fly a 20 metre square and come home."
- "Which parameter turns off the arming checks? Set it."
- "Upload a mission with these three waypoints and start it."

It is one executable with no runtime to install, for Windows, macOS and Linux.

> **Early preview.** By default the assistant has full access: it can arm, fly and configure any
> vehicle it is connected to, real or simulated. Try it on a simulator first, and read
> [Safety](#safety) before connecting a real vehicle. Flight tools are tested on Copter only.

## Contents

- [Quick start](#quick-start)
- [Install](#install)
- [Connect to a vehicle](#connect-to-a-vehicle)
- [Add it to your assistant](#add-it-to-your-assistant)
- [What it can do](#what-it-can-do)
- [Options](#options)
- [Safety](#safety)
- [Troubleshooting](#troubleshooting)
- [Development](#development)

## Quick start

1. **Get the executable**: [download or build it](#install).
2. **Start a vehicle.** For a first try use a simulator: Mission Planner's Simulation tab, or
   `sim_vehicle.py -v Copter`.
3. **Add the server to your assistant** with the vehicle's address. For a simulator on the same
   computer that is usually `tcpout:127.0.0.1:5762`. For example, in Claude Code:

   ```
   claude mcp add ardupilot -- /full/path/to/ap_mcp --connection tcpout:127.0.0.1:5762
   ```

   Other assistants are covered [below](#add-it-to-your-assistant).
4. **Ask**: "What state is the vehicle in?", then "take off to 10 metres".

## Install

### Download

| What | Where |
|---|---|
| A tagged release | The repository's Releases page: the executable and a Claude Desktop bundle (`.mcpb`) for each system |
| The latest build | The artifacts of any pull request's **Release** workflow run |
| A ready-made bundle | [`mcpb/bundles/`](mcpb/bundles) in this repository; built at the last release, so it can be older than the code beside it |

### Build from source

Install Rust with [rustup](https://rustup.rs), then run this in the folder holding this README:

```
cargo build --release
```

The executable is `target/release/ap_mcp` (`ap_mcp.exe` on Windows).

| System | Needed first |
|---|---|
| Linux | `sudo apt-get install libudev-dev pkg-config` (for serial ports) |
| Windows | The Visual Studio C++ build tools, which rustup offers to install; accept |
| macOS | `xcode-select --install` |

To make a Claude Desktop bundle from what you built:

```
python3 mcpb/pack.py
```

On Windows that is `python mcpb\pack.py`. It asks nothing and writes
`target/ap_mcp-<system>.mcpb`.

## Connect to a vehicle

You give the server one MAVLink address, with `--connection` or the `AP_MCP_CONNECTION`
environment variable. More can be added while it runs.

| Vehicle is reached by | Address |
|---|---|
| A simulator on this computer | `tcpout:127.0.0.1:5762` |
| UDP sent to this computer (the default) | `udpin:0.0.0.0:14550` |
| UDP, we send first | `udpout:192.168.1.10:14550` |
| TCP | `tcpout:<ip>:<port>` |
| USB or telemetry radio, Linux | `serial:/dev/ttyACM0:115200` |
| USB or telemetry radio, Windows | `serial:COM5:115200` |

**Simulator.** A simulator offers several ports. Port 5760 is the first and is normally taken by
the ground station (Mission Planner's Simulation tab uses it, as does MAVProxy), so give
`ap_mcp` the second, 5762. `sim_vehicle.py` also sends UDP to port 14550, which the default
address listens on.

**Alongside Mission Planner on a real vehicle.** Keep Mission Planner connected and forward
MAVLink from it: press Ctrl-F, choose "MAVLink", select "UDP Client" and send to
`127.0.0.1:14550`. Then use the default address.

**No vehicle yet?** The server starts anyway. Until a vehicle is heard, every tool answers with
the address it is waiting on, or why that address could not be opened.

## Add it to your assistant

The assistant's application (the "host") starts `ap_mcp` itself. You tell it where the
executable is and which address to use. Tested so far with Claude Code and Claude Desktop on
Linux.

Every host below uses this same entry, which is also in
[`examples/mcp_servers.json`](examples/mcp_servers.json):

```json
{
  "mcpServers": {
    "ardupilot": {
      "command": "/full/path/to/ap_mcp",
      "args": ["--connection", "tcpout:127.0.0.1:5762"]
    }
  }
}
```

On Windows, `command` is the full path to `ap_mcp.exe` with each backslash doubled.

<details>
<summary><b>Claude Code</b></summary>

Either run:

```
claude mcp add ardupilot -- /full/path/to/ap_mcp --connection tcpout:127.0.0.1:5762
```

or save the entry above as `.mcp.json` at the top of your project. Start `claude`; `/mcp` shows
whether the server is connected.

</details>

<details>
<summary><b>Claude Desktop</b></summary>

**With the config file (all systems).** Add the `ardupilot` entry under `mcpServers` in
`claude_desktop_config.json`, keeping anything already in the file:

| System | File |
|---|---|
| Linux | `~/.config/Claude/claude_desktop_config.json` |
| macOS | `~/Library/Application Support/Claude/claude_desktop_config.json` |
| Windows | `%APPDATA%\Claude\claude_desktop_config.json` |

Then quit Claude Desktop completely, not just its window, and start it again.

**With the bundle (Windows and macOS).** Open Settings, Extensions, and install
`ap_mcp-win32.mcpb` or `ap_mcp-darwin.mcpb`. The executable is inside the bundle and the install
dialog asks for the MAVLink address. Claude Desktop on Linux has no Extensions page, so use the
config file there.

</details>

<details>
<summary><b>Cursor and other hosts</b></summary>

Cursor reads the same entry from `.cursor/mcp.json`. Any host that takes an `mcpServers` entry,
or that can start a program and speak MCP over its input and output, can use the server. Hosts
that can only reach a server over the network are not supported yet.

</details>

## What it can do

The server offers 33 tools. Every tool takes an optional `system_id`, needed only when more than
one vehicle is connected. Tools that change the vehicle report the state measured afterwards,
and movement tools wait for the vehicle to arrive.

**Look**

| Tool | What it does |
|---|---|
| `get_vehicle_state` | Firmware version, mode, armed and flying flags, position, attitude, battery, GPS, and how old each reading is |
| `get_health_summary` | Pre-arm result, faulty sensors, failsafe, GPS fix and recent warnings in one call |
| `get_status_messages` | The vehicle's recent text messages, such as pre-arm failures |
| `wait_until` | Wait for the vehicle to be armed or disarmed, flying or landed, in a mode or at a height |

**Fly**

| Tool | What it does |
|---|---|
| `arm`, `disarm` | Arm or disarm; the vehicle's own checks decide |
| `arm_and_takeoff`, `takeoff` | Take off to a height |
| `goto` | Fly to a latitude and longitude |
| `move_relative` | Fly a distance forward, right or up from where the vehicle is |
| `move_velocity` | Fly at a velocity for up to 30 seconds, then stop |
| `set_yaw`, `set_speed`, `set_mode` | Turn, set ground speed, change to any mode |
| `hold`, `land`, `return_to_launch` | Stop, land or come home |
| `force_arm`, `force_disarm` | Arm past the pre-arm checks, or stop the motors at once even in flight |

**Missions**

| Tool | What it does |
|---|---|
| `get_mission` | Download the stored mission |
| `set_mission`, `clear_mission` | Replace or remove it. Any mission command can be used, by name or MAV_CMD number |
| `start_mission` | Start it from the ground or in flight, arming first if needed |
| `set_current_mission_item` | Choose the item the mission continues from |

**Parameters**

| Tool | What it does |
|---|---|
| `get_parameter`, `list_parameters` | One parameter by name, or all of them by prefix |
| `search_parameters` | Find a parameter by what it does, in the documentation for the vehicle's own firmware version |
| `set_parameter` | Change a parameter, checked against its documented range |

**Connections**

| Tool | What it does |
|---|---|
| `list_vehicles`, `list_links`, `list_serial_ports` | What is connected, and what could be |
| `connect`, `disconnect` | Open or close another MAVLink connection while running |

### Direct commands

For things you want done at once, the server offers slash commands. In Claude Code they appear
as `/mcp__ardupilot__rtl` and so on.

| Command | What happens |
|---|---|
| `rtl` | Return to launch |
| `land` | Land where the vehicle is |
| `hold` | Stop and hold position |
| `disarm` | Disarm; the vehicle refuses while flying |
| `force_disarm` | Stop the motors at once, even in flight |
| `force_arm` | Arm past the pre-arm checks |

A direct command still goes through the assistant: it is a fixed instruction to call that one
tool straight away. If the assistant is busy, interrupt it first. Keep a transmitter or ground
station as the real emergency stop.

### Parameter names across firmware versions

ArduPilot renames parameters between releases; `ARMING_CHECK`, for example, became
`ARMING_SKIPCHK`. The server reads the vehicle's firmware version and handles this for the
assistant:

- A vehicle on a stable release is searched in that release's documentation. Any other vehicle,
  such as a development build, is searched in the latest.
- Each search result says whether the connected vehicle has that parameter.
- Asking for a name the vehicle does not have returns the similar names it does have, and says
  which other release documents the name, when that release has been used before.

Documentation is downloaded from autotest.ardupilot.org on first use. A release's documentation
is kept on disk for good; the latest is fetched again after a week.

### Several vehicles and links

- Several vehicles on one link are told apart by system ID. Telemetry radios, companion
  computers, gimbals, cameras and ground stations on the same link are ignored.
- More links can be opened and closed while running, with `connect` and `disconnect`.
- If two vehicles on different links use the same system ID, the one on the lowest-numbered
  link is used.

## Options

Run `ap_mcp --help` for the full text. In a host's config, each goes in `args`.

| Option | Default | Meaning |
|---|---|---|
| `--connection <address>` | `udpin:0.0.0.0:14550` | Where the vehicle is. Also `AP_MCP_CONNECTION` |
| `--profile <flight\|readonly>` | `flight` | `readonly` offers only tools that cannot change the vehicle |
| `--simulators-only` | off | Refuse to change a vehicle that is not a simulator |
| `--max-altitude-m <m>` | none | Refuse heights above this |
| `--max-distance-m <m>` | none | Refuse positions further than this from the start point |
| `--max-speed-m-s <m/s>` | none | Refuse speeds above this |
| `--autonomous-modes-only` | off | `set_mode` refuses pilot-flown modes |
| `--protect-parameters` | off | Refuse changes to fence, failsafe, arming-check and similar parameters |
| `--motion-wait-s <s>` | 30 | How long a movement tool waits for the vehicle to arrive |
| `--role <companion\|gcs>` | `companion` | What the server tells the vehicle it is |
| `--source-system <id>` | 250, or 254 as `gcs` | The MAVLink system ID the server sends from |
| `--telemetry-hz <hz>` | 4 | Rate for telemetry the vehicle is not already sending; 0 requests none |
| `--param-docs <file>` | download | Use your own `apm.pdef.json` or `apm.pdef.xml` |
| `--no-param-docs` | off | Download no parameter documentation |
| `--log-level <level>` | `info` | Log detail, written to standard error |

## Safety

The server does what the assistant asks. An assistant can be wrong, and can be talked into
things. On a real vehicle, configure the autopilot's own geofence and failsafes, keep a pilot
with a transmitter ready, and test in a simulator first.

### Always true

- **Known state only.** Movements are worked out from the vehicle's position, so they are
  refused when that position is more than a few seconds old or the heartbeat has stopped.
- **The vehicle decides on arming.** `arm` and `disarm` are sent without the force option, so
  the vehicle's own checks apply and a refusal comes back with its reason. Forcing is a
  separate, plainly named tool: `force_arm` skips the pre-arm checks, and `force_disarm` stops
  the motors even in flight, so a flying vehicle falls.
- **Missions in flight.** A mission cannot be replaced, cleared or re-pointed while the vehicle
  is armed in AUTO.
- **Stopping is never held back.** `hold`, `land` and `return_to_launch` skip every restriction
  below and are marked so that a host need not ask before running them.

### Restrictions you can switch on

Each is applied by the server on every call, whatever the assistant was told.

| Flag | Effect |
|---|---|
| `--profile readonly` | Tools that change a vehicle are not listed and cannot be called |
| `--simulators-only` | Those tools refuse to act on a vehicle that is not a simulator. A simulator is recognised by its `SIM_*` parameters, and is asked again every 30 seconds and whenever it reappears |
| `--max-altitude-m <m>` | Heights above this are refused, never shortened |
| `--max-distance-m <m>` | Positions further than this from where the vehicle's position estimate started are refused |
| `--max-speed-m-s <m/s>` | Speeds above this are refused |
| `--autonomous-modes-only` | `set_mode` selects only modes the autopilot flies by itself (on a Copter: GUIDED, LOITER, BRAKE, LAND, RTL, SMART_RTL, AUTO) |
| `--protect-parameters` | Fence, failsafe, arming-check, avoidance and system-ID parameters (`FENCE_*`, `FS_*`, `*_FS_*`, `ARMING_*`, `AFS_*`, `AVOID_*`, `BRD_SAFETY*`, `THR_FAILSAFE`, `DISARM_DELAY`, the `SYSID` parameters) cannot be changed |

With limits set, every position in an uploaded mission is checked the same way, and
`move_velocity` is refused when flying that long would end outside them and stops early if one
is passed.

<details>
<summary><b>What the server sends to the vehicle without being asked</b></summary>

- Its own heartbeat, once a second. By default it presents itself as a companion computer
  (system ID 250), so a ground station on the same link keeps its role and its failsafe keeps
  working; a companion may not use 255, the ground station's ID. Start it with `--role gcs` to
  present it as a ground station instead (system ID 254, or 255 with `--source-system 255`).
- One request for the firmware version (`MAV_CMD_REQUEST_MESSAGE` for `AUTOPILOT_VERSION`) when
  a vehicle appears, repeated a few times if it goes unanswered.
- Stream requests (`MAV_CMD_SET_MESSAGE_INTERVAL`, 4 Hz) for position, attitude, battery and GPS
  messages, but only for those the vehicle is not already sending two seconds after it is found.
  Messages a ground station has already set up are left at its rates. On a slow telemetry radio
  shared with a ground station, use `--telemetry-hz 0` to send no stream requests at all.

</details>

## Troubleshooting

| What you see | What to check |
|---|---|
| "not connected to a vehicle: no heartbeat heard yet on ..." | The address. For a simulator try `tcpout:127.0.0.1:5762`. `list_links` shows each link and any error |
| "could not open ... Connection refused" or "Address already in use" | Nothing is listening there, or another program holds the port. A simulator's TCP port takes one program at a time |
| The assistant has no ArduPilot tools | The host did not start the server. Check the path in `command`, then restart the host completely. Claude Desktop writes `mcp-server-ardupilot.log` in its `logs` folder; in Claude Code use `/mcp` |
| "several vehicles are connected ...; say which one with system_id" | More than one vehicle is heard. Tell the assistant which system ID you mean |
| "... is not a parameter of this vehicle" | The name belongs to another firmware version. The answer lists similar names; `search_parameters` finds the right one |
| "the vehicle refused arming: ..." | The vehicle's own pre-arm check, with its reason. `get_health_summary` shows what is failing |
| A tool was refused with "the server was started with --..." | A restriction from [Options](#options) is switched on |

To see what the server is doing, add `"--log-level", "debug"` to `args`.

## Development

The workspace has three crates under `crates/`:

| Crate | Holds |
|---|---|
| `ap_mcp_core` | Vehicle state, the backend trait, the restrictions and the tool registry |
| `ap_mcp_mavlink` | The MAVLink backend |
| `ap_mcp` | The tools, the MCP server and the executable |

CI runs these, so run them before pushing:

```
cargo fmt --all --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace --all-features
cargo deny check licenses
```

CI also runs the server against ArduCopter SITL built from ArduPilot `master`. To do the same
on Ubuntu:

```
tests/clone_ardupilot.sh              # shallow clone into target/ardupilot
tests/install_ardupilot_prereqs.sh    # first time only
tests/build_ardupilot_sitl.sh
tests/run_sitl_tests.sh
```

Each script takes another ArduPilot checkout as its first argument, and `ARDUPILOT_REPOSITORY`
or `ARDUPILOT_REF` choose a fork or branch when cloning. With a simulator you have already
built, set `AP_MCP_SITL_BIN` to the `arducopter` binary and run
`cargo test -p ap_mcp --test sitl -- --ignored`. Each simulated vehicle logs to
`target/tmp/sitl/<test>/arducopter.log`.

Changes come in through pull requests. Commit messages follow ArduPilot's style: a prefix naming
the part changed, then what changed, for example `ap_mcp_mavlink: add mission download`.

## Licence

GPL-3.0-or-later. See [LICENSE](LICENSE).
