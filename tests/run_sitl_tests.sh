#!/usr/bin/env bash
# Runs the quick tests, then the tests that need ArduCopter SITL. Usage: tests/run_sitl_tests.sh [DIR]
# Each simulated vehicle logs to target/tmp/sitl/<test>/arducopter.log.

set -euo pipefail

repo_root=$(cd "$(dirname "$0")/.." && pwd)
ardupilot=${1:-"$repo_root/target/ardupilot"}
binary="$ardupilot/build/sitl/bin/arducopter"

if [[ ! -x "$binary" ]]; then
    echo "ArduCopter SITL not found at $binary" >&2
    echo "Run tests/build_ardupilot_sitl.sh '$ardupilot' first." >&2
    exit 1
fi

cd "$repo_root"
# Quick tests first: unit tests, then the backend against a pretend vehicle.
cargo test --workspace --all-features
# Then the same behaviour against real ArduPilot.
AP_MCP_SITL_BIN="$binary" cargo test -p ap_mcp --test sitl -- --ignored
