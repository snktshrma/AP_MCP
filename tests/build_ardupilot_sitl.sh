#!/usr/bin/env bash
# Builds ArduCopter SITL. Usage: tests/build_ardupilot_sitl.sh [DIR]

set -euo pipefail

repo_root=$(cd "$(dirname "$0")/.." && pwd)
ardupilot=${1:-"$repo_root/target/ardupilot"}

if [[ ! -x "$ardupilot/waf" ]]; then
    echo "ArduPilot checkout not found at $ardupilot" >&2
    echo "Run tests/clone_ardupilot.sh '$ardupilot' first." >&2
    exit 1
fi

if [[ -f "$HOME/venv-ardupilot/bin/activate" ]]; then
    # shellcheck disable=SC1091
    source "$HOME/venv-ardupilot/bin/activate"
fi

cd "$ardupilot"
./waf configure --board sitl
./waf copter
