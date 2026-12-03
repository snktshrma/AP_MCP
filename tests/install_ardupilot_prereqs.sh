#!/usr/bin/env bash
# Installs what ArduPilot needs to build SITL on Ubuntu.
# Usage: tests/install_ardupilot_prereqs.sh [DIR]

set -euo pipefail

repo_root=$(cd "$(dirname "$0")/.." && pwd)
ardupilot=${1:-"$repo_root/target/ardupilot"}
installer="$ardupilot/Tools/environment_install/install-prereqs-ubuntu.sh"

if [[ ! -x "$installer" ]]; then
    echo "ArduPilot prerequisite installer not found at $installer" >&2
    exit 1
fi

# Only native SITL is built: skip the GUI and embedded toolchains.
export DISABLE_MAVNATIVE=True
export DO_AP_STM_ENV=0
export SKIP_AP_EXT_ENV=1
export SKIP_AP_GIT_CHECK=1
export SKIP_AP_GRAPHIC_ENV=1
"$installer" -qy
