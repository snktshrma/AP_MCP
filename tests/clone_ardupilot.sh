#!/usr/bin/env bash
# Clones ArduPilot for the SITL tests. Usage: tests/clone_ardupilot.sh [DIR]
# ARDUPILOT_REPOSITORY and ARDUPILOT_REF choose a fork or branch.

set -euo pipefail

repo_root=$(cd "$(dirname "$0")/.." && pwd)
destination=${1:-"$repo_root/target/ardupilot"}
repository=${ARDUPILOT_REPOSITORY:-https://github.com/ArduPilot/ardupilot.git}
ref=${ARDUPILOT_REF:-master}

if [[ -e "$destination" ]]; then
    if [[ ! -d "$destination/.git" ]]; then
        echo "$destination exists but is not an ArduPilot Git checkout" >&2
        exit 1
    fi
    echo "Reusing ArduPilot checkout at $destination"
else
    mkdir -p "$(dirname "$destination")"
    git clone --depth 1 --branch "$ref" --recurse-submodules --shallow-submodules \
        "$repository" "$destination"
fi

printf 'ArduPilot revision: '
git -C "$destination" show -s --format='%H %D'
