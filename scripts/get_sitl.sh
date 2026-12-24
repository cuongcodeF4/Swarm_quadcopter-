#!/bin/sh
# Download the ArduPilot Copter simulator used by tests/sitl (Linux x86_64, about 7 MB).
set -eu
VERSION=4.7.3
DIR="$(dirname "$0")/../.sitl"
mkdir -p "$DIR"
curl -fsSL -o "$DIR/arducopter" "https://firmware.ardupilot.org/Copter/stable-$VERSION/SITL_x86_64_linux_gnu/arducopter"
curl -fsSL -o "$DIR/copter.parm" "https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-$VERSION/Tools/autotest/default_params/copter.parm"
chmod +x "$DIR/arducopter"
echo "ArduPilot SITL $VERSION is in $DIR"
