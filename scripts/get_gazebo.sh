#!/bin/sh
# Prepare the Gazebo simulation: build ArduPilot's plugin and write the terrain.
# Needs the packages listed in sim/README.md, and scripts/get_sitl.sh to have run.
set -eu
COMMIT=08b6199d7bfd16a984ed91b5bfb494533ad2720b
cd "$(dirname "$0")/.."
PLUGIN=.sitl/ardupilot_gazebo
[ -d "$PLUGIN" ] || git clone -q https://github.com/ArduPilot/ardupilot_gazebo "$PLUGIN"
git -C "$PLUGIN" checkout -q "$COMMIT"
GZ_VERSION=harmonic cmake -S "$PLUGIN" -B "$PLUGIN/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build "$PLUGIN/build" -j4
/usr/bin/python3 sim/terrain.py .sitl/gazebo/hills/terrain.obj
echo "ready: start it with scripts/gazebo.sh"
