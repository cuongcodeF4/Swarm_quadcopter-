#!/bin/sh
# Start Gazebo and one simulated drone; Ctrl+C or closing the window stops both.
# Extra arguments go to Gazebo, e.g. "-s --headless-rendering" to run without a window.
set -eu
cd "$(dirname "$0")/.."
ROOT=$PWD
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ROOT/.sitl/ardupilot_gazebo/build"
export GZ_SIM_RESOURCE_PATH="$ROOT/sim/models:$ROOT/.sitl/ardupilot_gazebo/models:$ROOT/.sitl/gazebo"
mkdir -p .sitl/gazebo/drone1

(cd .sitl/gazebo/drone1 && exec ../../arducopter --model JSON --wipe \
    --home 10.7994,106.6411,10,0 \
    --defaults "../../copter.parm,$ROOT/sim/drone.parm" \
    --serial1 udpclient:127.0.0.1:14550 >sitl.log 2>&1) &
DRONE=$!
CAMERA=
# KILL, because ArduPilot ignores a normal stop while it waits for a closed Gazebo.
trap 'kill -KILL $DRONE $CAMERA 2>/dev/null; wait $DRONE 2>/dev/null || true' EXIT
trap 'exit 130' INT TERM
sleep 1
if ! kill -0 $DRONE 2>/dev/null; then
    echo "error: the simulated drone did not start:" >&2
    tail -n 3 .sitl/gazebo/drone1/sitl.log >&2
    exit 1
fi

# Let the camera follow the drone, as soon as the window is ready.
until timeout 3 gz topic -e -n 1 -t /gui/currently_tracked 2>/dev/null | grep -q lidar_drone; do
    gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW_LOOK_AT,
        follow_target: {name: "lidar_drone"}, track_target: {name: "lidar_drone"},
        follow_offset: {x: -4, y: -2, z: 1.5}, follow_pgain: 1, track_pgain: 1' 2>/dev/null
    sleep 1
done &
CAMERA=$!
gz sim -r --gui-config "$ROOT/sim/gui.config" "$@" sim/worlds/hills.sdf
