# 3D simulation with LiDAR

One ArduPilot drone with a LiDAR flies over known hills in Gazebo. The flight uses the same
`swarm-survey` commands as a real drone. The recorded map is compared with the real shape of the hills.

## Install once (Ubuntu 24.04)

```bash
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update
sudo apt install gz-harmonic rapidjson-dev libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav gstreamer1.0-gl cmake

./scripts/get_sitl.sh      # ArduPilot simulator
./scripts/get_gazebo.sh    # ArduPilot plugin for Gazebo, and the terrain
```

## Fly

Open QGroundControl first if you also want the 2D map. Then use three terminals, in the project folder:

```bash
./scripts/gazebo.sh                                          # 1: the 3D world and the drone
/usr/bin/python3 sim/lidar_map.py sim/survey.toml map.ply    # 2: record; Ctrl+C after landing
.venv/bin/swarm-survey fly sim/survey.toml sim/fleet.toml    # 3: upload and fly
```

Close any other Gazebo window first. To see the LiDAR rays, press the refresh button in the
"Visualize lidar" panel and choose `/lidar`.

A complete flight covered the whole area with a height error of about 6 cm RMS. The LiDAR noise is
2 cm; the rest comes from Gazebo, which rounds each ray direction to about 0.2 degrees.

`map.ply` opens in CloudCompare or MeshLab. The recorder needs the system Python, because Gazebo's
Python package is installed there.

## What it does not show

- **Map accuracy of the real system.** Points are placed with the drone's exact position from the
  simulator. GNSS, attitude and timing errors are missing.
- **The Mid-360's own scan pattern**, angle noise, and movement of the drone during a scan.
- **How the X650 flies.** The model is ArduPilot's smaller Iris. Do not tune the X650 with it.

The LiDAR is mounted with its scan axis forward, so that it also sees the ground straight below.
Change the `lidar_link` pose in `models/lidar_drone/model.sdf` to try another mounting.
