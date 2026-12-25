"""Record the simulated LiDAR during a flight and compare the map with the real ground.

    /usr/bin/python3 sim/lidar_map.py sim/survey.toml map.ply      (Ctrl+C after landing)

Points are placed with the drone's exact position from Gazebo. The error printed here is
therefore only the simulated LiDAR's own. A real map also has GNSS, attitude and timing errors.
"""

import argparse
import math
import pathlib
import sys
import threading
import time
import tomllib
import xml.etree.ElementTree as ElementTree

import numpy as np
import terrain

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "src"))
from swarm_survey.geometry import LocalFrame  # noqa: E402

MODEL = pathlib.Path(__file__).parent / "models/lidar_drone/model.sdf"
MIN_RANGE_M = 1.0  # closer points are the drone itself


def rotation(quaternion):
    w, x, y, z = quaternion
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def read_mount():
    """Position and rotation of the LiDAR on the drone, from the drone model."""
    pose = ElementTree.parse(MODEL).find(".//link[@name='lidar_link']/pose").text
    x, y, z, roll, pitch, yaw = map(float, pose.split())
    cr, sr, cp, sp, cy, sy = (f(a) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    about_x = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    about_y = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    about_z = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return np.array([x, y, z]), about_z @ about_y @ about_x


def place(points, scan_time, track, mount):
    """LiDAR points to world coordinates, using the drone pose at the time of the scan."""
    times, positions, quaternions = track
    i = int(np.clip(np.searchsorted(times, scan_time), 1, len(times) - 1))
    t = (scan_time - times[i - 1]) / (times[i] - times[i - 1])
    before, after = quaternions[i - 1], quaternions[i]
    if before @ after < 0:
        after = -after
    quaternion = (1 - t) * before + t * after
    quaternion /= np.linalg.norm(quaternion)
    position = (1 - t) * positions[i - 1] + t * positions[i]
    offset, mount_rotation = mount
    return (points @ mount_rotation.T + offset) @ rotation(quaternion).T + position


def compare(points, area):
    """Height error against the real ground, and the share of 1 m cells in the area that were hit."""
    corners = np.array(area)
    following = np.roll(corners, -1, axis=0)
    if np.sum(corners[:, 0] * following[:, 1] - corners[:, 1] * following[:, 0]) < 0:
        corners = corners[::-1]  # make the corners go counter-clockwise
    edges = np.roll(corners, -1, axis=0) - corners

    def inside(xy):
        offset = xy[:, None, :] - corners
        return np.all(edges[:, 0] * offset[..., 1] - edges[:, 1] * offset[..., 0] >= 0, axis=1)

    low, high = np.floor(corners.min(axis=0)), np.ceil(corners.max(axis=0))
    boxed = points[np.all((points[:, :2] >= low) & (points[:, :2] < high), axis=1)]
    if not len(boxed):
        sys.exit("error: no point lies in the survey area; record until the drone has landed")
    error = boxed[:, 2] - terrain.height(boxed[:, 0], boxed[:, 1])

    shape = tuple((high - low).astype(int))
    cells = (boxed[:, :2] - low).astype(int)
    hits = np.bincount(np.ravel_multi_index(cells.T, shape), minlength=shape[0] * shape[1])
    centres = np.stack(np.unravel_index(np.arange(hits.size), shape), axis=1) + low + 0.5
    hits = hits[inside(centres)]
    return {
        "coverage": np.mean(hits > 0),
        "points_per_m2": np.median(hits),
        "mean_m": np.mean(error),
        "rms_m": np.sqrt(np.mean(error**2)),
        "p95_m": np.percentile(np.abs(error), 95),
    }


def write_ply(path, points):
    with open(path, "wb") as file:
        file.write(
            f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\n"
            "property float x\nproperty float y\nproperty float z\nend_header\n".encode()
        )
        file.write(points.astype("<f4").tobytes())


def record():
    """Collect scans and drone poses until Ctrl+C."""
    from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    scans, poses, lock = [], [], threading.Lock()

    def seconds(header):
        return header.stamp.sec + header.stamp.nsec * 1e-9

    def on_scan(message):
        raw = np.frombuffer(message.data, np.uint8).reshape(-1, message.point_step)
        offsets = {field.name: field.offset for field in message.field}
        xyz = np.column_stack(
            [raw[:, offsets[axis]:offsets[axis] + 4].copy().view("<f4") for axis in "xyz"]
        )
        distance = np.linalg.norm(xyz, axis=1)
        with lock:
            scans.append((seconds(message.header), xyz[np.isfinite(distance) & (distance > MIN_RANGE_M)]))

    def on_pose(message):
        for pose in message.pose:
            if pose.name == "lidar_drone":
                p, q = pose.position, pose.orientation
                with lock:
                    poses.append((seconds(message.header), p.x, p.y, p.z, q.w, q.x, q.y, q.z))

    node = Node()
    node.subscribe(PointCloudPacked, "/lidar/points", on_scan)
    node.subscribe(Pose_V, "/world/hills/dynamic_pose/info", on_pose)
    print("recording; press Ctrl+C after landing", flush=True)
    try:
        while True:
            time.sleep(5)
            with lock:
                print(f"{len(scans)} scans, {sum(len(s) for _, s in scans)} points", flush=True)
    except KeyboardInterrupt:
        pass
    with lock:
        return list(scans), np.array(poses)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("survey", help="survey file, e.g. sim/survey.toml")
    parser.add_argument("output", help="point cloud to write, e.g. map.ply")
    args = parser.parse_args()
    with open(args.survey, "rb") as file:
        survey = tomllib.load(file)
    frame = LocalFrame(*survey["launch"])

    scans, poses = record()
    if len(poses) < 2:
        sys.exit("error: no data from Gazebo; is scripts/gazebo.sh running?")
    poses = poses[np.unique(poses[:, 0], return_index=True)[1]]
    track = poses[:, 0], poses[:, 1:4], poses[:, 4:]
    mount = read_mount()
    placed = [place(xyz, t, track, mount) for t, xyz in scans if track[0][0] <= t <= track[0][-1]]
    if not any(len(points) for points in placed):
        sys.exit("error: no LiDAR points were recorded")
    points = np.vstack(placed)
    write_ply(args.output, points)
    result = compare(points, [frame.to_xy(*corner) for corner in survey["area"]])
    print(
        f"{len(points)} points written to {args.output}\n"
        f"area covered: {result['coverage']:.1%} of 1 m cells, median {result['points_per_m2']:.0f} points per cell\n"
        f"height error: mean {result['mean_m'] * 100:.1f} cm, RMS {result['rms_m'] * 100:.1f} cm, "
        f"95% below {result['p95_m'] * 100:.1f} cm"
    )


if __name__ == "__main__":
    main()
