"""The parts of the Gazebo simulation that turn LiDAR measurements into a checked map."""

import math
import pathlib

import lidar_map
import numpy as np
import pytest
import terrain


def test_launch_area_is_flat_and_hills_stay_below_the_survey_height():
    x, y = np.meshgrid(np.arange(-150, 151), np.arange(-50, 251))
    height = terrain.height(x, y)
    assert np.all(height[np.hypot(x, y) < 8] == 0)
    assert 5 < height.max() < 15
    assert height.min() < -2


def test_mesh_matches_the_height_function(tmp_path):
    path = tmp_path / "terrain.obj"
    terrain.write_obj(path)
    lines = path.read_text().splitlines()
    corners = np.array([line.split()[1:] for line in lines if line.startswith("v ")], float)
    faces = [line.split()[1:] for line in lines if line.startswith("f ")]
    faces = np.array([[int(corner.split("/")[0]) for corner in face] for face in faces]) - 1

    centres = corners[faces].mean(axis=1)
    np.testing.assert_allclose(centres[:, 2], terrain.height(centres[:, 0], centres[:, 1]), atol=0.01)
    a, b, c = (corners[faces[:, i]] for i in range(3))
    assert np.all(np.cross(b - a, c - a)[:, 2] > 0)  # seen from above


def test_points_are_placed_with_the_pose_at_the_moment_of_the_scan():
    # The drone moves east at 10 m/s and turns left from east to north within one second.
    times = np.array([0.0, 1.0])
    positions = np.array([[0.0, 0.0, 20.0], [10.0, 0.0, 20.0]])
    half = math.sqrt(0.5)
    quaternions = np.array([[1.0, 0.0, 0.0, 0.0], [half, 0.0, 0.0, half]])  # w x y z

    # At 0.5 s: 5 m east, heading 45 degrees. A point 1.5 m ahead of the LiDAR, which is
    # mounted 0.5 m ahead of the drone's centre and 0.1 m below it.
    mount = np.array([0.5, 0.0, -0.1]), np.eye(3)
    placed = lidar_map.place(np.array([[1.5, 0.0, 0.0]]), 0.5, (times, positions, quaternions), mount)
    np.testing.assert_allclose(placed, [[5 + math.sqrt(2), math.sqrt(2), 19.9]], atol=1e-9)


def test_quaternion_sign_does_not_matter():
    times = np.array([0.0, 1.0])
    positions = np.zeros((2, 3))
    quaternions = np.array([[1.0, 0.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0]])  # the same attitude
    point = np.array([[1.0, 2.0, 3.0]])
    placed = lidar_map.place(point, 0.5, (times, positions, quaternions), (np.zeros(3), np.eye(3)))
    np.testing.assert_allclose(placed, point)


def test_mount_is_read_from_the_drone_model():
    # The scan axis (sensor z) points forward, so the full circle sweeps across the flight line.
    offset, rotation = lidar_map.read_mount()
    assert offset[2] < 0
    np.testing.assert_allclose(rotation @ [0, 0, 1], [1, 0, 0], atol=1e-6)
    np.testing.assert_allclose(rotation @ [1, 0, 0], [0, 0, -1], atol=1e-6)


def test_report_measures_height_error_and_coverage():
    area = [(-10, 40), (10, 40), (10, 60), (-10, 60)]
    x, y = np.meshgrid(np.arange(-9.5, 0, 1), np.arange(40.5, 60, 1))  # only the west half
    x, y = x.ravel(), y.ravel()
    points = np.column_stack([x, y, terrain.height(x, y) + 0.1])
    result = lidar_map.compare(points, area)
    assert math.isclose(result["mean_m"], 0.1, abs_tol=1e-9)
    assert math.isclose(result["rms_m"], 0.1, abs_tol=1e-9)
    assert math.isclose(result["coverage"], 0.5)


@pytest.mark.parametrize(
    "scans, message",
    [([], "no LiDAR points"), ([(0.5, np.array([[500.0, 0.0, 0.0]]))], "no point lies in the survey area")],
)
def test_a_recording_without_a_map_is_explained(monkeypatch, tmp_path, scans, message):
    poses = np.array([[0.0, 0, 0, 20, 1, 0, 0, 0], [1.0, 0, 0, 20, 1, 0, 0, 0]])  # time, x y z, w x y z
    survey = pathlib.Path(lidar_map.__file__).parent / "survey.toml"
    monkeypatch.setattr(lidar_map, "record", lambda: (scans, poses))
    monkeypatch.setattr("sys.argv", ["lidar_map.py", str(survey), str(tmp_path / "map.ply")])
    with pytest.raises(SystemExit, match=message):
        lidar_map.main()


def test_ply_file_holds_every_point(tmp_path):
    points = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]], np.float32)
    path = tmp_path / "map.ply"
    lidar_map.write_ply(path, points)
    header, _, body = path.read_bytes().partition(b"end_header\n")
    assert b"element vertex 2\n" in header
    np.testing.assert_array_equal(np.frombuffer(body, "<f4").reshape(-1, 3), points)
