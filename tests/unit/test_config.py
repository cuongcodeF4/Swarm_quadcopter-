import pathlib

import pytest

from swarm_survey.config import ConfigError, load_fleet, load_survey

CONFIG = pathlib.Path(__file__).parents[2] / "config"


def edited(tmp_path, source, old, new):
    text = (CONFIG / source).read_text()
    assert text.count(old) == 1
    path = tmp_path / source
    path.write_text(text.replace(old, new))
    return path


def test_shipped_examples_load():
    survey = load_survey(CONFIG / "survey.example.toml")
    assert survey.altitude_m == 25.0 and len(survey.area) == 4
    (drone,) = load_fleet(CONFIG / "fleet.toml")
    assert drone.id == 1 and drone.battery_low_volt == 21.6


@pytest.mark.parametrize(
    "old, new, message",
    [
        ("speed_mps = 5.0", "speed_mps = 0", "speed_mps"),
        ("speed_mps = 5.0", "", "speed_mps"),
        ("speed_mps = 5.0", "speed_mps = 5.0\nspede = 1", "spede"),
        ("speed_mps = 5.0", "speed_mps = 50", "speed_mps"),
        ("altitude_m = 25.0\n", "altitude_m = 2.5\n", "altitude_m"),
        ("line_spacing_m = 25.0", "line_spacing_m = 0.25", "line_spacing_m"),
        ("line_spacing_m = 25.0", "line_spacing_m = 250", "line_spacing_m"),
        ("max_flight_min = 15.0", "max_flight_min = inf", "max_flight_min"),
        ("    [21.0058, 105.8420],\n", "    [21.0045, 105.8405],\n", "convex"),
        ("    [21.0058, 105.8420],\n    [21.0058, 105.8400],\n", "", "corners"),
        ("launch = [21.0037, 105.8410]", "launch = [105.8410, 21.0037]", "latitude"),
        ("launch = [21.0037, 105.8410]", "launch = 21.0037", "latitude, longitude"),
        ("launch = [21.0037, 105.8410]", "launch = [21.0037]", "latitude, longitude"),
        ("    [21.0040, 105.8400],\n", "    [21.0040, \"105.8400\"],\n", "latitude, longitude"),
        ("speed_mps = 5.0", 'speed_mps = "5"', "speed_mps must be a number"),
        ("speed_mps = 5.0", "speed_mps = true", "speed_mps must be a number"),
        ("    [21.0058, 105.8400],\n", "    [21.0058, 105.8400],\n    [21.0040, 105.8400],\n", "repeat a corner"),
    ],
)
def test_bad_survey_is_refused(tmp_path, old, new, message):
    with pytest.raises(ConfigError, match=message):
        load_survey(edited(tmp_path, "survey.example.toml", old, new))


@pytest.mark.parametrize(
    "old, new, message",
    [
        ("id = 1 ", 'id = "1" ', "id must be a whole number"),
        ("id = 1 ", "id = 1.5 ", "id must be a whole number"),
        ("battery_low_volt = 21.6", 'battery_low_volt = "21.6"', "battery_low_volt must be a number"),
        ("[[drones]]\nid", "[drones]\nid", "no \\[\\[drones\\]\\] listed"),
        ("[[drones]]\nid", "speed = 5\n[[drones]]\nid", "unknown setting speed"),
    ],
)
def test_wrong_kinds_of_values_in_the_fleet_are_refused(tmp_path, old, new, message):
    with pytest.raises(ConfigError, match=message):
        load_fleet(edited(tmp_path, "fleet.toml", old, new))


def test_two_drones_on_one_connection_are_refused(tmp_path):
    text = (CONFIG / "fleet.toml").read_text()
    path = tmp_path / "fleet.toml"
    path.write_text(text + text.replace("id = 1 ", "id = 2 "))
    with pytest.raises(ConfigError, match="same connection"):
        load_fleet(path)


def test_a_file_in_another_encoding_is_refused(tmp_path):
    path = tmp_path / "survey.toml"
    path.write_bytes('name = "đo"'.encode("cp1258"))
    with pytest.raises(ConfigError, match="survey.toml"):
        load_survey(path)


def test_bad_fleet_is_refused(tmp_path):
    text = (CONFIG / "fleet.toml").read_text()
    path = tmp_path / "fleet.toml"
    path.write_text(text + text)
    with pytest.raises(ConfigError, match="same id"):
        load_fleet(path)
    path.write_text(text.replace("battery_low_volt = 21.6", "battery_low_volt = 20.0"))
    with pytest.raises(ConfigError, match="battery"):
        load_fleet(path)
    path.write_text(text.replace("battery_takeoff_volt = 24.0", "battery_takeoff_volt = 4.0"))  # per cell
    with pytest.raises(ConfigError, match="battery_takeoff_volt must be above battery_low_volt"):
        load_fleet(path)
    path.write_text(text.replace("id = 1 ", "id = 255 "))
    with pytest.raises(ConfigError, match="id"):
        load_fleet(path)
