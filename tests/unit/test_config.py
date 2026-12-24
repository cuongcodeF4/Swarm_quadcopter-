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
        ("    [21.0058, 105.8420],\n", "    [21.0045, 105.8405],\n", "convex"),
        ("    [21.0058, 105.8420],\n    [21.0058, 105.8400],\n", "", "corners"),
        ("launch = [21.0037, 105.8410]", "launch = [105.8410, 21.0037]", "latitude"),
    ],
)
def test_bad_survey_is_refused(tmp_path, old, new, message):
    with pytest.raises(ConfigError, match=message):
        load_survey(edited(tmp_path, "survey.example.toml", old, new))


def test_bad_fleet_is_refused(tmp_path):
    text = (CONFIG / "fleet.toml").read_text()
    path = tmp_path / "fleet.toml"
    path.write_text(text + text)
    with pytest.raises(ConfigError, match="same id"):
        load_fleet(path)
    path.write_text(text.replace("battery_low_volt = 21.6", "battery_low_volt = 20.0"))
    with pytest.raises(ConfigError, match="battery"):
        load_fleet(path)
    path.write_text(text.replace("id = 1 ", "id = 255 "))
    with pytest.raises(ConfigError, match="id"):
        load_fleet(path)
