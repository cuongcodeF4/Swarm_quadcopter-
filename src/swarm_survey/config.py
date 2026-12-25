"""Load and check the survey and fleet files."""

import math
import tomllib
from dataclasses import dataclass, fields

from .geometry import LocalFrame, is_convex


KINDS = {str: ("text", (str,)), int: ("a whole number", (int,)), float: ("a number", (int, float))}


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Survey:
    name: str
    area: list
    launch: tuple
    altitude_m: float
    speed_mps: float
    line_spacing_m: float
    max_altitude_m: float
    max_flight_min: float


@dataclass(frozen=True)
class Drone:
    id: int
    connection: str
    baud: int
    battery_takeoff_volt: float
    battery_low_volt: float
    battery_critical_volt: float


def load_survey(path):
    survey = _build(Survey, _read(path), path)
    for name in ("altitude_m", "speed_mps", "line_spacing_m", "max_altitude_m", "max_flight_min"):
        if not 0 < getattr(survey, name) < math.inf:
            raise ConfigError(f"{path}: {name} must be a finite number greater than 0")
    # Wide limits, to catch typing mistakes such as 2.5 instead of 25.
    if survey.altitude_m < 5:
        raise ConfigError(f"{path}: altitude_m must be at least 5")
    if survey.speed_mps > 20:
        raise ConfigError(f"{path}: speed_mps must be at most 20")
    if not 1 <= survey.line_spacing_m <= 200:
        raise ConfigError(f"{path}: line_spacing_m must be 1 to 200")
    if not isinstance(survey.area, list) or not all(map(_is_point, [*survey.area, survey.launch])):
        raise ConfigError(f"{path}: launch and each corner of area must be [latitude, longitude]")
    if len(survey.area) < 3:
        raise ConfigError(f"{path}: area needs at least 3 corners")
    for lat, lon in [*survey.area, survey.launch]:
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ConfigError(f"{path}: [{lat}, {lon}] is not [latitude, longitude]")
    frame = LocalFrame(*survey.launch)
    if not is_convex([frame.to_xy(*corner) for corner in survey.area]):
        raise ConfigError(
            f"{path}: area must be convex, with corners in order around the edge; "
            "do not repeat a corner or put three in a straight line"
        )
    return survey


def load_fleet(path):
    data = _read(path)
    if unknown := data.keys() - {"drones"}:
        raise ConfigError(f"{path}: unknown setting {', '.join(sorted(unknown))}")
    entries = data.get("drones")
    if not entries or not isinstance(entries, list) or not all(isinstance(e, dict) for e in entries):
        raise ConfigError(f"{path}: no [[drones]] listed")
    drones = [_build(Drone, entry, path) for entry in entries]
    if len({d.id for d in drones}) != len(drones):
        raise ConfigError(f"{path}: two drones have the same id")
    if len({d.connection for d in drones}) != len(drones):
        raise ConfigError(f"{path}: two drones have the same connection")
    for drone in drones:
        if not 1 <= drone.id <= 254:  # 255 is the ground station
            raise ConfigError(f"{path}: drone id must be 1 to 254, got {drone.id}")
        if not drone.battery_low_volt > drone.battery_critical_volt > 0:
            raise ConfigError(f"{path}: drone {drone.id}: battery_low_volt must be above battery_critical_volt")
        if not drone.battery_takeoff_volt > drone.battery_low_volt:
            raise ConfigError(f"{path}: drone {drone.id}: battery_takeoff_volt must be above battery_low_volt")
    return sorted(drones, key=lambda d: d.id)


def _read(path):
    with open(path, "rb") as file:
        try:
            return tomllib.load(file)
        except (tomllib.TOMLDecodeError, UnicodeDecodeError) as error:
            raise ConfigError(f"{path}: {error}") from error


def _build(cls, data, path):
    expected = {f.name for f in fields(cls)}
    if missing := expected - data.keys():
        raise ConfigError(f"{path}: missing {', '.join(sorted(missing))}")
    if unknown := data.keys() - expected:
        raise ConfigError(f"{path}: unknown setting {', '.join(sorted(unknown))}")
    for field in fields(cls):
        if field.type in KINDS:
            text, types = KINDS[field.type]
            if type(data[field.name]) not in types:  # not isinstance: true would count as 1
                raise ConfigError(f"{path}: {field.name} must be {text}")
    return cls(**data)


def _is_point(value):
    return isinstance(value, list) and len(value) == 2 and all(type(v) in (int, float) for v in value)
