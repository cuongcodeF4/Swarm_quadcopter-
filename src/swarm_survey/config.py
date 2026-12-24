"""Load and check the survey and fleet files."""

import tomllib
from dataclasses import dataclass, fields

from .geometry import LocalFrame, is_convex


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
    battery_low_volt: float
    battery_critical_volt: float


def load_survey(path):
    survey = _build(Survey, _read(path), path)
    for name in ("altitude_m", "speed_mps", "line_spacing_m", "max_altitude_m", "max_flight_min"):
        if not getattr(survey, name) > 0:
            raise ConfigError(f"{path}: {name} must be greater than 0")
    if len(survey.area) < 3:
        raise ConfigError(f"{path}: area needs at least 3 corners")
    for lat, lon in [*survey.area, survey.launch]:
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ConfigError(f"{path}: [{lat}, {lon}] is not [latitude, longitude]")
    frame = LocalFrame(*survey.launch)
    if not is_convex([frame.to_xy(*corner) for corner in survey.area]):
        raise ConfigError(f"{path}: area must be convex, with corners in order around the edge")
    return survey


def load_fleet(path):
    data = _read(path)
    drones = [_build(Drone, entry, path) for entry in data.get("drones", [])]
    if not drones:
        raise ConfigError(f"{path}: no [[drones]] listed")
    if len({d.id for d in drones}) != len(drones):
        raise ConfigError(f"{path}: two drones have the same id")
    for drone in drones:
        if not 1 <= drone.id <= 254:  # 255 is the ground station
            raise ConfigError(f"{path}: drone id must be 1 to 254, got {drone.id}")
        if not drone.battery_low_volt > drone.battery_critical_volt > 0:
            raise ConfigError(f"{path}: drone {drone.id}: battery_low_volt must be above battery_critical_volt")
    return sorted(drones, key=lambda d: d.id)


def _read(path):
    with open(path, "rb") as file:
        try:
            return tomllib.load(file)
        except tomllib.TOMLDecodeError as error:
            raise ConfigError(f"{path}: {error}") from error


def _build(cls, data, path):
    expected = {f.name for f in fields(cls)}
    if missing := expected - data.keys():
        raise ConfigError(f"{path}: missing {', '.join(sorted(missing))}")
    if unknown := data.keys() - expected:
        raise ConfigError(f"{path}: unknown setting {', '.join(sorted(unknown))}")
    return cls(**data)
