"""Build what gets written to the flight controller: mission items and safety parameters."""

from dataclasses import dataclass

from pymavlink.dialects.v20 import ardupilotmega as mav

from .geometry import distance_m

FENCE_MARGIN_M = 40.0


@dataclass(frozen=True)
class Item:
    command: int
    lat: float = 0.0
    lon: float = 0.0
    alt: float = 0.0  # metres above home
    params: tuple = (0.0, 0.0, 0.0, 0.0)


def mission_items(route, launch):
    first = route.waypoints[0]
    return [
        Item(mav.MAV_CMD_NAV_WAYPOINT, *launch),  # slot 0 is home; the autopilot fills it in
        Item(mav.MAV_CMD_NAV_TAKEOFF, alt=route.transit_altitude_m),
        Item(mav.MAV_CMD_DO_CHANGE_SPEED, params=(1.0, route.speed_mps, -1.0, 0.0)),
        Item(mav.MAV_CMD_NAV_WAYPOINT, *first, route.transit_altitude_m),
        *(Item(mav.MAV_CMD_NAV_WAYPOINT, *point, route.altitude_m) for point in route.waypoints),
        Item(mav.MAV_CMD_NAV_RETURN_TO_LAUNCH),
    ]


def safety_params(route, launch, drone, max_altitude_m):
    """Settings that keep the drone safe without any link to the ground.

    ArduPilot ships with the ground station failsafe, the battery failsafe and
    the fence turned off. Names are those of ArduPilot Copter 4.7.
    """
    farthest = max(distance_m(launch, point) for point in route.waypoints)
    return {
        "ARMING_SKIPCHK": 0,  # run every pre-arm check
        "RTL_ALT_M": route.transit_altitude_m,
        "RTL_CONE_SLOPE": 0,  # keep this drone's own return altitude, even close to home
        "FS_THR_ENABLE": 1,  # radio control lost: return
        "FS_GCS_ENABLE": 1,  # ground station lost: return
        "FS_GCS_TIMEOUT": 5,
        "FS_OPTIONS": 16,  # no "continue the mission" exceptions
        "BATT_LOW_VOLT": drone.battery_low_volt,
        "BATT_FS_LOW_ACT": 2,  # return
        "BATT_CRT_VOLT": drone.battery_critical_volt,
        "BATT_FS_CRT_ACT": 1,  # land
        "FENCE_TYPE": 3,  # maximum altitude + circle around home
        "FENCE_ACTION": 1,  # return
        "FENCE_ALT_MAX": max_altitude_m,
        "FENCE_RADIUS": round(farthest + FENCE_MARGIN_M),
        "FENCE_ENABLE": 1,
    }
