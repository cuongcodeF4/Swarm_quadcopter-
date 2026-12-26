"""Build what gets written to the flight controller: mission items and safety parameters."""

from dataclasses import dataclass

from pymavlink.dialects.v20 import ardupilotmega as mav

from .geometry import distance_m

FENCE_MARGIN_M = 40.0
FIRST_SURVEY_ITEM = 4  # a drone that flies to this item has reached its first waypoint
GROUND_STATION_ID = 255  # ArduPilot's default MAV_GCS_SYSID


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


def fence_items(areas):
    """Polygons that the drone must not leave."""
    return [
        Item(mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, *corner, params=(len(area), 0.0, 0.0, 0.0))
        for area in areas
        for corner in area
    ]


def landing_items(route):
    """The rally point: ArduPilot returns there instead of to the place of take-off."""
    if route.landing is None:
        return []
    return [Item(mav.MAV_CMD_NAV_RALLY_POINT, *route.landing, route.transit_altitude_m)]


def safety_params(route, launch, drone, max_altitude_m):
    """Settings that keep the drone safe without any link to the ground.

    ArduPilot ships with the ground station failsafe, the battery failsafe and
    the fence turned off. A used drone can also have settings that quietly break
    the return, so those are written too. Names are those of ArduPilot Copter 4.7.
    """
    farthest = max(distance_m(launch, point) for point in route.waypoints)
    return {
        "ARMING_SKIPCHK": 0,  # run every pre-arm check
        "RTL_ALT_M": route.transit_altitude_m,
        "RTL_CONE_SLOPE": 0,  # keep this drone's own return altitude, even close to home
        "RTL_ALT_FINAL_M": 0,  # land after the return instead of hovering
        "RALLY_TOTAL": 0,  # delete old rally points; the landing point of this plan comes after this
        "RALLY_INCL_HOME": 0,  # with a landing point, never return to the place of take-off instead
        "RALLY_LIMIT_KM": 0,  # ... however far away it is
        "FS_THR_ENABLE": 1,  # radio control lost: return
        "FS_GCS_ENABLE": 1,  # ground station lost: return
        "FS_GCS_TIMEOUT": 5,
        "MAV_GCS_SYSID": GROUND_STATION_ID,  # the ground station that must not go silent
        "FS_OPTIONS": 16,  # no "continue the mission" exceptions
        "BATT_ARM_VOLT": drone.battery_takeoff_volt,  # do not arm below this
        "BATT_LOW_VOLT": drone.battery_low_volt,
        "BATT_FS_LOW_ACT": 2,  # return
        "BATT_CRT_VOLT": drone.battery_critical_volt,
        "BATT_FS_CRT_ACT": 1,  # land
        "BATT_LOW_TIMER": 10,  # seconds below a limit before acting; 0 would mean never
        # Do not hold the drone inside the fence while a pilot flies it. ArduPilot would keep it in
        # each allowed area it is in, and turn the stick of a pilot who avoids another drone.
        "AVOID_ENABLE": 2,
        "FENCE_TYPE": 7,  # maximum altitude + circle around home + allowed areas and no-fly zones
        "FENCE_ACTION": 1,  # return
        # Being in one of the allowed areas is enough. And without option 1: it would keep the pilot from taking over until the drone is back inside.
        "FENCE_OPTIONS": 2,
        "FENCE_ALT_MAX": max_altitude_m,
        "FENCE_RADIUS": round(farthest + FENCE_MARGIN_M),
        "FENCE_ENABLE": 1,
    }
