from pymavlink.dialects.v20 import ardupilotmega as mav

from swarm_survey.config import Drone
from swarm_survey.geometry import LocalFrame
from swarm_survey.mission import mission_items, safety_params
from swarm_survey.planner import Route

LAUNCH = (21.0, 105.8)
FRAME = LocalFrame(*LAUNCH)
ROUTE = Route(
    waypoints=[FRAME.to_latlon(0, 100), FRAME.to_latlon(200, 100)],
    altitude_m=25.0,
    transit_altitude_m=40.0,
    speed_mps=5.0,
    length_m=0.0,
    duration_s=0.0,
)
DRONE = Drone(1, "udpin:0.0.0.0:14550", 57600, 24.0, 21.6, 21.0)


def test_mission_climbs_to_transit_height_before_moving_and_ends_with_return():
    items = mission_items(ROUTE, LAUNCH)
    assert [i.command for i in items] == [
        mav.MAV_CMD_NAV_WAYPOINT,  # home slot, owned by the autopilot
        mav.MAV_CMD_NAV_TAKEOFF,
        mav.MAV_CMD_DO_CHANGE_SPEED,
        mav.MAV_CMD_NAV_WAYPOINT,
        mav.MAV_CMD_NAV_WAYPOINT,
        mav.MAV_CMD_NAV_WAYPOINT,
        mav.MAV_CMD_NAV_RETURN_TO_LAUNCH,
    ]
    assert items[1].alt == 40.0
    assert items[2].params[:2] == (1, 5.0)  # 1 = ground speed
    assert (items[3].lat, items[3].lon, items[3].alt) == (*ROUTE.waypoints[0], 40.0)
    assert [(i.lat, i.lon, i.alt) for i in items[4:6]] == [(*w, 25.0) for w in ROUTE.waypoints]


def test_safety_params_enable_every_failsafe_and_fit_the_route():
    # Every entry matters: without it the drone keeps what it had, and a failsafe may be off.
    assert safety_params(ROUTE, LAUNCH, DRONE, max_altitude_m=120.0) == {
        "ARMING_SKIPCHK": 0,
        "RTL_ALT_M": 40.0,
        "RTL_CONE_SLOPE": 0,
        "RTL_ALT_FINAL_M": 0,
        "RALLY_TOTAL": 0,
        "RALLY_INCL_HOME": 0,
        "RALLY_LIMIT_KM": 0,
        "FS_THR_ENABLE": 1,
        "FS_GCS_ENABLE": 1,
        "FS_GCS_TIMEOUT": 5,
        "MAV_GCS_SYSID": 255,
        "FS_OPTIONS": 16,
        "BATT_ARM_VOLT": 24.0,
        "BATT_LOW_VOLT": 21.6,
        "BATT_FS_LOW_ACT": 2,
        "BATT_CRT_VOLT": 21.0,
        "BATT_FS_CRT_ACT": 1,
        "BATT_LOW_TIMER": 10,
        "AVOID_ENABLE": 2,
        "FENCE_TYPE": 7,
        "FENCE_ACTION": 1,
        "FENCE_OPTIONS": 2,
        "FENCE_ALT_MAX": 120.0,
        "FENCE_RADIUS": 264,  # the farthest waypoint is 223.6 m away
        "FENCE_ENABLE": 1,
    }
