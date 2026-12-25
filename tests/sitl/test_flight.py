import math

from conftest import FRAME, SURVEY, metres_from_launch, take_off

from swarm_survey.planner import plan
from swarm_survey.vehicle import Vehicle


def test_whole_mission_is_flown_and_ends_at_the_launch_point(sitl):
    drone = sitl()
    (route,) = plan(SURVEY, 1)
    with Vehicle(drone) as vehicle:
        vehicle.prepare(route, SURVEY)
        take_off(vehicle)
        track = []  # (seconds, x, y, height, mission item)
        result = vehicle.supervise(
            lambda s: track.append((s.time_s, *FRAME.to_xy(s.lat, s.lon), s.height_m, s.mission_item))
        )
    assert result.completed, result
    assert metres_from_launch(result.lat, result.lon) < 2

    for lat, lon in route.waypoints:
        x, y = FRAME.to_xy(lat, lon)
        assert min(math.hypot(tx - x, ty - y) for _, tx, ty, _, _ in track) < 3

    surveying = [h for _, _, _, h, item in track if 5 <= item <= 3 + len(route.waypoints)]
    assert len(surveying) > 50
    assert max(abs(h - route.altitude_m) for h in surveying) < 0.5

    outbound = [h for _, x, y, h, item in track if item == 3 and math.hypot(x, y) > 3]
    assert outbound and min(outbound) > route.transit_altitude_m - 1.5

    flown = track[-1][0] - track[0][0]
    assert 0.6 * route.duration_s < flown < route.duration_s, (flown, route.duration_s)
