import math

import pytest

from swarm_survey.config import Survey
from swarm_survey.geometry import LocalFrame
from swarm_survey.planner import PlanError, plan

ORIGIN = (21.0, 105.8)
FRAME = LocalFrame(*ORIGIN)


def survey(corners_m, launch_m=(0.0, -30.0), **overrides):
    values = dict(
        name="test",
        area=[FRAME.to_latlon(x, y) for x, y in corners_m],
        launch=FRAME.to_latlon(*launch_m),
        altitude_m=25.0,
        speed_mps=5.0,
        line_spacing_m=25.0,
        max_altitude_m=120.0,
        max_flight_min=60.0,
    )
    values.update(overrides)
    return Survey(**values)


RECTANGLE = [(0, 0), (200, 0), (200, 100), (0, 100)]
TRAPEZOID = [(0, 0), (300, 0), (220, 160), (60, 160)]
ROTATED = [(0, 0), (173, 100), (123, 187), (-50, 87)]


def to_metres(route):
    return [FRAME.to_xy(lat, lon) for lat, lon in route.waypoints]


def distance_to_segment(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def inside(p, corners):
    signs = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        signs.append((bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax) >= 0)
    return all(signs)


def survey_lines(routes):
    for route in routes:
        points = to_metres(route)
        yield from zip(points[::2], points[1::2])


@pytest.mark.parametrize("corners", [RECTANGLE, TRAPEZOID, ROTATED])
@pytest.mark.parametrize("drones", [1, 3])
def test_every_point_of_the_area_is_within_half_a_spacing_of_a_line(corners, drones):
    lines = list(survey_lines(plan(survey(corners), drones)))
    xs, ys = zip(*corners)
    checked = 0
    for x in range(int(min(xs)), int(max(xs)) + 1, 5):
        for y in range(int(min(ys)), int(max(ys)) + 1, 5):
            if inside((x, y), corners):
                checked += 1
                nearest = min(distance_to_segment((x, y), a, b) for a, b in lines)
                assert nearest <= 12.5 + 0.05, (x, y)
    assert checked > 100


def test_lines_run_along_the_long_side_to_minimise_turns():
    (route,) = plan(survey(RECTANGLE), 1)
    assert len(route.waypoints) == 2 * 4  # 100 m wide / 25 m spacing
    a, b = to_metres(route)[:2]
    assert abs(b[0] - a[0]) == pytest.approx(200, abs=0.1)


def test_route_starts_at_the_end_nearest_the_launch_point():
    (south,) = plan(survey(RECTANGLE, launch_m=(0, -30)), 1)
    (north,) = plan(survey(RECTANGLE, launch_m=(0, 130)), 1)
    assert to_metres(south)[0][1] < 50 < to_metres(north)[0][1]


def test_ten_drones_get_separate_strips():
    big = [(0, 0), (500, 0), (500, 500), (0, 500)]
    routes = plan(survey(big), 10)
    assert len(routes) == 10
    first, second = to_metres(routes[0])[:2]
    across = 0 if abs(first[0] - second[0]) < 1 else 1  # the axis at right angles to the lines
    bands = sorted(sorted(p[across] for p in to_metres(r)) for r in routes)
    for lower, upper in zip(bands, bands[1:]):
        assert upper[0] - lower[-1] == pytest.approx(25, abs=0.1)


def test_the_last_drone_is_back_as_early_as_possible():
    # The best values come from a separate search over every block and direction. The direction
    # with the fewest lines needs at least 5.06 minutes and 2868 m.
    field = [(-104, 33), (104, 33), (104, 233), (-104, 233)]
    routes = plan(survey(field, launch_m=(0, 0)), 3)
    assert max(r.duration_s for r in routes) / 60 == pytest.approx(4.89, abs=0.01)
    assert sum(r.length_m for r in routes) < 2530


def test_each_drone_has_its_own_transit_altitude_above_the_survey_height():
    altitudes = [r.transit_altitude_m for r in plan(survey(RECTANGLE), 4)]
    assert altitudes == [35, 40, 45, 50]


def test_duration_covers_the_whole_flight_not_only_the_lines():
    (route,) = plan(survey(RECTANGLE), 1)
    lines_only = 4 * 200 / 5.0
    assert route.duration_s > lines_only + 3 * 25 / 5.0


@pytest.mark.parametrize(
    "changes, drones, message",
    [
        ({"max_flight_min": 2.0}, 1, "minutes"),
        ({"max_altitude_m": 50.0}, 4, "altitude"),
        ({}, 9, "9 drones for only 8"),
    ],
)
def test_impossible_plans_are_refused(changes, drones, message):
    with pytest.raises(PlanError, match=message):
        plan(survey(RECTANGLE, **changes), drones)
