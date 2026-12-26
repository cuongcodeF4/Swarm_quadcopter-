import math

import pytest

from swarm_survey.config import Survey
from swarm_survey.geometry import LocalFrame
from swarm_survey.planner import PlanError, allowed_areas, check_starts, plan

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


def test_the_split_counts_the_way_out_and_not_only_the_lines():
    # Splitting the 9 lines evenly would give 3 each. The way out makes that slower.
    field = [(-104, 33), (104, 33), (104, 233), (-104, 233)]
    routes = plan(survey(field, launch_m=(0, 0)), 3)
    assert max(r.duration_s for r in routes) < 288  # 3 lines each: 290 s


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


# --- keeping several drones apart -----------------------------------------

LAYOUTS = [  # corners of the area, launch point
    ([(-103.9, 33.4), (103.9, 33.4), (103.9, 233.8), (-103.9, 233.8)], (0, 0)),  # config/survey.example.toml
    ([(-104, 33), (104, 33), (104, 233), (-104, 233)], (0, 0)),
    ([(-104, 33), (104, 33), (104, 233), (-104, 233)], (-104, 10)),
    ([(-150, 10), (150, 10), (150, 110), (-150, 110)], (0, 0)),
    ([(-60, 20), (60, 20), (60, 320), (-60, 320)], (0, 0)),
    ([(-104, -100), (104, -100), (104, 100), (-104, 100)], (0, 0)),  # launch inside the area
    (TRAPEZOID, (150, -20)),
    (ROTATED, (0, -30)),
    ([(0, 0), (60, 0), (60, 200), (0, 200)], (102, -18)),  # a return during the way out matters here
]


def flight(route, launch):
    """Corner points of the flight, seen from above, and the seconds at which it passes them."""
    points = [launch, launch, *to_metres(route), FRAME.to_xy(*route.landing)]
    times = [route.start_s, route.start_s + 10]
    for a, b in zip(points[1:], points[2:]):
        times.append(times[-1] + math.dist(a, b) / 5.0)
    return points, times


def position(points, times, now):
    for (a, start), (b, end) in zip(zip(points, times), zip(points[1:], times[1:])):
        if start <= now <= end and end > start:
            t = (now - start) / (end - start)
            return a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
    return None  # on the ground


@pytest.mark.parametrize("corners, launch", LAYOUTS)
@pytest.mark.parametrize("drones", [2, 3, 4])
def test_drones_stay_apart_even_if_all_return_at_once(corners, launch, drones):
    routes = plan(survey(corners, launch_m=launch), drones)
    flights = [flight(route, launch) for route in routes]
    landings = [FRAME.to_xy(*route.landing) for route in routes]
    last = max(times[-1] for _, times in flights)
    for alarm in range(0, int(last), 7):
        # Every drone that is in the air at this moment flies straight to its landing point.
        flying = [(position(*f, alarm), landing) for f, landing in zip(flights, landings)]
        flying = [(at, landing) for at, landing in flying if at]
        for i, (a, home_a) in enumerate(flying):
            for b, home_b in flying[:i]:
                for step in range(0, 80):
                    here = [
                        (p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t)
                        for p, q in ((a, home_a), (b, home_b))
                        for t in [min(1.0, step * 5.0 / max(math.dist(p, q), 0.1))]
                    ]
                    assert math.dist(*here) >= 9.9, (alarm, here)


def test_a_single_drone_lands_where_it_took_off():
    (route,) = plan(survey(RECTANGLE), 1)
    assert route.landing is None
    assert route.start_s == 0


def test_several_drones_take_off_one_after_another_and_land_at_their_own_spots():
    routes = sorted(plan(survey(RECTANGLE, launch_m=(100, -30)), 3), key=lambda r: r.start_s)
    assert routes[0].start_s == 0
    for before, after in zip(routes, routes[1:]):
        way_out = math.dist((100, -30), to_metres(before)[0]) / 5.0
        climb = before.transit_altitude_m / 2.5
        assert after.start_s > before.start_s + way_out + climb
    spots = [FRAME.to_xy(*r.landing) for r in routes]
    assert min(math.dist(a, b) for i, a in enumerate(spots) for b in spots[:i]) >= 10


def test_lines_too_close_together_are_refused_for_several_drones():
    assert plan(survey(RECTANGLE, line_spacing_m=8.0), 1)
    with pytest.raises(PlanError, match="drone 1 and drone 2 .* 10 m"):
        plan(survey(RECTANGLE, line_spacing_m=8.0), 2)


def test_a_drone_that_stands_too_far_from_the_launch_point_is_refused():
    # A launch point close to the area, so that a way out along its edge comes near the other lane.
    launch = (0, 0)
    routes = plan(survey([(-104, 12), (104, 12), (104, 212), (-104, 212)], launch_m=launch), 2)
    second = max(range(2), key=lambda i: routes[i].start_s)
    starts = [FRAME.to_latlon(-1.5, 0), FRAME.to_latlon(1.5, 0)]
    check_starts(routes, starts)
    first_lane = to_metres(routes[1 - second])
    starts[second] = FRAME.to_latlon(*max(first_lane, key=lambda p: abs(p[0])))
    with pytest.raises(PlanError, match=f"drone {second + 1} .* drone {2 - second}"):
        check_starts(routes, starts)


def test_a_direction_that_takes_too_long_does_not_hide_one_that_fits():
    field = [(0, 0), (230, 0), (230, 280), (0, 280)]
    routes = plan(survey(field, launch_m=(0, -20), max_flight_min=8.0), 2)
    assert max(route.duration_s for route in routes) <= 8 * 60


def test_a_plan_that_is_only_too_long_says_so():
    # The other direction brings the drones too close together. "Fewer drones" would be bad advice.
    with pytest.raises(PlanError, match="minutes"):
        plan(survey([(0, 0), (45, 0), (45, 42), (0, 42)], line_spacing_m=10.5, max_flight_min=1.4), 2)


def test_transit_altitudes_are_whole_metres():
    # ArduPilot stores the height of a landing point without decimals.
    altitudes = [r.transit_altitude_m for r in plan(survey(RECTANGLE, altitude_m=22.5), 2)]
    assert altitudes == [33, 38]


def test_an_area_that_nobody_can_fly_is_refused_at_once():
    # A digit is missing in one corner: the area reaches 2000 km further south.
    typo = [(0, 0), (200, 0), (200, 100), (0, -2_000_000)]
    with pytest.raises(PlanError, match="check the corners"):
        plan(survey(typo), 3)


def margin_inside(p, areas):
    """Metres between p and the edge of the area it is deepest in; negative outside all of them."""
    def depth(corners):
        d = min(distance_to_segment(p, a, b) for a, b in zip(corners, corners[1:] + corners[:1]))
        return d if inside(p, corners) else -d
    return max(depth([FRAME.to_xy(*c) for c in corners]) for corners in areas)


@pytest.mark.parametrize("corners, launch", LAYOUTS)
@pytest.mark.parametrize("drones", [1, 3])
def test_the_flight_and_every_return_stay_inside_the_allowed_areas(corners, launch, drones):
    for number, route in enumerate(plan(survey(corners, launch_m=launch), drones)):
        start = launch[0] + 3 * number, launch[1]  # in a row
        areas = allowed_areas(route, FRAME.to_latlon(*start))
        landing = FRAME.to_xy(*route.landing) if route.landing else start
        points = [start, *to_metres(route), landing]
        for a, b in zip(points, points[1:]):
            for step in range(11):
                here = a[0] + (b[0] - a[0]) * step / 10, a[1] + (b[1] - a[1]) * step / 10
                for back in (0, 0.25, 0.5, 0.75, 1):
                    on_return = here[0] + (landing[0] - here[0]) * back, here[1] + (landing[1] - here[1]) * back
                    assert margin_inside(on_return, areas) >= 4.5, (number, here, on_return)


@pytest.mark.parametrize("corners, launch, spacing", [(*layout, 25.0) for layout in LAYOUTS] + [(RECTANGLE, (100, -40), 10.0)])
def test_the_allowed_areas_of_two_lanes_do_not_overlap(corners, launch, spacing):
    routes = plan(survey(corners, launch_m=launch, line_spacing_m=spacing), 3)
    lanes = [allowed_areas(route, FRAME.to_latlon(*launch))[0] for route in routes]
    for i, a in enumerate(lanes):
        for b in lanes[:i]:
            assert all(margin_inside(FRAME.to_xy(*corner), [b]) <= 0.01 for corner in a)
            assert all(margin_inside(FRAME.to_xy(*corner), [a]) <= 0.01 for corner in b)


@pytest.mark.parametrize("corners, launch", LAYOUTS)
@pytest.mark.parametrize("drones", [2, 3, 4])
@pytest.mark.parametrize("direction", [0, 45, 90, 135])
def test_a_plan_works_for_every_row_of_drones_at_the_launch_point(corners, launch, drones, direction):
    routes = plan(survey(corners, launch_m=launch), drones)
    along = math.cos(math.radians(direction)), math.sin(math.radians(direction))
    for places in (range(drones), reversed(range(drones))):
        offsets = [3 * (place - (drones - 1) / 2) for place in places]
        check_starts(
            routes, [FRAME.to_latlon(launch[0] + d * along[0], launch[1] + d * along[1]) for d in offsets]
        )


@pytest.mark.parametrize("corners, launch", LAYOUTS)
@pytest.mark.parametrize("drones", [2, 3, 4])
def test_a_return_during_the_way_out_stays_away_from_lanes_in_use(corners, launch, drones):
    routes = sorted(plan(survey(corners, launch_m=launch), drones), key=lambda route: route.start_s)
    for i, route in enumerate(routes):
        first, landing = to_metres(route)[0], FRAME.to_xy(*route.landing)
        for other in routes[:i]:
            path = [*to_metres(other), FRAME.to_xy(*other.landing)]
            for out in range(11):
                here = [a + (b - a) * out / 10 for a, b in zip(launch, first)]
                for back in range(11):
                    p = [a + (b - a) * back / 10 for a, b in zip(here, landing)]
                    nearest = min(distance_to_segment(p, a, b) for a, b in zip(path, path[1:]) if a != b)
                    assert nearest >= 9.9, (i, p)
