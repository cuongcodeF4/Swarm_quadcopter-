"""Turn a survey area into one back-and-forth route per drone.

The area is cut into parallel lines. Each drone gets a block of neighbouring
lines, so drones never share airspace at survey height. Above it, each drone
has its own transit altitude for flying to its block and back.

The blocks are chosen so that the longest flight is as short as possible,
counting the way out and back; then for the least flying in total. Of the
directions of the lines, the one is taken where the last drone is collected
first, counting the wait before take-off and the walk to its landing point.

Several drones are kept apart by place, not by timing. The block of a drone,
with its own landing point in it, is its lane. A lane is convex and lanes do not
overlap, so a drone that returns from anywhere in its lane stays in it, even if
all drones return at once. Outside the lanes there is only one drone at a time:
the next one takes off when the one before has reached its lane, and its way out
stays clear of the lanes that are already in use.
"""

import math
import operator
from dataclasses import dataclass

from .geometry import LocalFrame

TRANSIT_CLEARANCE_M = 10.0  # lowest transit altitude above survey height
TRANSIT_STEP_M = 5.0  # between the transit altitudes of two drones
CEILING_MARGIN_M = 5.0  # stay this far below the altitude fence at max_altitude_m
VERTICAL_SPEED_MPS = 1.5  # ArduPilot's default descent speed, its slowest vertical one
WALKING_MPS = 1.2  # to collect a drone from its landing point
ROUNDING_M = 0.01
MIN_SEPARATION_M = 10.0  # two GPS errors of 3 m, 1 m of drone, and wind
ROW_SPACING_M = 3.0  # between the drones that wait at the launch point
START_ERROR_M = 2.0  # GPS, when the start is checked again
START_MARGIN_M = 10.0  # allowed area around the place of take-off
CORNERS = 12  # of the circle around a point, drawn as a polygon
SINGLE_MARGIN_M = 40.0  # allowed area around the flight of a single drone
TURN_S = 4.0  # slowing down and speeding up again at each waypoint


class PlanError(ValueError):
    pass


class TooLongError(PlanError):
    pass


@dataclass(frozen=True)
class Route:
    waypoints: list  # (lat, lon): start and end of line 1, start and end of line 2, ...
    altitude_m: float
    transit_altitude_m: float
    speed_mps: float
    length_m: float
    duration_s: float
    landing: tuple | None = None  # (lat, lon); None: where it took off
    start_s: float = 0.0  # estimated wait until the drones before it have reached their lanes


def plan(survey, drone_count):
    """Return one Route per drone."""
    frame = LocalFrame(*survey.launch)
    corners = [frame.to_xy(*c) for c in survey.area]
    # Refuse before the search below, which would take hours for an area with a wrong corner.
    shortest = _area(corners) / survey.line_spacing_m / survey.speed_mps
    if shortest > drone_count * survey.max_flight_min * 60:
        raise PlanError(
            f"the area needs at least {shortest / 60:.0f} minutes of flight, too much for {drone_count} drones "
            f"with {survey.max_flight_min:g} each; use more drones or a smaller area, and check the corners"
        )
    # Whole metres, because ArduPilot stores the height of a landing point without decimals.
    transits = [math.ceil(survey.altitude_m + TRANSIT_CLEARANCE_M) + i * TRANSIT_STEP_M for i in range(drone_count)]
    directions = [_survey_lines(corners, survey.line_spacing_m, angle) for angle in _edge_angles(corners)]
    enough = [lines for lines in directions if len(lines) >= drone_count]
    if not enough:
        most = max(len(lines) for lines in directions)
        raise PlanError(f"{drone_count} drones for only {most} survey lines; use fewer drones")

    options, refused = [], []
    for lines in enough:
        try:
            options.append(_schedule(_split(lines, survey, transits), survey, transits))
        except PlanError as error:
            refused.append(error)
    if not options:  # a flight that is only too long is closest to a plan that works
        raise next((error for error in refused if isinstance(error, TooLongError)), refused[-1])

    # Whole seconds, so that rounding errors do not decide between equal directions.
    _, _, paths, starts = min(options, key=lambda option: (round(option[0]), round(option[1])))
    routes = []
    for index, (path, start, transit) in enumerate(zip(paths, starts, transits)):
        if transit > survey.max_altitude_m - CEILING_MARGIN_M:
            raise PlanError(
                f"drone {index + 1} needs a transit altitude of {transit:g} m, "
                f"less than {CEILING_MARGIN_M:g} m below max_altitude_m ({survey.max_altitude_m:g} m)"
            )
        duration = _duration(path, survey, transit)
        *waypoints, landing = [frame.to_latlon(*point) for point in path]
        routes.append(
            Route(
                waypoints, survey.altitude_m, transit, survey.speed_mps, _length(path), duration,
                landing if drone_count > 1 else None, start,
            )
        )
    return routes


def check_starts(routes, starts):
    """Refuse if a drone, from where it really stands, would come near a lane that is in use."""
    frame = LocalFrame(*starts[0])
    paths = [[frame.to_xy(*point) for point in (*r.waypoints, r.landing or start)] for r, start in zip(routes, starts)]
    for i, (route, start) in enumerate(zip(routes, starts)):
        for j, other in enumerate(routes):
            if other.start_s < route.start_s:
                _check_way_out(i, [frame.to_xy(*start)], paths[i], j, paths[j])


def allowed_areas(route, start):
    """Areas that the drone must not leave, as corners in (lat, lon). It may be in any of them.

    With several drones: its lane, and its way out with every way back from there. The areas
    around two lanes do not overlap.
    """
    frame = LocalFrame(*start)
    lane = [frame.to_xy(*point) for point in route.waypoints]
    if route.landing is None:
        areas = [[(point, SINGLE_MARGIN_M) for point in [(0.0, 0.0), *lane]]]
    else:
        lane.append(frame.to_xy(*route.landing))
        margin = MIN_SEPARATION_M / 2
        way_out = [((0.0, 0.0), START_MARGIN_M), (lane[0], margin), (lane[-1], margin)]
        areas = [[(point, margin) for point in lane], way_out]
    return [[frame.to_latlon(*corner) for corner in _around(area)] for area in areas]


def _around(points):
    """Corners of a convex shape around points that each have their own margin."""
    corners = []
    for (x, y), margin in points:
        for i in range(CORNERS):
            angle = 2 * math.pi * i / CORNERS
            corners.append((x + margin * math.cos(angle), y + margin * math.sin(angle)))
    return _hull(corners)


def _area(corners):
    return abs(sum(ax * by - bx * ay for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]))) / 2


def _edge_angles(corners):
    return [math.atan2(by - ay, bx - ax) for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1])]


def _survey_lines(corners, max_spacing, angle):
    """Parallel lines in the given direction that cover the area."""
    turned = _rotate(corners, -angle)
    bottom = min(y for _, y in turned)
    width = _width(turned)
    # Small tolerance so that rounding does not add a line to an exact multiple.
    count = max(1, math.ceil(width / max_spacing - 1e-3))
    spacing = width / count

    lines = []
    for i in range(count):
        low, high = bottom + i * spacing, bottom + (i + 1) * spacing
        # Cover the full extent of the strip, not only the extent at its centre.
        xs = [x for x, y in turned if low <= y <= high] + _crossings(turned, low) + _crossings(turned, high)
        middle = (low + high) / 2
        lines.append(tuple(_rotate([(min(xs), middle), (max(xs), middle)], angle)))
    return lines


def _width(points):
    ys = [y for _, y in points]
    return max(ys) - min(ys)


def _rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return [(x * c - y * s, x * s + y * c) for x, y in points]


def _crossings(corners, y):
    xs = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        if ay != by and min(ay, by) <= y <= max(ay, by):
            xs.append(ax + (y - ay) / (by - ay) * (bx - ax))
    return xs


def _split(lines, survey, transits):
    """Cut the lines into one block per drone and return the path of each drone."""
    count = len(lines)
    several = len(transits) > 1
    paths = {
        (i, j): _back_and_forth(lines[i:j], several) for i in range(count) for j in range(i + 1, count + 1)
    }

    def duration(drone, block):
        return _duration(paths[block], survey, transits[drone])

    longest, _ = _best_blocks(count, len(transits), duration, max)

    def duration_if_allowed(drone, block):
        seconds = duration(drone, block)
        return seconds if seconds <= longest else math.inf

    _, blocks = _best_blocks(count, len(transits), duration_if_allowed, operator.add)
    return [paths[block] for block in blocks]


def _best_blocks(count, drones, cost, combine):
    """Cut 0..count into consecutive blocks with the lowest combined cost."""
    best = {0: (0.0, [])}  # end of the last block: (cost, blocks)
    for drone in range(drones):
        best = {
            end: min(
                (combine(so_far, cost(drone, (start, end))), [*blocks, (start, end)])
                for start, (so_far, blocks) in best.items()
                if start < end
            )
            for end in range(drone + 1, count + 1)
        }
    return best[count]


def _back_and_forth(lines, own_landing):
    """Join the lines into the shortest path from the launch point (0, 0) to the landing point.

    The landing point, last in the path, is the launch point or the line end nearest to it.
    Of equal paths, take the one that starts nearest the launch point.
    """
    landing = min((p for line in lines for p in line), key=lambda p: math.hypot(*p)) if own_landing else (0.0, 0.0)
    candidates = []
    for ordered in (lines, lines[::-1]):
        for flip in (0, 1):
            path = []
            for i, (a, b) in enumerate(ordered):
                path += [b, a] if (i + flip) % 2 else [a, b]
            candidates.append([*path, landing])
    return min(candidates, key=lambda path: (round(_length(path), 3), math.hypot(*path[0])))


def _length(path):
    points = [(0.0, 0.0), *path]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def _duration(path, survey, transit):
    # Up to transit, down to survey height, up to transit again, down to land.
    vertical = 2 * transit + 2 * (transit - survey.altitude_m)
    return _length(path) / survey.speed_mps + vertical / VERTICAL_SPEED_MPS + TURN_S * (len(path) - 1)


# --- keeping drones apart --------------------------------------------------


def _schedule(paths, survey, transits):
    """Return when the last drone is collected, the flying in total, the paths and the start times."""
    for i, path in enumerate(paths):
        for j in range(i):
            apart = _clearance(path, paths[j])
            if apart < MIN_SEPARATION_M - ROUNDING_M:
                raise PlanError(
                    f"drone {j + 1} and drone {i + 1} would fly {apart:.0f} m apart, less than "
                    f"{MIN_SEPARATION_M:g} m; use a larger line_spacing_m or fewer drones"
                )
    durations = [_duration(path, survey, transit) for path, transit in zip(paths, transits)]
    for i, duration in enumerate(durations):
        if duration > survey.max_flight_min * 60:
            raise TooLongError(
                f"drone {i + 1} needs {duration / 60:.1f} minutes, limit is "
                f"{survey.max_flight_min:g}; use more drones or a smaller area"
            )
    starts = [0.0] * len(paths)
    now = 0.0
    for drone in _take_off_order(paths, durations):
        starts[drone] = now
        climb = transits[drone] / VERTICAL_SPEED_MPS
        now += climb + math.hypot(*paths[drone][0]) / survey.speed_mps + TURN_S
    collected = max(
        start + duration + math.hypot(*path[-1]) / WALKING_MPS
        for start, duration, path in zip(starts, durations, paths)
    )
    return collected, sum(durations), paths, starts


def _take_off_order(paths, durations):
    """Longest flight first, as far as every way out stays clear of the lanes in use."""
    # A drone may stand anywhere in the row, and the row may have any direction.
    row = _around([((0.0, 0.0), ROW_SPACING_M * (len(paths) - 1) / 2 + START_ERROR_M)])
    waiting = sorted(range(len(paths)), key=lambda drone: durations[drone])
    order = []
    while waiting:  # find out who can be the last one
        for drone in waiting:
            try:
                for other in waiting:
                    if other != drone:
                        _check_way_out(drone, row, paths[drone], other, paths[other])
            except PlanError as error:
                refused = error
            else:
                break
        else:
            raise refused
        waiting.remove(drone)
        order.insert(0, drone)
    return order


def _check_way_out(drone, starts, path, other, other_path):
    # The whole triangle: a drone may also return to its landing point while it flies out.
    apart = _clearance([*starts, path[0], path[-1]], other_path)
    if apart < MIN_SEPARATION_M - ROUNDING_M:
        raise PlanError(
            f"drone {drone + 1} would pass the lane of drone {other + 1} at {max(apart, 0):.0f} m on its way out, "
            f"less than {MIN_SEPARATION_M:g} m; move the launch point or the drone, or use fewer drones"
        )


def _clearance(a, b):
    """Metres between the smallest convex shapes around two sets of points; negative if they overlap."""
    a, b = _hull(a), _hull(b)
    axes = [(q[1] - p[1], p[0] - q[0]) for shape in (a, b) for p, q in zip(shape, shape[1:] + shape[:1])]
    axes += [(q[0] - p[0], q[1] - p[1]) for p in a for q in b]
    gaps = []
    for x, y in axes:
        size = math.hypot(x, y)
        if size > ROUNDING_M:
            on_a = [(p[0] * x + p[1] * y) / size for p in a]
            on_b = [(p[0] * x + p[1] * y) / size for p in b]
            gaps.append(max(min(on_a) - max(on_b), min(on_b) - max(on_a)))
    return max(gaps, default=0.0)


def _hull(points):
    """Corners of the smallest convex shape around the points (monotone chain)."""
    points = sorted(set(points))
    if len(points) < 3:
        return points
    halves = []
    for ordered in (points, points[::-1]):
        half = []
        for p in ordered:
            while len(half) > 1 and _turn(half[-2], half[-1], p) <= 0:
                half.pop()
            half.append(p)
        halves += half[:-1]
    return halves


def _turn(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
