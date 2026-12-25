"""Turn a survey area into one back-and-forth route per drone.

The area is cut into parallel lines. Each drone gets a block of neighbouring
lines, so drones never share airspace at survey height. Above it, each drone
has its own transit altitude for flying to its block and back.

The direction of the lines and the blocks are chosen so that the last drone is
back as early as possible, counting the way out and back; then for the least
flying in total.
"""

import math
import operator
from dataclasses import dataclass

from .geometry import LocalFrame

TRANSIT_CLEARANCE_M = 10.0  # lowest transit altitude above survey height
TRANSIT_STEP_M = 5.0  # between the transit altitudes of two drones
CEILING_MARGIN_M = 5.0  # stay this far below the altitude fence at max_altitude_m
VERTICAL_SPEED_MPS = 1.5  # ArduPilot's default descent speed, its slowest vertical one
TURN_S = 4.0  # slowing down and speeding up again at each waypoint


class PlanError(ValueError):
    pass


@dataclass(frozen=True)
class Route:
    waypoints: list  # (lat, lon): start and end of line 1, start and end of line 2, ...
    altitude_m: float
    transit_altitude_m: float
    speed_mps: float
    length_m: float
    duration_s: float


def plan(survey, drone_count):
    """Return one Route per drone."""
    frame = LocalFrame(*survey.launch)
    corners = [frame.to_xy(*c) for c in survey.area]
    transits = [survey.altitude_m + TRANSIT_CLEARANCE_M + i * TRANSIT_STEP_M for i in range(drone_count)]
    directions = [_survey_lines(corners, survey.line_spacing_m, angle) for angle in _edge_angles(corners)]
    splits = [_split(lines, survey, transits) for lines in directions if len(lines) >= drone_count]
    if not splits:
        most = max(len(lines) for lines in directions)
        raise PlanError(f"{drone_count} drones for only {most} survey lines; use fewer drones")

    routes = []
    # Whole seconds, so that rounding errors do not decide between equal directions.
    _, _, paths = min(splits, key=lambda split: (round(split[0]), round(split[1])))
    for index, (path, transit) in enumerate(zip(paths, transits)):
        if transit > survey.max_altitude_m - CEILING_MARGIN_M:
            raise PlanError(
                f"drone {index + 1} needs a transit altitude of {transit:g} m, "
                f"less than {CEILING_MARGIN_M:g} m below max_altitude_m ({survey.max_altitude_m:g} m)"
            )
        duration = _duration(path, survey, transit)
        if duration > survey.max_flight_min * 60:
            raise PlanError(
                f"drone {index + 1} needs {duration / 60:.1f} minutes, limit is "
                f"{survey.max_flight_min:g}; use more drones or a smaller area"
            )
        waypoints = [frame.to_latlon(*point) for point in path]
        routes.append(
            Route(waypoints, survey.altitude_m, transit, survey.speed_mps, _length(path), duration)
        )
    return routes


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
    """Cut the lines into one block per drone.

    Returns the duration of the longest flight, of all flights together, and the path of each drone.
    """
    count = len(lines)
    paths = {(i, j): _back_and_forth(lines[i:j]) for i in range(count) for j in range(i + 1, count + 1)}

    def duration(drone, block):
        return _duration(paths[block], survey, transits[drone])

    longest, _ = _best_blocks(count, len(transits), duration, max)

    def duration_if_allowed(drone, block):
        seconds = duration(drone, block)
        return seconds if seconds <= longest else math.inf

    total, blocks = _best_blocks(count, len(transits), duration_if_allowed, operator.add)
    return longest, total, [paths[block] for block in blocks]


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


def _back_and_forth(lines):
    """Join the lines into the shortest path from and to the launch point (0, 0).

    Of the two directions to fly it, start at the end nearest the launch point.
    """
    candidates = []
    for ordered in (lines, lines[::-1]):
        for flip in (0, 1):
            path = []
            for i, (a, b) in enumerate(ordered):
                path += [b, a] if (i + flip) % 2 else [a, b]
            candidates.append(path)
    return min(candidates, key=lambda path: (round(_length(path), 3), math.hypot(*path[0])))


def _length(path):
    """Metres from the launch point along the path and back to the launch point."""
    points = [(0.0, 0.0), *path, (0.0, 0.0)]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def _duration(path, survey, transit):
    # Up to transit, down to survey height, up to transit again, down to land.
    vertical = 2 * transit + 2 * (transit - survey.altitude_m)
    return _length(path) / survey.speed_mps + vertical / VERTICAL_SPEED_MPS + TURN_S * len(path)
