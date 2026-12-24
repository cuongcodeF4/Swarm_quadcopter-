"""Turn a survey area into one back-and-forth route per drone.

The area is cut into parallel lines. Each drone gets a block of neighbouring
lines, so drones never share airspace at survey height. Above it, each drone
has its own transit altitude for flying to its block and back.
"""

import math
from dataclasses import dataclass

from .geometry import LocalFrame, distance_m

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
    lines = _survey_lines([frame.to_xy(*c) for c in survey.area], survey.line_spacing_m)
    if drone_count > len(lines):
        raise PlanError(f"{drone_count} drones for only {len(lines)} survey lines; use fewer drones")

    routes = []
    for index, block in enumerate(_split(lines, drone_count)):
        transit = survey.altitude_m + TRANSIT_CLEARANCE_M + index * TRANSIT_STEP_M
        if transit > survey.max_altitude_m - CEILING_MARGIN_M:
            raise PlanError(
                f"drone {index + 1} needs a transit altitude of {transit:g} m, "
                f"less than {CEILING_MARGIN_M:g} m below max_altitude_m ({survey.max_altitude_m:g} m)"
            )
        route = _route(survey, [frame.to_latlon(*p) for p in _back_and_forth(block)], transit)
        if route.duration_s > survey.max_flight_min * 60:
            raise PlanError(
                f"drone {index + 1} needs {route.duration_s / 60:.1f} minutes, limit is "
                f"{survey.max_flight_min:g}; use more drones or a smaller area"
            )
        routes.append(route)
    return routes


def _survey_lines(corners, max_spacing):
    """Parallel lines along the direction that needs the fewest of them."""
    n = len(corners)
    angles = [
        math.atan2(corners[(i + 1) % n][1] - corners[i][1], corners[(i + 1) % n][0] - corners[i][0])
        for i in range(n)
    ]
    angle = min(angles, key=lambda a: _width(_rotate(corners, -a)))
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


def _split(lines, parts):
    """Cut the lines into consecutive blocks, keeping the longest block as short as possible."""
    total = [0.0]
    for a, b in lines:
        total.append(total[-1] + math.dist(a, b))
    count = len(lines)
    # best[i]: (longest block, start of last block) for the first i lines
    best = {i: (total[i], 0) for i in range(1, count + 1)}
    history = [best]
    for part in range(2, parts + 1):
        best = {
            i: min((max(best[j][0], total[i] - total[j]), j) for j in range(part - 1, i))
            for i in range(part, count + 1)
        }
        history.append(best)

    blocks = []
    end = count
    for best in reversed(history):
        start = best[end][1]
        blocks.append(lines[start:end])
        end = start
    return blocks[::-1]


def _back_and_forth(lines):
    """Join the lines into one path, starting at the corner nearest the launch point (0, 0)."""
    candidates = []
    for ordered in (lines, lines[::-1]):
        for flip in (0, 1):
            path = []
            for i, (a, b) in enumerate(ordered):
                path += [b, a] if (i + flip) % 2 else [a, b]
            candidates.append(path)
    return min(candidates, key=lambda path: math.hypot(*path[0]))


def _route(survey, waypoints, transit):
    path = [survey.launch, *waypoints, survey.launch]
    length = sum(distance_m(a, b) for a, b in zip(path, path[1:]))
    # Up to transit, down to survey height, up to transit again, down to land.
    vertical = 2 * transit + 2 * (transit - survey.altitude_m)
    duration = length / survey.speed_mps + vertical / VERTICAL_SPEED_MPS + TURN_S * len(waypoints)
    return Route(waypoints, survey.altitude_m, transit, survey.speed_mps, length, duration)
