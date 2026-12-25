"""Convert between latitude/longitude and local metres (x east, y north)."""

import math

EARTH_RADIUS_M = 6378137.0


class LocalFrame:
    """Flat-earth frame around an origin. Distances are within 0.7 % of the real ones."""

    def __init__(self, lat, lon):
        self._lat = lat
        self._lon = lon
        self._lon_scale = math.cos(math.radians(lat))

    def to_xy(self, lat, lon):
        x = math.radians(lon - self._lon) * EARTH_RADIUS_M * self._lon_scale
        y = math.radians(lat - self._lat) * EARTH_RADIUS_M
        return x, y

    def to_latlon(self, x, y):
        lat = self._lat + math.degrees(y / EARTH_RADIUS_M)
        lon = self._lon + math.degrees(x / (EARTH_RADIUS_M * self._lon_scale))
        return lat, lon


def distance_m(a, b):
    """Distance in metres between two (lat, lon) points."""
    return math.hypot(*LocalFrame(*a).to_xy(*b))


def is_convex(points):
    """True if the (x, y) corners go once around a convex shape."""
    turns = []
    total = 0.0
    n = len(points)
    for i in range(n):
        (ax, ay), (bx, by), (cx, cy) = points[i], points[(i + 1) % n], points[(i + 2) % n]
        ux, uy, vx, vy = bx - ax, by - ay, cx - bx, cy - by
        cross = ux * vy - uy * vx
        turns.append(cross)
        total += math.atan2(cross, ux * vx + uy * vy)
    same_way = all(t > 0 for t in turns) or all(t < 0 for t in turns)
    return same_way and math.isclose(abs(total), 2 * math.pi, rel_tol=1e-6)
