"""Small geodesy helpers.

Planning happens in a local flat frame (metres east/north of an origin). For
fields up to ~10 km across the equirectangular approximation used here is
accurate to well under a metre, which is plenty for lane planning.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

EARTH_R = 6378137.0


@dataclass(frozen=True)
class LocalFrame:
    lat0: float
    lon0: float

    def to_xy(self, lat: float, lon: float) -> tuple[float, float]:
        x = math.radians(lon - self.lon0) * EARTH_R * math.cos(math.radians(self.lat0))
        y = math.radians(lat - self.lat0) * EARTH_R
        return x, y

    def to_ll(self, x: float, y: float) -> tuple[float, float]:
        lat = self.lat0 + math.degrees(y / EARTH_R)
        lon = self.lon0 + math.degrees(x / (EARTH_R * math.cos(math.radians(self.lat0))))
        return lat, lon


def distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    f = LocalFrame(lat1, lon1)
    x, y = f.to_xy(lat2, lon2)
    return math.hypot(x, y)


def offset_ll(lat: float, lon: float, north: float, east: float) -> tuple[float, float]:
    return LocalFrame(lat, lon).to_ll(east, north)


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    x, y = LocalFrame(lat1, lon1).to_xy(lat2, lon2)
    return (math.degrees(math.atan2(x, y)) + 360.0) % 360.0


def nearest_on_path(path, lat: float, lon: float) -> tuple[float, int, float]:
    """Horizontal distance (m) from a point to a polyline of (lat, lon, ...) points, with the
    index of the nearest segment and how far along it (0..1) the nearest point is.
    Used to check how closely a drone follows its planned path."""
    f = LocalFrame(lat, lon)
    best = (math.inf, -1, 0.0)
    pts = [f.to_xy(p[0], p[1]) for p in path]
    for i in range(len(pts) - 1):
        (ax, ay), (bx, by) = pts[i], pts[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, -(ax * dx + ay * dy) / L2))
        d = math.hypot(ax + t * dx, ay + t * dy)
        if d < best[0]:
            best = (d, i, t)
    return best
