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
