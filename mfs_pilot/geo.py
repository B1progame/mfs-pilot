"""Small geodesy helpers (spherical earth is plenty for airport-scale work)."""
from __future__ import annotations

import math

R_EARTH_M = 6371008.8
M_PER_FT = 0.3048
KT_TO_MS = 0.514444


def wrap180(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def wrap360(a: float) -> float:
    return a % 360.0


def distance_m(lat1, lon1, lat2, lon2) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R_EARTH_M * math.asin(min(1.0, math.sqrt(a)))


def bearing_deg(lat1, lon1, lat2, lon2) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return wrap360(math.degrees(math.atan2(y, x)))


def offset(lat, lon, bearing, dist_m):
    """Point reached from (lat,lon) going dist_m along bearing (deg true)."""
    d = dist_m / R_EARTH_M
    b = math.radians(bearing)
    p1, l1 = math.radians(lat), math.radians(lon)
    p2 = math.asin(math.sin(p1) * math.cos(d) + math.cos(p1) * math.sin(d) * math.cos(b))
    l2 = l1 + math.atan2(math.sin(b) * math.sin(d) * math.cos(p1),
                         math.cos(d) - math.sin(p1) * math.sin(p2))
    return math.degrees(p2), (math.degrees(l2) + 540.0) % 360.0 - 180.0


def to_local(lat0, lon0, lat, lon):
    """(east_m, north_m) of a point relative to origin (equirectangular, fine < 50 km)."""
    n = math.radians(lat - lat0) * R_EARTH_M
    e = math.radians(lon - lon0) * R_EARTH_M * math.cos(math.radians(lat0))
    return e, n


def along_cross(lat0, lon0, course_deg, lat, lon):
    """Return (along_m, cross_m) of a point relative to a line through origin with a course.
    cross_m > 0 means the point is to the RIGHT of the course."""
    e, n = to_local(lat0, lon0, lat, lon)
    c = math.radians(course_deg)
    along = n * math.cos(c) + e * math.sin(c)
    cross = e * math.cos(c) - n * math.sin(c)
    return along, cross
