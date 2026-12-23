"""Terrain ahead. MSFS only reports the ground right below the aircraft, so ask a public elevation
service (Open-Meteo, real-world terrain like the sim's) for points along the path. Only simulator
coordinates are sent. No answer: no floor, and the pilot says so once."""
from __future__ import annotations

import json
import math
import threading
import urllib.request
from typing import Callable, Optional

from . import geo

NM = 1852.0
URL = "https://api.open-meteo.com/v1/elevation?latitude={}&longitude={}"
CLEARANCE_FT = 1000.0


def ahead_points(lat: float, lon: float, courses: list, far_nm: int = 12) -> list:
    pts = [(lat, lon)]
    for c in courses:
        for d in range(1, far_nm + 1):
            p = geo.offset(lat, lon, c, d * NM)
            pts += [p, geo.offset(p[0], p[1], c - 90.0, NM), geo.offset(p[0], p[1], c + 90.0, NM)]
    return pts[:100]


def _fetch(points: list) -> list:
    url = URL.format(",".join(f"{a:.4f}" for a, _ in points), ",".join(f"{b:.4f}" for _, b in points))
    with urllib.request.urlopen(url, timeout=8) as r:
        return json.load(r)["elevation"]


class TerrainWatch:
    def __init__(self, fetch: Callable[[list], list] = _fetch, threaded: bool = True):
        self._fetch, self._threaded = fetch, threaded
        self._thread: Optional[threading.Thread] = None
        self._at: Optional[tuple] = None          # (lat, lon, t) of the last request
        self.safe_ft = 0.0                        # lowest safe altitude for the path ahead
        self.failed = False

    def _run(self, points: list) -> None:
        try:
            top_m = max(float(v) for v in self._fetch(points))
            self.safe_ft = 500.0 * math.ceil((top_m / geo.M_PER_FT + CLEARANCE_FT) / 500.0)
            self.failed = False
        except Exception:  # noqa: BLE001  offline: keep the last value
            self.failed = True

    def floor_ft(self, lat: float, lon: float, t: float, courses: list) -> float:
        if (self._at is None or t - self._at[2] >= 30.0
                or geo.distance_m(lat, lon, self._at[0], self._at[1]) > 2.0 * NM) \
                and not (self._thread and self._thread.is_alive()):
            self._at = (lat, lon, t)
            pts = ahead_points(lat, lon, courses)
            if self._threaded:
                self._thread = threading.Thread(target=self._run, args=(pts,), daemon=True)
                self._thread.start()
            else:
                self._run(pts)
        return self.safe_ft
