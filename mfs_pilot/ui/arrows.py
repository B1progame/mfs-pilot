"""Follow the game's own taxi guidance (the blue arrows) as far as it can be read.

The sim has no API that hands out the ATC taxi route. Two things about it can be observed:

* the "Hold Short 0,03 NM" marker drawn over the holding point: its distance, seen from a known
  position, says which hold-short node of the taxi graph the game means;
* the SimVar ``ATC TAXIPATH DISTANCE`` (metres between the aircraft and the issued taxi route):
  it rules out candidate routes that do not fit.

Anything unclear (no reading, two holds that fit, a new route that would need turning round) keeps
the graph route. Routes only ever run along the airport's own taxi network.
"""
from __future__ import annotations

import re
import threading
import time
from typing import Callable, List, Optional

from .. import geo
from ..nav.taxi_graph import TaxiGraph, norm_name

NM_M = 1852.0
MARKER_EVERY_S = 2.0
PATH_EVERY_S = 3.0
_MARKER = re.compile(r"short\s*(\d{1,2})\s*[.,]\s*(\d{1,3})\s*n\s*m", re.IGNORECASE)


def parse_marker(text: str) -> Optional[float]:
    """'Hold Short 0,03 NM' (comma or point, OCR may drop spaces) -> metres, else None."""
    found = {float(f"{a}.{b}") * NM_M for a, b in _MARKER.findall(text or "")}
    return found.pop() if len(found) == 1 else None


def read_marker(img, engine) -> Optional[float]:
    """Distance of the hold-short marker in a BGR picture of the game, or None. The instrument
    panel at the bottom is left out; the marker floats in the outside view."""
    from .ocr import lines_text
    return parse_marker(lines_text(engine.read(img[: int(img.shape[0] * 0.75)])))


def _screen_reader() -> Callable[[], Optional[float]]:
    state: dict = {}

    def read() -> Optional[float]:
        from .ocr import OcrEngine
        from .window import find_msfs_window, grab_window
        win = find_msfs_window()
        img = grab_window(win) if win is not None else None     # the game's own picture, no screen grab
        if img is None:
            return None
        if "engine" not in state:                               # our own: the watcher thread has another
            state["engine"] = OcrEngine()
        return read_marker(img, state["engine"])

    return read


def _line_distance_m(lat: float, lon: float, pts: list) -> float:
    xy = [geo.to_local(lat, lon, *p) for p in pts]
    best = min((x * x + y * y) ** 0.5 for x, y in xy)
    for (ax, ay), (bx, by) in zip(xy, xy[1:]):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = max(0.0, min(1.0, -(ax * dx + ay * dy) / L2)) if L2 else 0.0
        best = min(best, ((ax + dx * t) ** 2 + (ay + dy * t) ** 2) ** 0.5)
    return best


class GameRouteGuide:
    """Call :meth:`update` while taxiing out. True means the graph now prefers another hold-short
    point (``graph.preferred_holds``) and the taxi route has to be planned again."""

    def __init__(self, graph: Optional[TaxiGraph], sim=None, log: Optional[Callable] = None,
                 reader: Optional[Callable[[], Optional[float]]] = None, clock=time.monotonic,
                 threaded: bool = True):
        self.graph, self.sim, self.clock, self.threaded = graph, sim, clock, threaded
        self.log = log or (lambda name, **kw: None)
        self.reader = reader or _screen_reader()
        self.reset()

    def reset(self) -> None:
        """New flight: forget the game's hold."""
        if self.graph is not None:
            self.graph.preferred_holds.clear()
        self._job: Optional[dict] = None
        self._next_marker = self._next_path = 0.0
        self._last_vote: Optional[int] = None
        self._path: List[tuple] = []           # (lat, lon, metres off the ATC route)
        self._switches = 0
        self._ignored: Optional[int] = None

    # ------------------------------------------------------------------ inputs
    def _marker(self, st, now: float):
        """-> (lat, lon, metres) of a finished reading, or None. The OCR runs beside the control loop."""
        job = self._job
        if job is None:
            if now < self._next_marker:
                return None
            self._next_marker = now + MARKER_EVERY_S
            job = self._job = {"at": (st.lat, st.lon), "done": False, "m": None}

            def work(j=job):
                try:
                    j["m"] = self.reader()
                except Exception:  # noqa: BLE001 - a failed reading is no reading
                    j["m"] = None
                j["done"] = True

            if self.threaded:
                threading.Thread(target=work, name="taxi-marker", daemon=True).start()
            else:
                work()
        if not job["done"]:
            return None
        self._job = None
        return None if job["m"] is None else job["at"] + (job["m"],)

    def _taxipath(self, st, now: float) -> bool:
        read = getattr(self.sim, "read_var", None)
        if read is None or now < self._next_path:
            return False
        self._next_path = now + PATH_EVERY_S
        if not read("ATC CLEARED TAXI", "bool"):
            return False
        d = read("ATC TAXIPATH DISTANCE", "meters")
        if d is None or not 0.0 < d < 5000.0:      # exactly 0: nothing issued / not filled in
            return False
        self._path = (self._path + [(st.lat, st.lon, d)])[-3:]
        self.log("taxipath", off_m=round(d, 1), lat=st.lat, lon=st.lon)
        return True

    # ------------------------------------------------------------------ decision
    def _start_node(self, st) -> Optional[int]:
        def score(n):
            d = geo.distance_m(st.lat, st.lon, n.lat, n.lon)
            behind = d > 15.0 and abs(geo.wrap180(
                geo.bearing_deg(st.lat, st.lon, n.lat, n.lon) - st.heading_true)) > 100.0
            return d + (150.0 if behind else 0.0)
        pts = [n for n in self.graph.nodes.values() if n.kind == "point"]
        return min(pts, key=score).id if pts else None

    def _ahead(self, st, route: list) -> bool:
        """The route can be driven from here without turning round (first leg and every later corner)."""
        prev, course, limit = (st.lat, st.lon), st.heading_true, 100.0
        for p in self.graph.route_latlon(route):
            if geo.distance_m(*prev, *p) <= 12.0:
                continue
            brg = geo.bearing_deg(*prev, *p)
            if abs(geo.wrap180(brg - course)) > limit:
                return False
            prev, course, limit = p, brg, 135.0
            if any(self.graph.nodes[i].is_hold and self.graph.nodes[i].latlon == p for i in route):
                return True                        # beyond the hold the back-taxi turns on the runway
        return True

    def _fits_path(self, route: list) -> bool:
        pts = self.graph.route_latlon(route)
        return all(abs(_line_distance_m(la, lo, pts) - d) <= 20.0 for la, lo, d in self._path)

    def update(self, st, ident: str) -> bool:
        g = self.graph
        ident = norm_name(ident)
        if g is None or self._switches >= 2 or len(g.runway_holds.get(ident, [])) < 2:
            return False
        now = self.clock()
        new_path = self._taxipath(st, now)
        seen = self._marker(st, now)
        if not new_path and seen is None:
            return False
        holds = g.runway_holds[ident]
        start = self._start_node(st)
        if start is None:
            return False
        current = g.preferred_holds.get(ident)
        if current is None:
            current = g.runway_hold(ident, start)
        choice, why = None, ""
        if seen is not None:
            lat, lon, m = seen
            tol = 15.0 + 0.08 * m                  # the marker is rounded to 0.01 NM (19 m)
            fits = [h for h in holds if abs(geo.distance_m(lat, lon, *g.nodes[h].latlon) - m) <= tol]
            self.log("holdshort_marker", metres=round(m), fits=fits)
            vote = fits[0] if len(fits) == 1 else None
            if vote is not None and vote == self._last_vote:        # two readings in a row agree
                choice, why = vote, "marker"
            self._last_vote = vote
        if choice is None and len(self._path) == 3 and not self._fits_path(g.route_via_hold(start, ident, current)):
            fits = [h for h in holds if h != current
                    and self._ahead(st, r := g.route_via_hold(start, ident, h)) and r and self._fits_path(r)]
            if len(fits) == 1:
                choice, why = fits[0], "taxipath"
        if choice is None or choice == current:
            return False
        route = g.route_via_hold(start, ident, choice)
        if not route or not self._ahead(st, route) or not self._fits_path(route):
            if choice != self._ignored:
                self._ignored = choice
                self.log("game_route_ignored", hold=choice, why=why)
            return False
        g.preferred_holds[ident] = choice
        self._switches += 1
        self.log("game_route", hold=choice, was=current, why=why)
        return True
