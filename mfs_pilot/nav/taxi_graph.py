"""Airport taxi network: graph, routing, clearance parsing, smooth waypoint generation.

Pure Python, no simulator needed. Built from facility data by
``mfs_pilot.nav.facility.build_graph`` or loaded from JSON (profiles/airports/ICAO.json).
"""
from __future__ import annotations

import heapq
import itertools
import json
import math
import os
import re
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple, Union

from .. import geo
from ..geo import R_EARTH_M, bearing_deg, distance_m, to_local, wrap180

LatLon = Tuple[float, float]

# SimConnect taxi point types: 1 normal, 2 hold short, 3 ILS hold short, 4/5 same but no-draw
HOLD_TYPES = (2, 3, 4, 5)


@dataclass
class Node:
    id: int
    lat: float
    lon: float
    kind: str = "point"        # "point" | "parking"
    ptype: int = 1             # taxi point type (points only)
    label: str = ""            # parking label, e.g. "GATE_A 12"
    heading: float = 0.0       # parking heading (deg true)
    radius: float = 0.0        # parking radius (m)
    spot_type: int = 0         # parking TYPE enum (ramp / gate size)

    @property
    def is_hold(self) -> bool:
        return self.kind == "point" and self.ptype in HOLD_TYPES

    @property
    def latlon(self) -> LatLon:
        return (self.lat, self.lon)


@dataclass
class Edge:
    a: int
    b: int
    name: str = ""             # taxiway letter(s), "" if unnamed, "RW09" style for runway edges
    width: float = 20.0
    kind: str = "taxi"         # "taxi" | "runway" | "parking" | "path"
    length: float = 0.0

    def other(self, n: int) -> int:
        return self.b if n == self.a else self.a


# ---------------------------------------------------------------------------------------------
# local-frame helpers + corner filleting (exposed for tests and the controller)
# ---------------------------------------------------------------------------------------------

def from_local(lat0: float, lon0: float, e: float, n: float) -> LatLon:
    lat = lat0 + math.degrees(n / R_EARTH_M)
    lon = lon0 + math.degrees(e / (R_EARTH_M * math.cos(math.radians(lat0))))
    return lat, lon


def fillet_path(pts: Sequence[Tuple[float, float]], radius: float = 15.0, step: float = 2.0,
                min_turn_deg: float = 2.0, max_turn_deg: float = 150.0) -> List[Tuple[float, float]]:
    """Round the corners of an (x=east, y=north) polyline with circular arcs.

    The arc is tangent to both legs. If the legs are too short for the full radius the radius is
    reduced for that corner (never overlaps the neighbouring corner). Turns sharper than
    ``max_turn_deg`` are left as pointed vertices (the aircraft cannot do them anyway - the
    router penalises them). Output is densified to roughly ``step`` metres.
    """
    pts = _dedupe(list(pts))
    n = len(pts)
    if n < 3:
        return _densify(pts, step)
    seg_len, units = [], []
    for i in range(n - 1):
        dx, dy = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
        L = math.hypot(dx, dy)
        seg_len.append(L)
        units.append((dx / L, dy / L))
    defl = [0.0] * n
    tan_len = [0.0] * n
    for i in range(1, n - 1):
        (ux1, uy1), (ux2, uy2) = units[i - 1], units[i]
        c = max(-1.0, min(1.0, ux1 * ux2 + uy1 * uy2))
        d = math.acos(c)
        defl[i] = d
        if math.radians(min_turn_deg) <= d <= math.radians(max_turn_deg):
            tan_len[i] = radius * math.tan(d / 2)
    for i in range(n - 1):                      # share each leg between its two corners
        s = tan_len[i] + tan_len[i + 1]
        if s > seg_len[i] * 0.999:
            f = seg_len[i] * 0.999 / s
            tan_len[i] *= f
            tan_len[i + 1] *= f
    out: List[Tuple[float, float]] = [pts[0]]
    for i in range(1, n - 1):
        t = tan_len[i]
        if t <= 1e-6:
            out.append(pts[i])
            continue
        d = defl[i]
        (ux1, uy1), (ux2, uy2) = units[i - 1], units[i]
        r = t / math.tan(d / 2)
        px, py = pts[i]
        ax, ay = px - ux1 * t, py - uy1 * t
        bx, by = px + ux2 * t, py + uy2 * t
        mx, my = ux2 - ux1, uy2 - uy1
        ml = math.hypot(mx, my)
        dist_c = r / math.cos(d / 2)
        cx, cy = px + mx / ml * dist_c, py + my / ml * dist_c
        sign = 1.0 if (ux1 * uy2 - uy1 * ux2) > 0 else -1.0   # +1 = left turn = CCW
        a0 = math.atan2(ay - cy, ax - cx)
        n_arc = max(2, int(math.ceil(r * d / max(step, 0.1))))
        for k in range(n_arc + 1):
            ang = a0 + sign * d * k / n_arc
            out.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    out.append(pts[-1])
    return _densify(_dedupe(out), step)


def _dedupe(pts, eps=0.05):
    out = []
    for p in pts:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > eps:
            out.append(p)
    return out


def _densify(pts, step):
    if len(pts) < 2:
        return list(pts)
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        k = int(L // step)
        for j in range(1, k + 1):
            f = j * step / L
            if f < 0.999:
                out.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
        out.append(b)
    return out


# ---------------------------------------------------------------------------------------------
# clearance text parsing
# ---------------------------------------------------------------------------------------------
_NATO = {"alpha": "A", "alfa": "A", "bravo": "B", "charlie": "C", "delta": "D", "echo": "E",
         "foxtrot": "F", "golf": "G", "hotel": "H", "india": "I", "juliet": "J", "juliett": "J",
         "kilo": "K", "lima": "L", "mike": "M", "november": "N", "oscar": "O", "papa": "P",
         "quebec": "Q", "romeo": "R", "sierra": "S", "tango": "T", "uniform": "U", "victor": "V",
         "whiskey": "W", "xray": "X", "x-ray": "X", "yankee": "Y", "zulu": "Z"}
_DIGITS = {"zero": "0", "one": "1", "two": "2", "three": "3", "tree": "3", "four": "4",
           "five": "5", "fife": "5", "six": "6", "seven": "7", "eight": "8", "nine": "9",
           "niner": "9"}


def norm_name(s: str) -> str:
    return re.sub(r"[\s_-]+", "", s or "").upper()


def parse_taxi_clearance(text: str) -> Tuple[List[str], Optional[str]]:
    """'taxi via Alpha, B 3 and C, hold short runway two seven left' -> (['A','B3','C'], '27L').

    Accepts letters/NATO words/digit words. Returns (taxiway names in order, hold-short runway or None).
    """
    t = text.lower().replace(",", " ").replace(".", " ")
    hold = None
    m = re.search(r"hold(?:ing)?\s+short\s+(?:of\s+)?(?:runway\s+)?(.*)$", t)
    if m:
        hold = _runway_from_tokens(m.group(1).split())
        t = t[:m.start()]
    t = re.sub(r"^.*?\b(?:via|taxiway|taxiways)\b", "", t) if re.search(r"\b(via|taxiways?)\b", t) else t
    names: List[str] = []
    for tok in t.split():
        if tok in ("and", "then", "taxi", "to", "via", "the", "taxiway", "taxiways"):
            continue
        if tok in _NATO:
            names.append(_NATO[tok])
        elif tok in _DIGITS or tok.isdigit():
            d = _DIGITS.get(tok, tok)
            if names and names[-1][-1:].isalpha() and len(names[-1]) <= 2:
                names[-1] += d
        elif re.fullmatch(r"[a-z]\d?", tok):
            names.append(tok.upper())
        elif re.fullmatch(r"[a-z]{2}\d?", tok) and tok not in ("of", "on", "at", "to", "by"):
            names.append(tok.upper())
    return names, hold


def _runway_from_tokens(toks: List[str]) -> Optional[str]:
    digits, des = "", ""
    for tok in toks:
        if tok in _DIGITS:
            digits += _DIGITS[tok]
        elif tok.isdigit():
            digits += tok
        elif tok in ("left", "l"):
            des = "L"
        elif tok in ("right", "r"):
            des = "R"
        elif tok in ("center", "centre", "c"):
            des = "C"
        else:
            m = re.fullmatch(r"(\d{1,2})([lrc]?)", tok)
            if m:
                digits, des = m.group(1), m.group(2).upper()
    if not digits:
        return None
    return f"{int(digits[:2]):02d}{des}"


# ---------------------------------------------------------------------------------------------
class TaxiGraph:
    def __init__(self, icao: str = "", ref_lat: float = 0.0, ref_lon: float = 0.0):
        self.icao = icao
        self.ref = (ref_lat, ref_lon)
        self.nodes: Dict[int, Node] = {}
        self.edges: List[Edge] = []
        self.adj: Dict[int, List[Tuple[int, Edge]]] = {}
        self.runways: Dict[str, dict] = {}        # ident -> {lat,lon (threshold), heading, length_m, width_m, ...}
        self.runway_holds: Dict[str, List[int]] = {}  # ident -> hold-short node ids
        self.preferred_holds: Dict[str, int] = {}     # ident -> hold the game asked for (ui.arrows)

    # --- construction --------------------------------------------------------------------
    def add_node(self, lat: float, lon: float, node_id: Optional[int] = None, **kw) -> int:
        nid = node_id if node_id is not None else (max(self.nodes) + 1 if self.nodes else 0)
        self.nodes[nid] = Node(nid, lat, lon, **kw)
        self.adj.setdefault(nid, [])
        return nid

    def add_edge(self, a: int, b: int, name: str = "", width: float = 20.0, kind: str = "taxi") -> Optional[Edge]:
        if a == b or a not in self.nodes or b not in self.nodes:
            return None
        for _, e in self.adj[a]:                     # no duplicate edges
            if e.other(a) == b and e.name == norm_name(name):
                return e
        na, nb = self.nodes[a], self.nodes[b]
        e = Edge(a, b, norm_name(name), width, kind, distance_m(na.lat, na.lon, nb.lat, nb.lon))
        self.edges.append(e)
        self.adj[a].append((b, e))
        self.adj[b].append((a, e))
        return e

    def add_runway(self, ident: str, lat: float, lon: float, heading: float, length_m: float,
                   width_m: float = 30.0, **extra) -> None:
        """Register one runway END (threshold position + takeoff heading)."""
        self.runways[ident] = dict(ident=ident, lat=lat, lon=lon, heading=heading,
                                   length_m=length_m, width_m=width_m, **extra)

    def finalize(self, hold_lateral_m: float = 120.0) -> None:
        """Associate hold-short nodes with runway ends (call after nodes/runways are added)."""
        self.runway_holds = {k: [] for k in self.runways}
        for n in self.nodes.values():
            if not n.is_hold:
                continue
            best, best_d = None, 1e18
            for ident, rw in self.runways.items():
                along, cross = _along_cross(rw, n.lat, n.lon)
                if abs(cross) <= hold_lateral_m and -hold_lateral_m <= along <= rw["length_m"] + hold_lateral_m:
                    # prefer the end whose threshold the node is nearer to
                    d = math.hypot(along, cross)
                    if d < best_d:
                        best, best_d = ident, d
            if best is not None:
                self.runway_holds[best].append(n.id)

    # --- queries ---------------------------------------------------------------------------
    def nearest_node(self, lat: float, lon: float, kinds: Iterable[str] = ("point",),
                     max_m: Optional[float] = None, exclude: Optional[Set[int]] = None
                     ) -> Optional[Tuple[int, float]]:
        kinds = tuple(kinds)
        best, bd = None, 1e18
        for n in self.nodes.values():
            if n.kind not in kinds or (exclude and n.id in exclude):
                continue
            d = distance_m(lat, lon, n.lat, n.lon)
            if d < bd:
                best, bd = n.id, d
        if best is None or (max_m is not None and bd > max_m):
            return None
        return best, bd

    def parking_spots(self) -> List[Node]:
        return [n for n in self.nodes.values() if n.kind == "parking"]

    def find_parking(self, query: Union[int, str]) -> Optional[int]:
        if isinstance(query, int):
            return query if query in self.nodes and self.nodes[query].kind == "parking" else None
        q = norm_name(query)
        for n in self.parking_spots():
            if norm_name(n.label) == q:
                return n.id
        for n in self.parking_spots():
            if q and q in norm_name(n.label):
                return n.id
        return None

    def _snap(self, p: Union[int, LatLon]) -> int:
        if isinstance(p, int):
            return p
        r = self.nearest_node(p[0], p[1])
        if r is None:
            raise ValueError("graph has no taxi nodes")
        return r[0]

    # --- routing ---------------------------------------------------------------------------
    def route(self, start: Union[int, LatLon], goal: Union[int, LatLon, Iterable[int]],
              runway_penalty: float = 8.0) -> List[int]:
        """Least-cost node route (A*/Dijkstra with turn penalties). Runway edges cost
        ``runway_penalty`` x length so taxi routes avoid runways unless necessary.
        Parking nodes are only entered/left as route start or goal. [] if unreachable."""
        s = self._snap(start)
        if isinstance(goal, (int, tuple)):
            goals = {self._snap(goal)}   # type: ignore[arg-type]
        else:
            goals = set(goal)            # type: ignore[arg-type]
        if s in goals:
            return [s]
        h_goal = self.nodes[next(iter(goals))] if len(goals) == 1 else None
        allowed_parking = goals | {s}
        cnt = itertools.count()
        heap = [(0.0, next(cnt), 0.0, s, -1)]
        parent: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {(s, -1): None}
        best: Dict[Tuple[int, int], float] = {(s, -1): 0.0}
        while heap:
            _, _, g, node, prev = heapq.heappop(heap)
            if best.get((node, prev), 1e18) < g - 1e-9:
                continue
            if node in goals:
                out, st = [], (node, prev)
                while st is not None:
                    out.append(st[0])
                    st = parent[st]
                return out[::-1]
            nn = self.nodes[node]
            for nbr, e in self.adj[node]:
                if self.nodes[nbr].kind == "parking" and nbr not in allowed_parking:
                    continue
                if nn.kind == "parking" and node not in allowed_parking:
                    continue
                cost = e.length * (runway_penalty if e.kind == "runway" else 1.0)
                if prev >= 0 and nbr != prev:
                    cost += self._turn_penalty(prev, node, nbr)
                elif prev >= 0 and nbr == prev:
                    cost += 600.0                        # reversing direction
                ng = g + cost
                st = (nbr, node)
                if ng < best.get(st, 1e18) - 1e-9:
                    best[st] = ng
                    parent[st] = (node, prev)
                    h = distance_m(self.nodes[nbr].lat, self.nodes[nbr].lon, h_goal.lat, h_goal.lon) if h_goal else 0.0
                    heapq.heappush(heap, (ng + h, next(cnt), ng, nbr, node))
        return []

    def _turn_penalty(self, prev: int, node: int, nxt: int) -> float:
        p, n, x = self.nodes[prev], self.nodes[node], self.nodes[nxt]
        d = abs(wrap180(bearing_deg(n.lat, n.lon, x.lat, x.lon) - bearing_deg(p.lat, p.lon, n.lat, n.lon)))
        if d < 100:
            return 0.0
        if d < 150:
            return (d - 100.0) / 50.0 * 60.0
        return 400.0

    def route_by_names(self, start: Union[int, LatLon], names: Sequence[str],
                       until: Optional[Iterable[int]] = None) -> List[int]:
        """Follow a clearance 'A B C': move along taxiways in the given order.

        Ends when on the last taxiway at a node in ``until`` (e.g. a hold-short node) or, if
        ``until`` is None, at the end of the last taxiway (dead end for that name).
        """
        names = [norm_name(n) for n in names if n]
        if not names:
            return []
        s = self._snap(start)
        until_set = set(until) if until is not None else None
        last = len(names) - 1
        cnt = itertools.count()
        heap = [(0.0, next(cnt), s, -1, -1)]          # cost, tie, node, prev_node, name idx
        parent: Dict[Tuple[int, int, int], Optional[Tuple[int, int, int]]] = {(s, -1, -1): None}
        best: Dict[Tuple[int, int, int], float] = {(s, -1, -1): 0.0}
        while heap:
            g, _, node, prev, i = heapq.heappop(heap)
            if best.get((node, prev, i), 1e18) < g - 1e-9:
                continue
            if i == last:
                if until_set is not None:
                    done = node in until_set
                else:
                    done = not any(e.name == names[last] and nbr != prev for nbr, e in self.adj[node])
                if done:
                    out, st = [], (node, prev, i)
                    while st is not None:
                        out.append(st[0])
                        st = parent[st]
                    return out[::-1]
            for nbr, e in self.adj[node]:
                if nbr == prev or e.kind == "parking":
                    continue
                if i >= 0 and e.name == names[i]:
                    ni = i
                elif i < last and e.name == names[i + 1]:
                    ni = i + 1
                else:
                    continue
                cost = e.length * (8.0 if e.kind == "runway" else 1.0)
                if prev >= 0:
                    cost += self._turn_penalty(prev, node, nbr)
                ng = g + cost
                st = (nbr, node, ni)
                if ng < best.get(st, 1e18) - 1e-9:
                    best[st] = ng
                    parent[st] = (node, prev, i)
                    heapq.heappush(heap, (ng, next(cnt), nbr, node, ni))
        return []

    def runway_entry(self, ident: str) -> Optional[int]:
        """Graph node closest to the runway threshold (where line-up starts)."""
        rw = self.runways.get(ident)
        if not rw:
            return None
        r = self.nearest_node(rw["lat"], rw["lon"])
        return r[0] if r else None

    def _runway_join(self, node: int, rw: dict) -> Tuple[float, float]:
        """Where the pavement from ``node`` first reaches the runway: (metres along the runway from the
        threshold, taxi metres to get there). A node with no way there counts from its own position."""
        half = rw.get("width_m", 30.0) / 2.0
        heap, seen = [(0.0, node)], set()
        while heap:
            d, i = heapq.heappop(heap)
            if i in seen:
                continue
            seen.add(i)
            along, cross = _along_cross(rw, self.nodes[i].lat, self.nodes[i].lon)
            runway_node = any(e.kind == "runway" for _, e in self.adj[i])
            if (runway_node or abs(cross) <= half) and -60.0 <= along <= rw["length_m"] + 60.0:
                return along, d
            for nbr, e in self.adj[i]:
                if nbr not in seen and e.kind != "parking" and self.nodes[nbr].kind != "parking":
                    heapq.heappush(heap, (d + e.length, nbr))
        along, cross = _along_cross(rw, self.nodes[node].lat, self.nodes[node].lon)
        return along, abs(cross)

    def runway_hold(self, ident: str, start: Union[int, LatLon, None] = None) -> Optional[int]:
        """The hold-short node for a full-length departure from runway end ``ident``, or None.

        The connector that joins the runway nearest the threshold wins; how near the hold node itself
        is to the threshold does not (an angled connector can start there and join far down). Among
        connectors within 50 m of that one: the side of ``start`` first, then the line nearest the runway.
        """
        ident = norm_name(ident)
        holds = self.runway_holds.get(ident)
        if not holds:
            return None
        rw = self.runways[ident]
        side = 0.0
        if start is not None:
            lat, lon = self.nodes[start].latlon if isinstance(start, int) else start
            cross = _along_cross(rw, lat, lon)[1]
            if abs(cross) > rw.get("width_m", 30.0) / 2.0:
                side = math.copysign(1.0, cross)
        join = {i: self._runway_join(i, rw) for i in holds}
        first = min(a for a, _ in join.values())

        def rank(i: int):
            cross = _along_cross(rw, self.nodes[i].lat, self.nodes[i].lon)[1]
            return (side * cross < 0.0, join[i][1])

        return min((i for i in holds if join[i][0] <= first + 50.0), key=rank)

    def on_runway(self, ident: str, p: LatLon) -> bool:
        """Is ``p`` on the pavement of the runway strip with end ``ident``?"""
        rw = self.runways[ident]
        along, cross = _along_cross(rw, *p)
        return abs(cross) <= rw.get("width_m", 30.0) / 2.0 + 1.0 and -60.0 <= along <= rw["length_m"] + 60.0

    def runway_stops(self, pts: Sequence[LatLon], dep: str = "") -> List[Tuple[float, LatLon, bool, str]]:
        """Where a taxi polyline has to stop before it goes onto a runway (any runway, each entry).

        -> (metres along ``pts``, stop point, True if the point is a hold node, runway ident), sorted.
        The stop is the airport's hold node on that connector, else a safe distance from the centre
        line (about 60 m, scaled by width). Starting on the pavement is not an entry."""
        dist = [0.0]
        for a, b in zip(pts, pts[1:]):
            dist.append(dist[-1] + distance_m(*a, *b))
        holds = [n.latlon for n in self.nodes.values() if n.is_hold]
        strips: List[str] = []
        for ident in sorted(self.runways, key=lambda k: k != dep):      # one end per strip, ours first
            rw, seen = self.runways[ident], False
            for k in strips:
                along, cross = _along_cross(self.runways[k], rw["lat"], rw["lon"])
                seen = seen or (abs(cross) < 10.0 and -50.0 <= along <= self.runways[k]["length_m"] + 50.0)
            if not seen:
                strips.append(ident)
        out = []
        for ident in strips:
            rw = self.runways[ident]
            half = rw.get("width_m", 30.0) / 2.0
            safe = min(90.0, max(45.0, half + 47.5))
            ac = [_along_cross(rw, *p) for p in pts]
            on = [self.on_runway(ident, p) for p in pts]
            for i in range(len(pts) - 1):
                (a0, c0), (a1, c1) = ac[i], ac[i + 1]
                jumps = c0 * c1 < 0 and abs(c0) > half + 1.0 and abs(c1) > half + 1.0 \
                    and -60.0 <= a0 + (a1 - a0) * c0 / (c0 - c1) <= rw["length_m"] + 60.0
                if on[i] or not (on[i + 1] or jumps):
                    continue
                side = 1.0 if c0 >= 0 else -1.0
                stop = None
                for j in range(i, -1, -1):                              # hold node on this connector
                    off = side * ac[j][1]
                    if off > 130.0 or off <= 0.0:
                        break
                    if off >= half + 5.0 and any(distance_m(*pts[j], *h) < 2.0 for h in holds):
                        stop = (dist[j], pts[j], True)
                        break
                if stop is None:
                    for j in range(i, -1, -1):                          # else the safe distance
                        u, v = side * ac[j][1], side * ac[j + 1][1]
                        if u >= safe > v:
                            f = (u - safe) / (u - v)
                            (la, lo), (lb, lp) = pts[j], pts[j + 1]
                            stop = (dist[j] + f * (dist[j + 1] - dist[j]), (la + (lb - la) * f, lo + (lp - lo) * f), False)
                            break
                if stop is None:                                        # already closer than that
                    j = i if side * c0 > half + 8.0 else 0
                    stop = (dist[j], pts[j], False)
                out.append(stop + (ident,))
        return sorted(out, key=lambda s: s[0])

    def route_to_runway(self, start: Union[int, LatLon], ident: str, line_up: bool = False) -> List[int]:
        """Route to the hold-short node of runway end ``ident`` (see :meth:`runway_hold`). With ``line_up`` the
        route continues onto the runway entry node. Falls back to the node nearest the threshold
        if the airport has no associated hold-short nodes. [] if unreachable/unknown."""
        ident = norm_name(ident)
        holds = self.runway_holds.get(ident, [])
        if self.preferred_holds.get(ident) in holds:
            r = self.route_via_hold(start, ident, self.preferred_holds[ident])
            if r:
                holds = []                      # done: only the line-up tail below may still be added
        else:
            r = []
        if r:
            pass
        elif holds:
            # full length: the hold point at the runway end, not an intersection half way (the game's
            # missions want that one too); any other hold only if the end one cannot be reached
            r = self.route(start, [self.runway_hold(ident, start)]) or self.route(start, holds)
        else:
            e = self.runway_entry(ident)
            r = self.route(start, e) if e is not None else []
        if r and line_up:
            e = self.runway_entry(ident)
            if e is not None and e != r[-1]:
                tail = self.route(r[-1], e, runway_penalty=1.0)
                r = r + tail[1:]
        return r

    def route_via_hold(self, start: Union[int, LatLon], ident: str, hold: int) -> List[int]:
        """Route to one particular hold of runway ``ident``. A hold at the start of the runway ends there.
        A hold further down (intersection) continues through it onto the runway and back-taxis to the
        threshold, so the take-off still has the full length. [] if that is not possible."""
        ident = norm_name(ident)
        rw, entry = self.runways.get(ident), self.runway_entry(ident)
        r = self.route(start, hold)
        if not rw or entry is None or not r or self._runway_join(hold, rw)[0] <= 400.0:
            return r
        came_from = r[-2] if len(r) > 1 else None          # carry on through the hold, never back
        heap, seen = [(0.0, hold, [hold])], set()
        while heap:
            d, i, path = heapq.heappop(heap)
            if i in seen:
                continue
            seen.add(i)
            if any(e.kind == "runway" for _, e in self.adj[i]) or self.on_runway(ident, self.nodes[i].latlon):
                back = self.route(i, entry, runway_penalty=1.0)
                return r + path[1:] + back[1:] if back else []
            for nbr, e in self.adj[i]:
                if nbr != came_from and nbr not in seen and e.kind != "parking" and self.nodes[nbr].kind != "parking":
                    heapq.heappush(heap, (d + e.length, nbr, path + [nbr]))
        return []

    def route_to_parking(self, start: Union[int, LatLon], spot: Union[int, str, None] = None) -> List[int]:
        """Route to a parking spot (id or label). ``None`` = nearest parking by route cost."""
        if spot is None:
            goals = [n.id for n in self.parking_spots()]
            return self.route(start, goals) if goals else []
        pid = self.find_parking(spot)
        return self.route(start, pid) if pid is not None else []

    # --- waypoint generation --------------------------------------------------------------
    def route_latlon(self, route: Sequence[int]) -> List[LatLon]:
        return [(self.nodes[i].lat, self.nodes[i].lon) for i in route]

    def route_waypoints(self, route: Sequence[int], radius_m: float = 15.0, step_m: float = 2.0,
                        start: Optional[LatLon] = None, end: Optional[LatLon] = None) -> List[LatLon]:
        """Node route -> densified lat/lon waypoints with corners filleted at ``radius_m``.
        ``start`` (e.g. the aircraft position) is prepended and ``end`` appended if > 3 m away."""
        pts = self.route_latlon(route)
        if start is not None and (not pts or distance_m(*start, *pts[0]) > 3.0):
            pts = [start] + pts
        if end is not None and (not pts or distance_m(*end, *pts[-1]) > 3.0):
            pts = pts + [end]
        return fillet_latlon(pts, radius_m, step_m)

    # --- (de)serialisation ------------------------------------------------------------------
    def to_dict(self) -> dict:
        return {
            "version": 1, "icao": self.icao, "ref": list(self.ref),
            "nodes": [dict(id=n.id, lat=n.lat, lon=n.lon, kind=n.kind, ptype=n.ptype, label=n.label,
                           heading=n.heading, radius=n.radius, spot_type=n.spot_type)
                      for n in self.nodes.values()],
            "edges": [dict(a=e.a, b=e.b, name=e.name, width=e.width, kind=e.kind) for e in self.edges],
            "runways": list(self.runways.values()),
        }

    @classmethod
    def from_dict(cls, d: dict) -> "TaxiGraph":
        g = cls(d.get("icao", ""), *d.get("ref", (0.0, 0.0)))
        for n in d["nodes"]:
            g.add_node(n["lat"], n["lon"], node_id=n["id"], kind=n.get("kind", "point"),
                       ptype=n.get("ptype", 1), label=n.get("label", ""), heading=n.get("heading", 0.0),
                       radius=n.get("radius", 0.0), spot_type=n.get("spot_type", 0))
        for e in d["edges"]:
            g.add_edge(e["a"], e["b"], e.get("name", ""), e.get("width", 20.0), e.get("kind", "taxi"))
        for rw in d.get("runways", []):
            rw = dict(rw)
            g.add_runway(rw.pop("ident"), rw.pop("lat"), rw.pop("lon"), rw.pop("heading"),
                         rw.pop("length_m"), rw.pop("width_m", 30.0), **rw)
        g.finalize()
        return g

    def save(self, path: str) -> None:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=1)
        os.replace(tmp, path)

    @classmethod
    def load(cls, path: str) -> "TaxiGraph":
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))


def fillet_latlon(pts: Sequence[LatLon], radius_m: float = 15.0, step_m: float = 2.0) -> List[LatLon]:
    """lat/lon wrapper around :func:`fillet_path` (local frame at the first point)."""
    if not pts:
        return []
    lat0, lon0 = pts[0]
    xy = [to_local(lat0, lon0, la, lo) for la, lo in pts]
    return [from_local(lat0, lon0, x, y) for x, y in fillet_path(xy, radius_m, step_m)]


def _along_cross(rw: dict, lat: float, lon: float) -> Tuple[float, float]:
    e, n = to_local(rw["lat"], rw["lon"], lat, lon)
    c = math.radians(rw["heading"])
    return n * math.cos(c) + e * math.sin(c), e * math.cos(c) - n * math.sin(c)
