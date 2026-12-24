"""Scan the flight that is ALREADY loaded in the sim (career job started in the game). No OCR.

Sources, in priority order (``ScanResult.summary["source"]``):
  1. ``gps``   GPS flight-plan SimVars (see sim/scan_vars.py for what MSFS really exposes: only
               prev/next waypoint, waypoint count, index, distance, ETE - never the full list).
  2. ``pln``   the newest .pln / .flt on disk that matches the aircraft position. When the GPS vars
               confirm it the source is ``gps+pln``.
  3. ``guess`` nearest known airport + GPS next-waypoint ICAO. ALWAYS flagged in ``problems``.

``scan_loaded_flight`` never raises: on any failure it returns ``found=False`` with a problem text.
"""
from __future__ import annotations

import os
import math
import re
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

from . import geo
from .sim.scan_vars import gps_summary, read_scan_vars
from .types import Aircraft, Plan, Runway, Waypoint
from .weather import Weather, choose_runway, read_weather

M_PER_NM = 1852.0
FT_PER_M = 3.28084
_DESIG_CODE = {"LEFT": "L", "RIGHT": "R", "CENTER": "C", "L": "L", "R": "R", "C": "C"}


# ------------------------------------------------------------------------------------------
# Result
# ------------------------------------------------------------------------------------------
@dataclass
class ScanResult:
    found: bool = False
    plan: Optional[Plan] = None
    aircraft: Optional[Aircraft] = None
    weather: Weather = field(default_factory=Weather)
    fuel_gal: float = 0.0
    problems: list = field(default_factory=list)
    summary: dict = field(default_factory=dict)


# ------------------------------------------------------------------------------------------
# .pln parsing (pure functions)
# ------------------------------------------------------------------------------------------
def _dms(part: str) -> Optional[float]:
    """'N47° 1' 3.00"' -> 47.0175 ; also 'S33.5' and 'W122° 30''. None if unparseable."""
    part = part.strip().replace("\u00b0", " ").replace("\ufffd", " ").replace("?", " ")
    m = re.match(r"^([NSEWnsew])\s*(\d+(?:\.\d+)?)(?:\s*[^\d\s.]*\s*(\d+(?:\.\d+)?))?(?:\s*[^\d\s.]*\s*(\d+(?:\.\d+)?))?",
                 part)
    if not m:
        return None
    hemi = m.group(1).upper()
    deg = float(m.group(2))
    minutes = float(m.group(3)) if m.group(3) else 0.0
    seconds = float(m.group(4)) if m.group(4) else 0.0
    v = deg + minutes / 60.0 + seconds / 3600.0
    return -v if hemi in "SW" else v


def parse_lla(text: Optional[str]) -> Optional[tuple]:
    """MSFS WorldPosition 'N47° 1' 3.00",E8° 3' 4.00",+000500.00' -> (lat, lon, alt_ft|None)."""
    if not text:
        return None
    parts = [p.strip() for p in text.strip().split(",")]
    if len(parts) < 2:
        return None
    lat, lon = _dms(parts[0]), _dms(parts[1])
    if lat is None or lon is None or abs(lat) > 90 or abs(lon) > 180:
        return None
    alt = None
    if len(parts) >= 3:
        try:
            alt = float(parts[2].replace("+", ""))
        except ValueError:
            alt = None
    return lat, lon, alt


def _ftxt(el, tag: str) -> str:
    if el is None:
        return ""
    c = el.find(tag)
    return (c.text or "").strip() if c is not None and c.text else ""


def _runway_ident(number: str, designator: str) -> Optional[str]:
    m = re.match(r"^\s*(\d{1,2})", number or "")
    if not m:
        return None
    n = int(m.group(1))
    if not 1 <= n <= 36:
        return None
    return f"{n:02d}{_DESIG_CODE.get((designator or '').strip().upper(), '')}"


def parse_pln(text: str) -> Optional[dict]:
    """Parse an MSFS .pln (FS2020/2024 flight plan XML). Tolerant; None if no plan found."""
    if not text:
        return None
    text = text.lstrip("\ufeff")
    i = text.find("<")
    if i > 0:
        text = text[i:]
    text = re.sub(r"^<\?xml[^>]*\?>", "", text.lstrip())
    root = None
    for candidate in (text, re.sub(r"&(?!(?:amp|lt|gt|quot|apos|#\d+);)", "&amp;", text)):
        try:
            root = ET.fromstring(candidate)
            break
        except ET.ParseError:
            continue
    if root is None:
        return None
    fp = root if root.tag == "FlightPlan.FlightPlan" else root.find(".//FlightPlan.FlightPlan")
    if fp is None:
        fp = root
    wps = []
    for w in fp.findall("ATCWaypoint"):
        pos = parse_lla(_ftxt(w, "WorldPosition"))
        wps.append({
            "id": (w.get("id") or _ftxt(w.find("ICAO"), "ICAOIdent") or "").strip(),
            "type": _ftxt(w, "ATCWaypointType"),
            "lat": pos[0] if pos else None, "lon": pos[1] if pos else None,
            "alt_ft": pos[2] if pos else None,
            "airway": _ftxt(w, "ATCAirway"),
            "runway": _runway_ident(_ftxt(w, "RunwayNumberFP"), _ftxt(w, "RunwayDesignatorFP")),
            "approach_type": _ftxt(w, "ApproachTypeFP"),
            "approach_runway": _runway_ident(_ftxt(w, "ApproachRunwayNumberFP") or _ftxt(w, "RunwayNumberFP"),
                                              _ftxt(w, "ApproachRunwayDesignatorFP") or _ftxt(w, "RunwayDesignatorFP")),
        })
    if not wps and not _ftxt(fp, "DepartureID"):
        return None
    try:
        cruise = float(_ftxt(fp, "CruisingAlt") or 0) or None
    except ValueError:
        cruise = None
    dep_id = _ftxt(fp, "DepartureID") or (wps[0]["id"] if wps else "")
    dest_id = _ftxt(fp, "DestinationID") or (wps[-1]["id"] if wps else "")
    top_dep_rw = _runway_ident(_ftxt(fp, "RunwayNumberFP"), _ftxt(fp, "RunwayDesignatorFP"))
    return {
        "title": _ftxt(fp, "Title"), "fp_type": _ftxt(fp, "FPType"),
        "cruise_alt_ft": cruise,
        "departure_id": dep_id, "destination_id": dest_id,
        "departure_name": _ftxt(fp, "DepartureName"), "destination_name": _ftxt(fp, "DestinationName"),
        "departure_lla": parse_lla(_ftxt(fp, "DepartureLLA")),
        "destination_lla": parse_lla(_ftxt(fp, "DestinationLLA")),
        "dep_runway": (wps[0]["runway"] if wps and wps[0]["runway"] else top_dep_rw),
        "arr_runway": (wps[-1]["runway"] if len(wps) > 1 else None),
        "approach_type": (wps[-1]["approach_type"] if len(wps) > 1 else ""),
        "waypoints": wps,
    }


def parse_flt_airports(text: str) -> dict:
    """.flt (INI) 'departure_id=EDRP, N49 15.94', E7 29.45', +001240.46' and 'destination_id=...'
    -> {ICAO: (lat, lon, alt_ft|None)}. Career/custom flights carry the airport positions here."""
    out: dict = {}
    for key in ("departure_id", "destination_id"):
        m = re.search(rf"(?im)^\s*{key}\s*=\s*([A-Za-z0-9]{{2,8}})\s*,\s*([^\r\n]+)", text or "")
        if m:
            lla = parse_lla(m.group(2))
            if lla:
                out[m.group(1).upper()] = lla
    return out


def parse_flt_runways(text: str) -> dict:
    """'departure_id=EDQC, ...' + 'departure_runway=12, 0' -> {'EDQC': '12'}. The .flt is what the game
    is actually flying (its arrows lead there); designator 1/2/3 = L/R/C."""
    out: dict = {}
    for side, apt in (("departure", "departure_id"), ("arrival", "destination_id")):
        a = re.search(rf"(?im)^\s*{apt}\s*=\s*([A-Za-z0-9]{{2,8}})", text or "")
        r = re.search(rf"(?im)^\s*{side}_runway\s*=\s*(\d{{1,2}})\s*,\s*(\d)", text or "")
        if a and r and int(r.group(1)) > 0:
            out[a.group(1).upper()] = f"{int(r.group(1)):02d}{ {1: 'L', 2: 'R', 3: 'C'}.get(int(r.group(2)), '')}"
    return out


def parse_flt_hint(text: str) -> dict:
    """Best-effort: .flt (INI) -> {'flightplan': 'x.pln'|None}. The .flt layout varies per version."""
    m = re.search(r"(?im)^\s*(?:flight_?plan(?:_?file)?|ATC_ActiveFlightPlan)\s*=\s*\"?([^\r\n\"]+?\.pln)\"?\s*$", text or "")
    return {"flightplan": m.group(1).strip() if m else None}


# ------------------------------------------------------------------------------------------
# Plan files on disk
# ------------------------------------------------------------------------------------------
_SKIP_DIRS = {"packages", "community", "official", "scenery", "cache", "tmp", "images", "videos",
              "__pycache__", "node_modules", "liveries", "logs"}


def default_plan_dirs() -> list:
    out: list = []
    local = os.environ.get("LOCALAPPDATA")
    roaming = os.environ.get("APPDATA")
    home = Path(os.environ.get("USERPROFILE") or Path.home())
    if local:
        pk = Path(local) / "Packages"
        for pat in ("Microsoft.Limitless_*", "Microsoft.FlightSimulator_*"):
            try:
                out += [p / "LocalState" for p in sorted(pk.glob(pat))]
            except OSError:
                pass
    if roaming:
        out += [Path(roaming) / "Microsoft Flight Simulator 2024", Path(roaming) / "Microsoft Flight Simulator"]
    for docs in (home / "Documents", home / "OneDrive" / "Documents", home / "OneDrive" / "Dokumente"):
        out += [docs / "Flight Plans", docs / "Microsoft Flight Simulator 2024",
                docs / "Microsoft Flight Simulator Files"]
    return [p for p in out if p.is_dir()]


def find_plan_files(dirs=None, max_depth: int = 4, max_files: int = 20000, budget_s: float = 4.0) -> list:
    """.pln / .flt files newest-first (by mtime). Bounded in depth, count and time."""
    dirs = default_plan_dirs() if dirs is None else [Path(d) for d in dirs]
    found, seen, t0 = [], 0, time.monotonic()
    for base in dirs:
        base = Path(base)
        if not base.is_dir():
            continue
        depth0 = len(base.parts)
        for root, subdirs, files in os.walk(base):
            if len(Path(root).parts) - depth0 >= max_depth:
                subdirs[:] = []
            subdirs[:] = [d for d in subdirs if d.lower() not in _SKIP_DIRS]
            for fn in files:
                seen += 1
                if fn.lower().endswith((".pln", ".flt")):
                    p = Path(root) / fn
                    try:
                        found.append((p.stat().st_mtime, p))
                    except OSError:
                        pass
            if seen > max_files or time.monotonic() - t0 > budget_s:
                break
    found.sort(key=lambda t: t[0], reverse=True)
    uniq, out = set(), []
    for _, p in found:
        if str(p) not in uniq:
            uniq.add(str(p))
            out.append(p)
    return out


def _read_text(p: Path) -> str:
    for enc in ("utf-8-sig", "utf-16", "cp1252"):
        try:
            return p.read_text(encoding=enc)
        except (UnicodeError, OSError):
            continue
    return ""


def load_plan_candidates(files: list, limit: int = 8) -> list:
    """[(path, parsed_dict)] for the newest parseable plans (a .flt is followed to its .pln)."""
    out = []
    for p in files:
        if len(out) >= limit:
            break
        p = Path(p)
        text = _read_text(p)
        if p.suffix.lower() == ".flt":
            hint = parse_flt_hint(text).get("flightplan")
            if not hint:
                continue
            cand = Path(hint) if Path(hint).is_absolute() else p.parent / hint
            if not cand.is_file():
                continue
            p, text = cand, _read_text(cand)
        parsed = parse_pln(text)
        if parsed:
            out.append((p, parsed))
    return out


# ------------------------------------------------------------------------------------------
# Airports / runways
# ------------------------------------------------------------------------------------------
@dataclass
class _Ap:
    icao: str
    lat: Optional[float] = None
    lon: Optional[float] = None
    elev_ft: float = 0.0
    runways: list = field(default_factory=list)
    from_db: bool = False


def _default_airports_dir() -> str:
    return str(Path(__file__).resolve().parent.parent / "profiles" / "airports")


def _runways_from_graph(g) -> list:
    out = []
    for ident, r in getattr(g, "runways", {}).items():
        try:
            hdg, ln = float(r["heading"]), float(r["length_m"])
            la, lo = float(r["lat"]), float(r["lon"])
            fl, fo = geo.offset(la, lo, hdg, ln)
            out.append(Runway(icao=g.icao, ident=ident, threshold_lat=la, threshold_lon=lo,
                              heading_true=hdg % 360.0, length_m=ln, width_m=float(r.get("width_m", 30.0)),
                              elevation_ft=float(r.get("alt_m", 0.0) or 0.0) * FT_PER_M,
                              far_lat=fl, far_lon=fo))
        except (KeyError, TypeError, ValueError):
            continue
    return out


def _airport(icao: str, reader, airports_dir: str, hint: Optional[tuple], problems: list) -> _Ap:
    ap = _Ap(icao=icao.upper())
    if hint and hint[0] is not None:
        ap.lat, ap.lon = hint[0], hint[1]
        ap.elev_ft = hint[2] or 0.0
    g = None
    try:
        from .nav.facility import get_graph
        g = get_graph(icao.upper(), airports_dir, reader)
    except Exception as e:  # noqa: BLE001
        if reader is not None:
            problems.append(f"Flughafendaten {icao} nicht lesbar ({type(e).__name__}): Pistenwerte sind ungefaehr.")
    if g is not None:
        ap.lat, ap.lon = g.ref
        ap.runways = _runways_from_graph(g)
        ap.from_db = bool(ap.runways)
        if ap.runways:
            ap.elev_ft = ap.runways[0].elevation_ft
    return ap


def _approx_runway(ap: _Ap, ident: str, problems: list, why: str) -> Runway:
    m = re.match(r"(\d{2})", ident)
    hdg = (int(m.group(1)) * 10.0) % 360.0 if m else 0.0
    length = 1200.0
    lat0, lon0 = (ap.lat, ap.lon) if ap.lat is not None else (0.0, 0.0)
    tl, to = geo.offset(lat0, lon0, (hdg + 180.0) % 360.0, length / 2.0)
    fl, fo = geo.offset(lat0, lon0, hdg, length / 2.0)
    problems.append(f"Piste {ident} bei {ap.icao} nur ungefaehr ({why}); Richtung aus Pistennummer, "
                    "Flughafendaten haben Vorrang sobald verfuegbar.")
    return Runway(icao=ap.icao, ident=ident, threshold_lat=tl, threshold_lon=to, heading_true=hdg,
                  length_m=length, elevation_ft=ap.elev_ft, far_lat=fl, far_lon=fo)


def _pick_runway(ap: _Ap, wanted: Optional[str], role: str, weather: Weather, aim_heading: Optional[float],
                 problems: list) -> Runway:
    label = "Abflug" if role == "dep" else "Landung"
    if wanted:
        for r in ap.runways:
            if r.ident == wanted:
                return r
        if not ap.runways:
            return _approx_runway(ap, wanted, problems, "keine Flughafendaten")
        problems.append(f"{label}piste {wanted} steht im Plan, existiert aber bei {ap.icao} nicht - gewaehlt nach Wind.")
    if ap.runways:
        r = choose_runway(ap.runways, weather) if weather.valid else None
        if r is None and aim_heading is not None:
            r = min(ap.runways, key=lambda q: abs(geo.wrap180(q.heading_true - aim_heading)))
        if r is None:
            r = max(ap.runways, key=lambda q: q.length_m)
        if not wanted:
            problems.append(f"{label}piste nicht im Plan: {r.ident} bei {ap.icao} geraten (Wind/Richtung).")
        return r
    if weather.valid and weather.wind_kt >= 3:
        hdg = weather.wind_dir
    elif aim_heading is not None:
        hdg = aim_heading
    else:
        hdg = 0.0
    n = int(round(hdg / 10.0)) % 36 or 36
    return _approx_runway(ap, f"{n:02d}", problems, f"{label}piste unbekannt und keine Flughafendaten")


# ------------------------------------------------------------------------------------------
# Aircraft / fuel / helpers
# ------------------------------------------------------------------------------------------
def _get_aircraft(sim, problems: list) -> Optional[Aircraft]:
    try:
        if hasattr(sim, "detect_aircraft_title"):
            from . import profile as _p
            return _p.derive_profile(sim)
        ac = getattr(sim, "ac", None)
        if isinstance(ac, Aircraft):
            return ac
        from . import profile as _p
        return _p.generic()
    except Exception as e:  # noqa: BLE001
        problems.append(f"Flugzeugprofil nicht ermittelbar ({type(e).__name__}).")
        return None


def _path_nm(points: list) -> float:
    d = 0.0
    for a, b in zip(points, points[1:]):
        d += geo.distance_m(a[0], a[1], b[0], b[1])
    return d / M_PER_NM


def _estimate_cruise_alt(ac: Optional[Aircraft], dist_nm: float) -> float:
    v = ac.v_cruise if ac else 110.0
    if v < 140:
        return 2500.0 if dist_nm < 40 else 4500.0
    if v < 260:
        return 8000.0 if dist_nm < 100 else 15000.0
    return 15000.0 if dist_nm < 150 else 30000.0


def _looks_icao(s: str) -> bool:
    return bool(re.fullmatch(r"[A-Z]{4}", (s or "").strip().upper()))


def _nearest_cached_airport(lat: float, lon: float, airports_dir: str, max_m: float = 6000.0) -> Optional[str]:
    best, bd = None, max_m
    try:
        from .nav.facility import load_cached
        for f in Path(airports_dir).glob("*.json"):
            g = load_cached(f.stem, airports_dir)
            if g is None:
                continue
            d = geo.distance_m(lat, lon, g.ref[0], g.ref[1])
            if d < bd:
                best, bd = f.stem.upper(), d
    except Exception:  # noqa: BLE001
        return None
    return best


def _off_route_m(pos: tuple, pts: list) -> float:
    """Distance of ``pos`` (lat, lon) from the polyline ``pts``, in metres (flat earth, good enough here)."""
    k = math.cos(math.radians(pos[0]))

    def xy(p):
        return ((p[1] - pos[1] + 180.0) % 360.0 - 180.0) * 111320.0 * k, (p[0] - pos[0]) * 111320.0

    best = float("inf")
    for a, b in zip(pts, pts[1:]):
        (ax, ay), (bx, by) = xy(a), xy(b)
        dx, dy = bx - ax, by - ay
        ll = dx * dx + dy * dy
        t = max(0.0, min(1.0, -(ax * dx + ay * dy) / ll)) if ll else 0.0
        best = min(best, math.hypot(ax + t * dx, ay + t * dy))
    return best


def _take_over(st, pos, reader, airports_dir: str, res: ScanResult) -> bool:
    """Airborne without a usable flight plan: plan a landing at the nearest suitable airport."""
    ac = res.aircraft
    if st is None or st.on_ground or pos is None or ac is None:
        return False
    try:
        from . import divert as dv
        dll = getattr(reader, "dll_path", None)
        list_fn = (lambda: dv.read_airport_list(dll)) if dll else None
        w = res.weather
        wind = (w.wind_dir, w.wind_kt) if w.valid else None
        source = dv.AirportSource(airports_dir, reader=reader, list_fn=list_fn)
        cands = source.candidates(ac, pos[0], pos[1], wind, st.alt_msl_ft - st.alt_agl_ft)
    except Exception as e:  # noqa: BLE001
        res.problems.append(f"Kein Flugplan und Flughafensuche fehlgeschlagen ({type(e).__name__}: {e}).")
        return False
    if not cands:
        res.problems.append("Kein Flugplan und kein Flughafen in den Daten gefunden - bitte im Sim "
                            "einen Flugplan laden.")
        return False
    c = cands[0]
    rw = c.runway
    here_ft = 100.0 * round((st.alt_ind_ft or st.alt_msl_ft) / 100.0)
    # dummy departure: where the aircraft is now (never used, the pilot joins the route from here)
    dep = Runway(icao="????", ident=rw.ident, threshold_lat=pos[0], threshold_lon=pos[1],
                 heading_true=st.heading_true, length_m=rw.length_m, elevation_ft=here_ft)
    res.plan = Plan(origin="????", destination=c.icao, dep_runway=dep, arr_runway=rw,
                    cruise_alt_ft=float(here_ft), waypoints=[])
    res.found = True
    res.problems.append(f"Kein Flugplan: ich fliege {c.icao} an und lande dort.")
    if c.too_short:
        res.problems.append(f"Landepiste nur {rw.length_m:.0f} m: kein passender Flughafen in der Naehe. "
                            "Absturzgefahr.")
    res.summary = _summary(res, "nearest", "????", c.icao, [], c.dist_nm, None, rw, here_ft)
    return True


def _fmt_wind(w: Weather) -> str:
    if not w.valid:
        return "unbekannt"
    s = f"{w.wind_dir:03.0f}/{w.wind_kt:.0f} kt"
    if w.gust_kt > w.wind_kt + 1:
        s += f" Boeen {w.gust_kt:.0f}"
    return s


# ------------------------------------------------------------------------------------------
# Main entry
# ------------------------------------------------------------------------------------------
def scan_loaded_flight(sim, facility_reader=None, airports_dir=None, *, plan_dirs=None, plan_files=None) -> ScanResult:
    """Scan the flight loaded in the sim. Never raises.

    ``plan_dirs`` / ``plan_files`` override the on-disk search (tests, custom locations).
    """
    problems: list = []
    res = ScanResult(problems=problems)
    try:
        _scan(sim, facility_reader, airports_dir or _default_airports_dir(), plan_dirs, plan_files, res)
    except Exception as e:  # noqa: BLE001
        res.found = False
        problems.append(f"Scan fehlgeschlagen ({type(e).__name__}: {e}).")
    if not res.summary:
        res.summary = _summary(res, "none", None, None, [], 0.0, None, None, "")
    return res


def _scan(sim, reader, airports_dir: str, plan_dirs, plan_files, res: ScanResult) -> None:
    problems = res.problems
    try:
        st = sim.read()
    except Exception:  # noqa: BLE001
        st = None
        problems.append("Sim liefert keinen Zustand (Position/Treibstoff unbekannt).")
    pos = (st.lat, st.lon) if st is not None and (st.lat or st.lon) else None

    res.aircraft = _get_aircraft(sim, problems)
    res.weather = read_weather(sim)
    if not res.weather.valid:
        problems.append("Keine Wetterdaten aus dem Sim - Pistenwahl ohne Wind.")

    raw = read_scan_vars(sim)
    gps = gps_summary(raw)
    fuel = (st.fuel_gal if st is not None and st.fuel_gal else None)
    if not fuel and gps["fuel_gal"]:
        fuel = gps["fuel_gal"]
    res.fuel_gal = float(fuel or 0.0)

    # ---- plan file
    files = list(plan_files) if plan_files is not None else find_plan_files(plan_dirs)
    cands = load_plan_candidates(files)
    pf, pf_path = None, None
    for p, parsed in cands:
        lla = parsed.get("departure_lla")
        if pos is None or lla is None or geo.distance_m(pos[0], pos[1], lla[0], lla[1]) < 15000.0:
            pf, pf_path = parsed, p
            break
    if pf is None and cands:
        pf_path, pf = cands[0]
        problems.append(f"Neueste Plandatei ({Path(pf_path).name}) beginnt nicht in der Naehe des Flugzeugs - "
                        "evtl. alter Plan, bitte pruefen.")
    if pf is None and not cands:
        problems.append("Keine .pln/.flt Plandatei gefunden.")

    # An airborne aircraft far away from the route of the file: that is some older plan, not this flight.
    if pf is not None and pos and st is not None and not st.on_ground \
            and pf.get("departure_lla") and pf.get("destination_lla"):
        pts = [pf["departure_lla"]] + [(w["lat"], w["lon"]) for w in pf["waypoints"][1:-1]
                                       if w["lat"] is not None] + [pf["destination_lla"]]
        if _off_route_m(pos, pts) > 80000.0:
            problems.append(f"Plandatei ({Path(pf_path).name}) passt nicht zur Position - ignoriert.")
            pf, pf_path = None, None

    # ---- origin / destination / waypoints
    source, origin, dest = "none", None, None
    enroute: list = []   # [(name, lat, lon, alt)]
    dep_rw_id = arr_rw_id = None
    cruise = None
    pos_hints: dict = {}
    if pf is not None:
        origin, dest = pf["departure_id"].upper(), pf["destination_id"].upper()
        dep_rw_id, arr_rw_id = pf["dep_runway"], pf["arr_runway"]
        cruise = pf["cruise_alt_ft"]
        wps = pf["waypoints"]
        for w in wps[1:-1] if len(wps) >= 2 else []:
            if w["lat"] is not None:
                enroute.append((w["id"], w["lat"], w["lon"], w["alt_ft"]))
        if pf["departure_lla"]:
            pos_hints[origin] = pf["departure_lla"]
        if pf["destination_lla"]:
            pos_hints[dest] = pf["destination_lla"]
        try:   # airport positions from a .flt next to the plan (career/custom flights)
            if pf_path:
                for flt in Path(pf_path).parent.glob("*.[fF][lL][tT]"):
                    text = flt.read_bytes().decode("utf-8", "replace")
                    for icao, lla in parse_flt_airports(text).items():
                        pos_hints.setdefault(icao, lla)
                    rws = parse_flt_runways(text)
                    dep_rw_id = rws.get(origin, dep_rw_id)
                    arr_rw_id = rws.get(dest, arr_rw_id)
        except Exception:  # noqa: BLE001
            pass
        source = "pln"
        if gps["active"]:
            ids = {w["id"].upper() for w in wps}
            nxt, prv = gps["next"], gps["prev"]
            ok = all((x is None or not x["id"] or x["id"].upper() in ids) for x in (nxt, prv))
            if ok:
                source = "gps+pln"
            else:
                problems.append("GPS-Flugplan im Sim weicht von der Plandatei ab - Plandatei wird benutzt, bitte pruefen.")
    elif gps["active"] or (gps["next"] and _looks_icao(gps["next"]["id"])):
        nxt, prv = gps["next"], gps["prev"]
        if prv and _looks_icao(prv["id"]):
            origin = prv["id"].upper()
            if prv["lat"] is not None:
                pos_hints[origin] = (prv["lat"], prv["lon"], prv["alt_ft"])
        else:
            origin = _nearest_cached_airport(pos[0], pos[1], airports_dir) if pos else None
        dest_id = ""
        if gps["approach_airport"]:
            dest_id = gps["approach_airport"].upper()
        elif nxt and nxt["id"] and (gps["count"] <= 2 or gps["index"] >= gps["count"] - 1):
            dest_id = nxt["id"].upper()
        elif nxt and _looks_icao(nxt["id"]):
            dest_id = nxt["id"].upper()
        if dest_id:
            dest = dest_id
            if nxt and nxt["lat"] is not None and nxt["id"].upper() == dest:
                pos_hints[dest] = (nxt["lat"], nxt["lon"], nxt["alt_ft"])
        if gps["active"]:
            source = "gps"
            problems.append("Nur naechster/vorheriger Wegpunkt aus dem GPS lesbar (MSFS gibt keine "
                            "vollstaendige Liste) - Zwischenpunkte fehlen, Plandatei wuerde mehr liefern.")
            if nxt and nxt["lat"] is not None and nxt["id"].upper() != dest:
                enroute.append((nxt["id"], nxt["lat"], nxt["lon"], nxt["alt_ft"]))
        else:
            source = "guess"
            problems.append("GESCHAETZT: Kein Flugplan geladen; Ziel aus GPS-Wegpunkt, Start = naechster Flughafen.")
        if not origin and pos:
            problems.append("Abflughafen unbekannt (keine Flughafendaten in der Naehe) - Position des Flugzeugs wird benutzt.")
            origin = "????"
            pos_hints[origin] = (pos[0], pos[1], st.alt_msl_ft if st else 0.0)

    if not origin or not dest or dest == "????":
        if _take_over(st, pos, reader, airports_dir, res):
            return
        res.found = False
        problems.append("Kein Flug im Sim erkannt: Weder GPS-Flugplan noch passende Plandatei.")
        res.summary = _summary(res, source, origin, dest, [], 0.0, None, None, "", pf_path)
        return

    # ---- airports + runways
    ap_o = _airport(origin, reader, airports_dir, pos_hints.get(origin), problems)
    ap_d = _airport(dest, reader, airports_dir, pos_hints.get(dest), problems)
    if ap_o.lat is None and pos:
        ap_o.lat, ap_o.lon = pos
    if ap_d.lat is None:
        if _take_over(st, pos, reader, airports_dir, res):
            return
        res.found = False
        problems.append(f"Position des Zielflughafens {dest} unbekannt - Plan unvollstaendig.")
        res.summary = _summary(res, source, origin, dest, [], 0.0, None, None, "", pf_path)
        return
    if ap_o.lat is None:
        res.found = False
        problems.append(f"Position des Abflughafens {origin} unbekannt - Plan unvollstaendig.")
        res.summary = _summary(res, source, origin, dest, [], 0.0, None, None, "", pf_path)
        return

    heading_aim = st.heading_true if (st is not None and st.on_ground and st.heading_true) else None
    dep_rw = _pick_runway(ap_o, dep_rw_id, "dep", res.weather, heading_aim, problems)
    arr_aim = geo.bearing_deg(ap_o.lat, ap_o.lon, ap_d.lat, ap_d.lon)   # land roughly along the flight direction
    arr_rw = _pick_runway(ap_d, arr_rw_id, "arr", res.weather, arr_aim, problems)

    pts = [(ap_o.lat, ap_o.lon)] + [(w[1], w[2]) for w in enroute] + [(ap_d.lat, ap_d.lon)]
    dist_nm = _path_nm(pts)
    if not cruise:
        cruise = _estimate_cruise_alt(res.aircraft, dist_nm)
        problems.append(f"Reiseflughoehe nicht im Plan - geschaetzt {cruise:.0f} ft.")
    if res.aircraft is not None and arr_rw.length_m:
        from .weather import limits_for
        if arr_rw.length_m < 0.9 * limits_for(res.aircraft)["landing_m"]:
            problems.append(f"Landepiste nur {arr_rw.length_m:.0f} m: der Pilot versucht es trotzdem. "
                            "Absturzgefahr; er kennt auch das Gelaende nicht.")
    res.plan = Plan(origin=origin, destination=dest, dep_runway=dep_rw, arr_runway=arr_rw,
                    cruise_alt_ft=float(cruise),
                    waypoints=[Waypoint(lat=w[1], lon=w[2], alt_ft=w[3], name=w[0]) for w in enroute])
    res.found = True

    # ---- sanity checks
    if pos is not None and st is not None and st.on_ground:
        d = geo.distance_m(pos[0], pos[1], ap_o.lat, ap_o.lon)
        if d > 5000.0:
            problems.append(f"Flugzeug steht {d / 1000:.1f} km vom Abflughafen {origin} entfernt - "
                            "falscher Plan oder falscher Startort?")
    if dist_nm < 2.0:
        problems.append(f"Plan ist sehr kurz ({dist_nm:.1f} NM) - Start und Ziel identisch?")
    if origin == dest:
        problems.append("Abflug- und Zielflughafen sind identisch (Platzrunde?).")
    ac = res.aircraft
    burn = ac.extra.get("fuel_burn_gph") if ac else None
    if burn:
        hours = dist_nm / max(ac.v_cruise, 60.0)
        need = float(burn) * (hours + 0.5)
        if res.fuel_gal and res.fuel_gal < float(burn) * hours:
            problems.append(f"Treibstoff reicht nicht bis zum Ziel: {res.fuel_gal:.0f} gal, "
                            f"bedarf ca. {float(burn) * hours:.0f} gal fuer {dist_nm:.0f} NM.")
        elif res.fuel_gal and res.fuel_gal < need:
            problems.append(f"Treibstoff knapp (keine 30 min Reserve): {res.fuel_gal:.0f} gal, empfohlen {need:.0f} gal.")
    if res.fuel_gal <= 0.5 and not (st is not None and st.engine_running):
        problems.append("Tank scheint leer (0 gal) - Treibstoff im Sim pruefen.")

    res.summary = _summary(res, source, origin, dest, enroute, dist_nm, dep_rw, arr_rw, cruise, pf_path)


def _summary(res: ScanResult, source: str, origin, dest, enroute: list, dist_nm: float, dep_rw, arr_rw,
             cruise, pf_path=None) -> dict:
    ac = res.aircraft
    w = res.weather
    plan = res.plan
    return {
        "source": source,
        "aircraft": ac.name if ac else None,
        "origin": origin, "destination": dest,
        "waypoints": [{"name": n, "lat": la, "lon": lo, "alt": al} for (n, la, lo, al) in enroute],
        "distance_nm": round(dist_nm, 1),
        "cruise_alt_ft": float(cruise) if cruise else None,
        "dep_runway": dep_rw.ident if dep_rw else None,
        "arr_runway": arr_rw.ident if arr_rw else None,
        "wind": _fmt_wind(w),
        "fuel": round(res.fuel_gal, 1),
        "plan_file": str(pf_path) if pf_path else None,
        "found": bool(plan is not None),
    }
