"""SimVar reads used to scan the flight that is already loaded in the sim (no OCR).

Honest limits of what MSFS exposes through SimConnect:
  * There is NO SimVar that lists the whole GPS flight plan. Only the previous / next waypoint,
    the waypoint count, the active index and distance/ETE are readable.
  * ``GPS FLIGHT PLAN WP INDEX`` is read-only for us (no reliable event to step through it), so the
    pilot cannot walk the list. The full waypoint list therefore comes from the plan file on disk
    (see ``mfs_pilot.scan``); the SimVars only confirm / complement it.
  * ``GPS APPROACH AIRPORT ID`` is only filled while an approach is loaded.

``read_scan_vars(sim)`` never raises. FakeSim (or tests) may expose ``sim.scan_data`` (a dict with the
same keys) instead; a real adapter may provide ``sim.read_scan_vars()``.
"""
from __future__ import annotations

from typing import Optional

NUMERIC_VARS = (
    ("GPS IS ACTIVE FLIGHT PLAN", "bool"),
    ("GPS IS ACTIVE WAY POINT", "bool"),
    ("GPS FLIGHT PLAN WP COUNT", "number"),
    ("GPS FLIGHT PLAN WP INDEX", "number"),
    ("GPS WP NEXT LAT", "degrees"),
    ("GPS WP NEXT LON", "degrees"),
    ("GPS WP NEXT ALT", "feet"),
    ("GPS WP PREV LAT", "degrees"),
    ("GPS WP PREV LON", "degrees"),
    ("GPS WP PREV ALT", "feet"),
    ("GPS WP DISTANCE", "meters"),
    ("GPS ETE", "seconds"),
    ("FUEL TOTAL QUANTITY", "gallons"),
    ("FUEL TOTAL CAPACITY", "gallons"),
)
STRING_VARS = (
    "GPS WP NEXT ID",
    "GPS WP PREV ID",
    "GPS APPROACH AIRPORT ID",
)


def read_string(sim, name: str) -> str:
    """Read a string SimVar through whatever the adapter offers. '' if unavailable."""
    for owner, attr in ((sim, "read_string"), (getattr(sim, "backend", None), "read_string")):
        fn = getattr(owner, attr, None) if owner is not None else None
        if fn is None:
            continue
        try:
            v = fn(name)
        except Exception:  # noqa: BLE001
            continue
        if v:
            return str(v).strip().strip("\0")
    return ""


def read_scan_vars(sim) -> dict:
    """{SIMVAR: float | str | None}. Missing / unreadable entries are None."""
    fn = getattr(sim, "read_scan_vars", None)
    if callable(fn):
        try:
            return dict(fn() or {})
        except Exception:  # noqa: BLE001
            return {}
    data = getattr(sim, "scan_data", None)
    if isinstance(data, dict):
        return dict(data)
    out: dict = {}
    rv = getattr(sim, "read_var", None)
    for name, unit in NUMERIC_VARS:
        v = None
        if callable(rv):
            try:
                v = rv(name, unit)
            except Exception:  # noqa: BLE001
                v = None
        out[name] = None if v is None or v != v else float(v)
    for name in STRING_VARS:
        out[name] = read_string(sim, name) or None
    return out


def num(d: dict, key: str, default: Optional[float] = None) -> Optional[float]:
    try:
        v = d.get(key)
        return default if v is None else float(v)
    except (TypeError, ValueError):
        return default


def gps_summary(d: dict) -> dict:
    """Normalise the raw GPS vars into {active, count, index, next:{id,lat,lon,alt}|None, prev:..., ...}."""
    def wp(prefix: str):
        ident = str(d.get(f"GPS WP {prefix} ID") or "").strip()
        lat, lon = num(d, f"GPS WP {prefix} LAT"), num(d, f"GPS WP {prefix} LON")
        has_pos = lat is not None and lon is not None and not (lat == 0 and lon == 0)
        if not ident and not has_pos:
            return None
        return {"id": ident, "lat": lat if has_pos else None, "lon": lon if has_pos else None,
                "alt_ft": num(d, f"GPS WP {prefix} ALT")}
    count = int(num(d, "GPS FLIGHT PLAN WP COUNT", 0) or 0)
    return {
        "active": bool(num(d, "GPS IS ACTIVE FLIGHT PLAN", 0) or 0) and count > 0,
        "count": count,
        "index": int(num(d, "GPS FLIGHT PLAN WP INDEX", 0) or 0),
        "next": wp("NEXT"),
        "prev": wp("PREV"),
        "distance_m": num(d, "GPS WP DISTANCE"),
        "ete_s": num(d, "GPS ETE"),
        "approach_airport": str(d.get("GPS APPROACH AIRPORT ID") or "").strip(),
        "fuel_gal": num(d, "FUEL TOTAL QUANTITY"),
        "fuel_capacity_gal": num(d, "FUEL TOTAL CAPACITY"),
    }
