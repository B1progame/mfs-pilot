"""Weather reading and the go / caution / no-go decision.

Everything is derived from SimVars (no screen reading).  Units: knots, metres, feet, degC, hPa.
Wind direction is the direction the wind blows FROM, degrees true.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

from . import geo
from .types import Aircraft, Plan, Runway

PRECIP_NONE, PRECIP_RAIN, PRECIP_SNOW = 2, 4, 8


@dataclass
class Weather:
    wind_dir: float = 0.0
    wind_kt: float = 0.0
    gust_kt: float = 0.0               # peak wind incl. gusts (>= wind_kt)
    visibility_m: Optional[float] = None
    cloud_base_ft: Optional[float] = None
    ceiling_ft: Optional[float] = None
    in_cloud: bool = False
    precip: int = PRECIP_NONE
    temperature_c: Optional[float] = None
    qnh_hpa: Optional[float] = None
    pressure_hpa: Optional[float] = None
    turbulence_kt: float = 0.0
    thunderstorm: bool = False
    valid: bool = False                # False when the sim gave no weather data at all

    @property
    def gust_spread(self) -> float:
        return max(0.0, self.gust_kt - self.wind_kt)


def _f(v, default=None):
    try:
        if v is None:
            return default
        v = float(v)
        return default if v != v else v
    except (TypeError, ValueError):
        return default


def read_weather(sim) -> Weather:
    """Read weather through ``sim.read_weather_vars()``.  Never raises; ``valid`` False if unavailable."""
    fn = getattr(sim, "read_weather_vars", None)
    if fn is None:
        return Weather()
    try:
        raw = fn() or {}
    except Exception:  # noqa: BLE001
        return Weather()
    wind = _f(raw.get("AMBIENT WIND VELOCITY"))
    if wind is None and all(_f(v) is None for v in raw.values()):
        return Weather()
    wind = wind or 0.0
    turb = _f(raw.get("TURBULENCE KT"), 0.0)
    gust = max(wind, wind + (_f(raw.get("GUST KT"), 0.0) or 0.0))
    w = Weather(
        wind_dir=geo.wrap360(_f(raw.get("AMBIENT WIND DIRECTION"), 0.0)),
        wind_kt=wind, gust_kt=max(gust, wind + 0.5 * turb),
        visibility_m=_f(raw.get("AMBIENT VISIBILITY")),
        in_cloud=bool(_f(raw.get("AMBIENT IN CLOUD"), 0.0)),
        precip=int(_f(raw.get("AMBIENT PRECIP STATE"), PRECIP_NONE) or PRECIP_NONE),
        temperature_c=_f(raw.get("AMBIENT TEMPERATURE")),
        qnh_hpa=_f(raw.get("SEA LEVEL PRESSURE")) or _f(raw.get("BAROMETER PRESSURE")),
        pressure_hpa=_f(raw.get("AMBIENT PRESSURE")),
        turbulence_kt=turb or 0.0,
        thunderstorm=bool(_f(raw.get("THUNDERSTORM"), 0.0)),
        cloud_base_ft=_f(raw.get("CLOUD BASE")), ceiling_ft=_f(raw.get("CEILING")),
        valid=True)
    return w


# ------------------------------------------------------------------ geometry
def components(wind_dir: float, wind_kt: float, runway_heading: float) -> tuple:
    """-> (headwind, crosswind). Headwind negative = tailwind; crosswind + = from the right."""
    a = math.radians(geo.wrap180(wind_dir - runway_heading))
    return wind_kt * math.cos(a), wind_kt * math.sin(a)


def runway_winds(rw: Runway, w: Weather) -> dict:
    h, x = components(w.wind_dir, w.wind_kt, rw.heading_true)
    hg, xg = components(w.wind_dir, w.gust_kt, rw.heading_true)
    return {"head": h, "cross": x, "head_gust": hg, "cross_gust": xg}


def choose_runway(runways, w: Weather) -> Optional[Runway]:
    """Runway with the lowest crosswind-with-tailwind penalty (best headwind, least crosswind)."""
    best, best_cost = None, 1e9
    for rw in runways or []:
        r = runway_winds(rw, w)
        cost = abs(r["cross_gust"]) + 1.5 * max(0.0, -r["head_gust"]) - 0.3 * r["head"]
        if cost < best_cost:
            best, best_cost = rw, cost
    return best


# ------------------------------------------------------------------ density altitude
def density_altitude_ft(elev_ft: float, temp_c: Optional[float], qnh_hpa: Optional[float]) -> float:
    qnh = qnh_hpa if qnh_hpa else 1013.25
    pa = elev_ft + (1013.25 - qnh) * 27.0
    if temp_c is None:
        return pa
    isa = 15.0 - 1.98 * pa / 1000.0
    return pa + 118.8 * (temp_c - isa)


# ------------------------------------------------------------------ decision
@dataclass
class Decision:
    go: object = True                  # True | False | "caution"
    reasons: list = field(default_factory=list)
    limits: dict = field(default_factory=dict)
    v_app_add: float = 0.0
    dep_wind: dict = field(default_factory=dict)
    arr_wind: dict = field(default_factory=dict)
    density_alt_ft: float = 0.0

    @property
    def no_go(self) -> bool:
        return self.go is False


def aircraft_class(ac: Aircraft) -> str:
    c = ac.extra.get("class")
    if c in ("piston", "turboprop", "jet"):
        return c
    vs0 = 0.85 * ac.v_stall_clean
    return "piston" if vs0 < 60.0 else "turboprop" if vs0 < 80.0 else "jet"


_CLASS_LIMITS = {   # crosswind, gust, takeoff roll m, landing roll m
    "piston": (15.0, 30.0, 600.0, 500.0),
    "turboprop": (25.0, 40.0, 1000.0, 800.0),
    "jet": (30.0, 45.0, 1400.0, 1100.0),
}


def limits_for(ac: Aircraft, rules: Optional[dict] = None) -> dict:
    cls = aircraft_class(ac)
    xw, gust, to_m, ldg_m = _CLASS_LIMITS[cls]
    scale = max(0.6, min(1.4, (ac.v_stall_clean * 0.85) / {"piston": 45.0, "turboprop": 65.0, "jet": 90.0}[cls]))
    lim = {"class": cls, "max_crosswind_kt": round(xw * min(1.0, scale ** 0.5), 1),
           "max_gust_kt": gust, "max_tailwind_kt": 10.0 if cls == "piston" else 10.0,
           "min_visibility_m": 5000.0, "min_ceiling_ft": 1000.0,
           "takeoff_m": to_m, "landing_m": ldg_m, "max_turbulence_kt": 12.0 if cls == "piston" else 18.0}
    for src in (ac.extra, rules or {}):
        for k in list(lim):
            if k in src and k != "class":
                lim[k] = float(src[k])
    return lim


def approach_speed_add(w: Weather, head_kt: float, cap: float = 15.0) -> float:
    """Half the steady headwind component plus half the gust spread, 0..cap kt."""
    add = 0.5 * max(0.0, head_kt) + 0.5 * w.gust_spread
    return round(max(0.0, min(cap, add)), 1)


def assess(weather: Weather, aircraft: Aircraft, runway_dep: Runway, runway_arr: Runway,
           plan: Optional[Plan] = None, rules: Optional[dict] = None) -> Decision:
    rules = rules or {}
    lim = limits_for(aircraft, rules)
    d = Decision(limits=lim)
    if not weather.valid:
        d.reasons.append("no weather data from the sim, checks skipped")
        d.go = "caution" if rules.get("require_weather") else True
        return d
    bad, warn = [], []
    d.dep_wind = runway_winds(runway_dep, weather)
    d.arr_wind = runway_winds(runway_arr, weather)
    for tag, rw, rwd, is_dep in (("departure", runway_dep, d.dep_wind, True),
                                 ("arrival", runway_arr, d.arr_wind, False)):
        xw = max(abs(rwd["cross"]), abs(rwd["cross_gust"]))
        if xw > lim["max_crosswind_kt"]:
            bad.append(f"{tag} runway {rw.ident}: crosswind {xw:.0f} kt over the limit of "
                       f"{lim['max_crosswind_kt']:.0f} kt")
        elif xw > 0.8 * lim["max_crosswind_kt"]:
            warn.append(f"{tag} runway {rw.ident}: crosswind {xw:.0f} kt near the limit")
        tail = max(0.0, -min(rwd["head"], rwd["head_gust"]))
        if tail > lim["max_tailwind_kt"]:
            bad.append(f"{tag} runway {rw.ident}: tailwind {tail:.0f} kt")
        da = density_altitude_ft(rw.elevation_ft, weather.temperature_c, weather.qnh_hpa)
        need = lim["takeoff_m"] if is_dep else lim["landing_m"]
        need *= 1.0 + 0.10 * max(0.0, da) / 1000.0 + 0.05 * tail
        if rw.length_m and rw.length_m < 0.9 * need:     # a few metres short is only a caution
            bad.append(f"{tag} runway {rw.ident}: {rw.length_m:.0f} m is short, need about {need:.0f} m "
                       f"(density altitude {da:.0f} ft)")
        elif rw.length_m and rw.length_m < 1.3 * need:
            warn.append(f"{tag} runway {rw.ident}: little margin, {rw.length_m:.0f} m vs about {need:.0f} m")
        if is_dep:
            d.density_alt_ft = da
    if weather.gust_kt > lim["max_gust_kt"]:
        bad.append(f"gusts {weather.gust_kt:.0f} kt over the limit of {lim['max_gust_kt']:.0f} kt")
    elif weather.gust_spread >= 10.0:
        warn.append(f"gusty: spread {weather.gust_spread:.0f} kt")
    if weather.turbulence_kt > lim["max_turbulence_kt"]:
        bad.append(f"turbulence {weather.turbulence_kt:.0f} kt over the limit")
    vis = weather.visibility_m
    if vis is not None:
        if vis < lim["min_visibility_m"]:
            bad.append(f"visibility {vis / 1000:.1f} km below the minimum {lim['min_visibility_m'] / 1000:.1f} km")
        elif vis < 8000.0:
            warn.append(f"reduced visibility {vis / 1000:.1f} km")
    if weather.ceiling_ft is not None and weather.ceiling_ft < lim["min_ceiling_ft"]:
        bad.append(f"ceiling {weather.ceiling_ft:.0f} ft below the minimum {lim['min_ceiling_ft']:.0f} ft")
    if weather.thunderstorm:
        bad.append("thunderstorm reported")
    if weather.precip in (PRECIP_RAIN, PRECIP_SNOW):
        kind = "snow" if weather.precip == PRECIP_SNOW else "rain"
        if vis is not None and vis < 8000.0 and weather.precip == PRECIP_SNOW:
            bad.append("snow with reduced visibility")
        else:
            warn.append(f"precipitation: {kind}")
    d.v_app_add = approach_speed_add(weather, d.arr_wind["head"])
    d.reasons = bad + warn
    d.go = False if bad else ("caution" if warn else True)
    if not d.reasons:
        d.reasons.append("weather within limits")
    return d
