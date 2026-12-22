"""Flight progress for the dashboard: per-phase and overall percentage plus ETA.

Pure computation on ``State`` + ``Plan``; values never go backwards (monotonic) so the progress bars
only move forward, even across a go-around (the phase goes back, the bar stays)."""
from __future__ import annotations

from typing import Optional

from . import geo
from .types import Phase

# share of the whole flight, sums to 100
WEIGHTS = {"preflight": 3.0, "engine_start": 4.0, "taxi_out": 6.0, "takeoff": 3.0, "climb": 12.0,
           "cruise": 30.0, "descent": 14.0, "approach": 10.0, "landing": 4.0, "rollout": 2.0,
           "taxi_in": 8.0, "shutdown": 4.0}
ORDER = list(WEIGHTS)
# nominal seconds for phases that have no natural distance/altitude measure
NOMINAL_S = {"preflight": 20.0, "engine_start": 60.0, "taxi_out": 240.0, "takeoff": 40.0,
             "rollout": 30.0, "taxi_in": 240.0, "shutdown": 25.0, "landing": 40.0}
GROUND_TAIL_S = 300.0     # taxi in + shutdown after the landing, for the ETA


def _clamp(v: float, lo: float = 0.0, hi: float = 1.0) -> float:
    return lo if v < lo else hi if v > hi else v


class FlightProgress:
    def __init__(self, plan, arr_rw=None, dep_rw=None):
        self.plan = plan
        self.arr_rw = arr_rw or plan.arr_runway
        self.dep_rw = dep_rw or plan.dep_runway
        pts = [(self.dep_rw.threshold_lat, self.dep_rw.threshold_lon)] + \
              [(w.lat, w.lon) for w in plan.waypoints] + \
              [(self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)]
        self.route_m = max(1.0, sum(geo.distance_m(*a, *b) for a, b in zip(pts, pts[1:])))
        self._phase = ""
        self._phase_t0 = 0.0
        self._entry: dict = {}
        self._phase_pct: dict = {p: 0.0 for p in ORDER}
        self._overall = 0.0
        self._done_phases: set = set()

    def _frac(self, name: str, st, t_in_phase: float) -> float:
        e = self._entry
        if name in NOMINAL_S and name not in ("landing",):
            return _clamp(t_in_phase / NOMINAL_S[name], 0.0, 0.95)
        cruise = float(getattr(self.plan, "cruise_alt_ft", 0.0)) or 1.0
        d_dest = geo.distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
        if name == "climb":
            a0 = e.get("alt0", st.alt_msl_ft)
            return _clamp((st.alt_msl_ft - a0) / max(cruise - a0, 200.0))
        if name == "cruise":
            d0 = e.get("d0") or d_dest
            tod_m = min(d0 * 0.9, 18.0 * 1852.0)
            return _clamp((d0 - d_dest) / max(d0 - tod_m, 1.0))
        if name == "descent":
            a0 = e.get("alt0", st.alt_msl_ft)
            a1 = self.arr_rw.elevation_ft + 1500.0
            return _clamp((a0 - st.alt_msl_ft) / max(a0 - a1, 200.0))
        if name == "approach":
            d0 = e.get("d0") or d_dest
            return _clamp((d0 - d_dest) / max(d0 - 1500.0, 1.0))
        if name == "landing":
            h0 = e.get("agl0") or max(st.alt_agl_ft, 1.0)
            return _clamp(1.0 - st.alt_agl_ft / max(h0, 1.0)) if not st.on_ground else 0.9
        return 0.0

    def update(self, st, phase, *, sim_rate: float = 1.0) -> dict:
        ph = getattr(phase, "value", str(phase))
        if ph != self._phase:
            if self._phase in WEIGHTS and ph in WEIGHTS and ORDER.index(ph) > ORDER.index(self._phase):
                self._phase_pct[self._phase] = 1.0       # left forward: it is complete
                self._done_phases.add(self._phase)
            self._phase = ph
            self._phase_t0 = st.t
            d_dest = geo.distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
            self._entry = {"alt0": st.alt_msl_ft, "d0": d_dest, "agl0": st.alt_agl_ft}
        if ph == "done":
            self._phase_pct = {p: 1.0 for p in ORDER}
            self._overall = 100.0
        elif ph in WEIGHTS:
            f = self._frac(ph, st, max(0.0, st.t - self._phase_t0))
            self._phase_pct[ph] = max(self._phase_pct[ph], f)
            idx = ORDER.index(ph)
            for p in ORDER[:idx]:                         # skipped phases (airborne start) count as done
                self._phase_pct[p] = 1.0
            total = sum(WEIGHTS[p] * self._phase_pct[p] for p in ORDER)
            self._overall = max(self._overall, min(total, 99.0))
        d_dest = geo.distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
        eta_sim = None
        if ph in ("climb", "cruise", "descent", "approach", "landing") and not st.on_ground:
            eta_sim = d_dest / max(st.gs_kt * geo.KT_TO_MS, 20.0 * geo.KT_TO_MS) + GROUND_TAIL_S
        elif ph in ("rollout", "taxi_in"):
            eta_sim = GROUND_TAIL_S * (1.0 - self._phase_pct.get(ph, 0.0))
        elif ph == "shutdown":
            eta_sim = NOMINAL_S["shutdown"] * (1.0 - self._phase_pct["shutdown"])
        rate = max(sim_rate, 0.0625)
        return {
            "overall_pct": round(self._overall, 1),
            "phase": ph,
            "phase_pct": round(self._phase_pct.get(ph, 0.0) * 100.0, 1),
            "phases": {p: round(self._phase_pct[p] * 100.0, 1) for p in ORDER},
            "route_pct": round(_clamp(1.0 - d_dest / self.route_m) * 100.0, 1),
            "dist_to_go_nm": round(d_dest / 1852.0, 1),
            "eta_sim_s": None if eta_sim is None else round(eta_sim),
            "eta_wall_s": None if eta_sim is None else round(eta_sim / rate),
        }
