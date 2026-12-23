"""Approach controller (hand flown): arrival path, configuration, stabilisation gate, go-around.

Public API
  plan_arrival(aircraft, runway, from_lat, from_lon) -> [Waypoint, ...]
        Waypoints (lead-in + final fix) to append to the en-route list. The last one is the final
        fix on the extended centreline; its alt_ft is the glidepath intercept altitude (MSL).
  Approach(aircraft, runway, sim=None, final_fix_nm=None, gate_agl_ft=1000, handover_agl_ft=500)
        step(state, dt) -> Controls; .status; .done; .go_around (bool) set when the stabilised
        approach criteria fail at the gate (done is then also True).
  GoAround(aircraft, runway, sim=None, target_agl_ft=2000)
        Full power, pitch up, gear up, flaps to the approach stage, climb straight ahead until
        target_agl_ft; .done then. The orchestrator re-enters Approach afterwards.
  FinalGuidance - geometry / ILS helper shared with landing.py.
"""
from __future__ import annotations

import math
from typing import List, Optional

from .. import geo
from ..types import Aircraft, Controls, Runway, State, Waypoint
from .common import (FPM_PER_KT_DEG, FT, NM, AttitudeHold, RunwayFrame, SpeedPitch, SpeedThrottle,
                     VsPitch, ap_off, bank_for_track, ias_floor, intercept_track, track_for_state,
                     turn_lead_m)
from .pid import clamp, slew

TCH_FT = 50.0


def default_final_fix_nm(ac: Aircraft) -> float:
    return float(ac.extra.get("final_fix_nm", 10.0 if ac.v_app >= 100.0 else 7.0))


def glide_alt_ft(ac: Aircraft, rw: Runway, along_m: float) -> float:
    """MSL altitude of the glidepath at `along_m` (negative before the threshold)."""
    return rw.elevation_ft + TCH_FT + (-along_m) / FT * math.tan(math.radians(ac.glide_deg))


def plan_arrival(ac: Aircraft, rw: Runway, from_lat: float, from_lon: float,
                 final_fix_nm: Optional[float] = None) -> List[Waypoint]:
    d_f = (final_fix_nm or default_final_fix_nm(ac)) * NM
    fr = RunwayFrame(rw)
    f_lat, f_lon = fr.point(-d_f)
    ialt = glide_alt_ft(ac, rw, -d_f)
    fix = Waypoint(f_lat, f_lon, ialt, name=f"{rw.ident}F")
    out: List[Waypoint] = []
    brg = geo.bearing_deg(from_lat, from_lon, f_lat, f_lon)
    ang = geo.wrap180(rw.heading_true - brg)
    if abs(ang) > 50.0:
        _, cross = fr.locate(from_lat, from_lon)
        side = 1.0 if cross >= 0 else -1.0       # + = right of the centreline
        # lead-in point on the same side, back along the outbound side of the fix
        brg_in = geo.wrap360(rw.heading_true + 180.0 + side * -40.0)
        p_lat, p_lon = geo.offset(f_lat, f_lon, brg_in, 4.0 * NM)
        out.append(Waypoint(p_lat, p_lon, ialt, name=f"{rw.ident}L"))
    out.append(fix)
    return out


class Geo:
    __slots__ = ("along", "cross", "d_thr", "cross_eff", "dev_ft", "ils_loc", "ils_gs", "agl")


class FinalGuidance:
    """Lateral / vertical guidance onto the extended centreline and the glidepath."""

    def __init__(self, aircraft: Aircraft, runway: Runway, use_ils: bool = True):
        self.ac = aircraft
        self.rw = runway
        self.frame = RunwayFrame(runway)
        self.use_ils = use_ils

    def measure(self, st: State) -> Geo:
        ac, rw = self.ac, self.rw
        g = Geo()
        along, cross = self.frame.locate(st.lat, st.lon)
        g.along, g.cross, g.d_thr = along, cross, -along
        g.agl = st.alt_agl_ft
        g.cross_eff = cross
        g.ils_loc = False
        g.ils_gs = False
        if self.use_ils and st.nav_loc_valid and abs(st.nav_loc_err_deg) < 12.0 \
                and along < rw.length_m * 0.5:
            d_far = max(rw.length_m - along, 300.0)
            g.cross_eff = d_far * math.tan(math.radians(st.nav_loc_err_deg))
            g.ils_loc = True
        path = glide_alt_ft(ac, rw, along)
        g.dev_ft = st.alt_msl_ft - path
        if self.use_ils and st.nav_gs_valid and abs(st.nav_gs_err_deg) < 2.5 and along < 0.0:
            dist_m = max(math.hypot(g.d_thr + 300.0, g.cross), 150.0)
            g.dev_ft = dist_m * math.tan(math.radians(st.nav_gs_err_deg)) / FT
            g.ils_gs = True
        return g

    def track_cmd(self, g: Geo, st: State) -> float:
        d = max(g.d_thr, 0.0)
        cap = clamp(10.0 + (d - 2000.0) * (30.0 / 6000.0), 8.0, 40.0)
        look = 7.0 if d < 1000.0 else 10.0 if d < 1800.0 else 12.0 if d < 5000.0 else 18.0
        return intercept_track(self.rw.heading_true, g.cross_eff, st.gs_kt, lookahead_s=look,
                               max_angle=cap, min_look_m=100.0 if d < 5000.0 else 400.0)

    def nominal_vs(self, gs_kt: float) -> float:
        return -max(gs_kt, 30.0) * 101.2686 * math.tan(math.radians(self.ac.glide_deg))

    def glide_vs(self, g: Geo, st: State) -> float:
        nom = self.nominal_vs(st.gs_kt)
        vs = nom - 4.0 * clamp(g.dev_ft, -150.0, 250.0)
        return clamp(vs, 1.9 * nom, 0.25 * abs(nom) if g.dev_ft < -20.0 else 0.0)

    def bank_limit(self, agl: float) -> float:
        lim = 0.8 * self.ac.max_bank_deg
        if agl < 500.0:
            lim = min(lim, 15.0)
        if agl < 150.0:
            lim = min(lim, 10.0)
        return lim


class Approach:
    def __init__(self, aircraft: Aircraft, runway: Runway, sim=None,
                 final_fix_nm: Optional[float] = None, gate_agl_ft: float = 1000.0,
                 handover_agl_ft: float = 500.0, use_ils: bool = True, gust_kt: float = 0.0):
        self.ac = aircraft
        self.rw = runway
        self.sim = sim
        self.guid = FinalGuidance(aircraft, runway, use_ils)
        self.frame = self.guid.frame
        self.d_f = (final_fix_nm or default_final_fix_nm(aircraft)) * NM
        self.ialt = glide_alt_ft(aircraft, runway, -self.d_f)
        self.gate_agl = gate_agl_ft
        self.handover_agl = handover_agl_ft
        self.gust = gust_kt
        self.att = AttitudeHold(aircraft)
        self.vs_pitch = VsPitch(aircraft)
        self.thr = SpeedThrottle(aircraft)
        self.done = False
        self.go_around = False
        self.final = False
        self.captured = False
        self.stage = 0
        self.status: dict = {"phase": "transit"}
        self._first = True
        self._gate_done = False
        self._pitch_cmd: Optional[float] = None
        self._vs_smooth: Optional[float] = None
        self._flaps_cmd: Optional[float] = None
        self._unstable_t = 0.0
        self._vs_avg: float = 0.0
        a = aircraft
        s_half = 0.5 * a.flaps_approach if a.flaps_approach >= 0.3 else a.flaps_approach
        self.stage_flaps = [0.0, s_half, a.flaps_approach, a.flaps_approach, a.flaps_landing]

    # ------------------------------------------------------------------ helpers
    def arr_speed(self) -> float:
        a = self.ac
        return clamp(1.3 * a.v_app, a.v_app + 15.0, a.v_flap_extend - 5.0)

    def speed_target(self) -> float:
        a = self.ac
        frac = (1.0, 0.7, 0.45, 0.2, 0.0)[self.stage]
        return a.v_app + self.gust * 0.5 + (self.arr_speed() - a.v_app) * frac

    def _update_stage(self, st: State, g: Geo) -> None:
        a = self.ac
        d_nm = max(g.d_thr, 0.0) / NM
        t_go = max(g.d_thr, 0.0) / max(st.gs_kt * geo.KT_TO_MS, 20.0)
        gates = ((11.0, 330.0), (8.5, 240.0), (6.5, 180.0), (5.0, 135.0))
        want = 0
        for i, (dn, ts) in enumerate(gates, start=1):
            if d_nm <= dn or t_go <= ts:
                want = i
        want = max(want, self.stage)
        if want > self.stage:
            # only configure when slow enough (and, for landing flaps, near the target speed)
            ok = st.ias_kt <= a.v_flap_extend - 3.0
            if want >= 4:
                ok = ok and st.ias_kt <= self.speed_target() + 12.0
            if ok:
                self.stage = self.stage + 1

    def stable(self, st: State, g: Geo, strict: bool = True) -> Optional[str]:
        a = self.ac
        tol = 20.0 + 0.0087 * max(g.d_thr, 0.0)
        sink_lim = 1000.0 if strict else 1300.0
        if not strict:
            tol *= 2.0
        if st.ias_kt > a.v_app + (10.0 if strict else 20.0) + self.gust * 0.5:
            return "fast"
        if st.ias_kt < a.v_app - (5.0 if strict else 10.0):
            return "slow"
        # turbulence spikes must not trigger a go-around: judge the 3 s average
        if -self._vs_avg > sink_lim:
            return "high sink rate"
        if abs(g.cross_eff) > tol:
            return "off centreline"
        if abs(g.dev_ft) > (150.0 if strict else 300.0) + 0.0 * g.d_thr:
            return "off glidepath"
        if strict:
            if a.retractable_gear and not st.gear_down:
                return "gear not down"
            # a light aircraft lands fine with less flap: never go around (into terrain) just for that
            if a.retractable_gear and st.flaps < a.flaps_landing / 2:
                return "flaps not set"
        return None

    # ------------------------------------------------------------------ main
    def step(self, st: State, dt: float) -> Controls:
        c = Controls()
        if self.done:
            return c
        if self._first:
            self._first = False
            ap_off(self.sim, st)
            self.thr.reset()
            self.vs_pitch.reset(st)
            self._pitch_cmd = st.pitch_deg
            self._vs_smooth = st.vs_fpm
        a = self.ac
        g = self.guid.measure(st)
        brg_f = None
        self._vs_avg = st.vs_fpm if self._vs_avg == 0.0 else self._vs_avg + (st.vs_fpm - self._vs_avg) * min(1.0, dt / 3.0)
        # ---------------- lateral
        f_lat, f_lon = self.frame.point(-self.d_f)
        d_fix = geo.distance_m(st.lat, st.lon, f_lat, f_lon)
        if not self.final:
            brg_f = geo.bearing_deg(st.lat, st.lon, f_lat, f_lon)
            dchi = abs(geo.wrap180(self.rw.heading_true - brg_f))
            lead = turn_lead_m(dchi, st.ias_kt, 18.0)
            near_line = abs(g.cross_eff) < 1.5 * NM and -self.d_f - 1500.0 < g.along < -1.5 * NM
            if d_fix <= max(lead, 700.0) or near_line:
                self.final = True
        if self.final:
            tcmd = self.guid.track_cmd(g, st)
        else:
            tcmd = brg_f
        terr = geo.wrap180(tcmd - track_for_state(st))
        bank = bank_for_track(terr, st.ias_kt, self.guid.bank_limit(st.alt_agl_ft))
        c.aileron = self.att.aileron(bank, st, dt)
        # ---------------- configuration and speed
        self._update_stage(st, g)
        spd = self.speed_target()
        if self.stage >= 1:
            tgt = self.stage_flaps[self.stage]
            self._flaps_cmd = tgt
            c.flaps = tgt
        if self.stage >= 3 and a.retractable_gear and st.ias_kt <= a.v_flap_extend + 5.0:
            c.gear = True
        # ---------------- vertical
        if self.final and not self.captured and g.dev_ft >= -50.0 and abs(g.cross_eff) < 600.0 \
                and g.along > -self.d_f - 800.0:
            self.captured = True
        if self.captured:
            vs_cmd = self.guid.glide_vs(g, st)
        else:
            vs_cmd = clamp(3.0 * (self.ialt - st.alt_msl_ft), -1000.0, 500.0)
        self._vs_smooth = slew(self._vs_smooth, vs_cmd, 500.0, dt)
        vs_use = self._vs_smooth
        floor = ias_floor(a, st.flaps)
        if st.ias_kt < floor + 3.0:
            vs_use = min(vs_use, 0.0)
        pc = self.vs_pitch.update(vs_use, st, dt, -10.0, 12.0)
        thr_ff = 0.35 if self.stage < 3 else 0.4
        thr = self.thr.update(spd, st, dt, ff=thr_ff, tmin=0.0, tmax=a.climb_throttle)
        if st.ias_kt < floor:
            pc = min(pc, st.pitch_deg - 1.5)
            thr = max(thr, 0.9)
        self._pitch_cmd = slew(self._pitch_cmd, pc, 4.0, dt)
        c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
        c.throttle = thr
        if self.att.trim is not None:
            c.trim = self.att.trim
        # ---------------- stabilisation gate
        reason = None
        if self.final and not self._gate_done and st.alt_agl_ft <= self.gate_agl:
            self._gate_done = True
            reason = self.stable(st, g, strict=True)
            self.status["gate"] = "unstable: " + reason if reason else "stable"
        elif self._gate_done and st.alt_agl_ft > 200.0:
            r2 = self.stable(st, g, strict=False)
            self._unstable_t = self._unstable_t + dt if r2 else 0.0
            if self._unstable_t > 3.0:
                reason = r2
        if reason:
            self.go_around = True
            self.done = True
            self.status["go_around_reason"] = reason
        elif self.final and self._gate_done and st.alt_agl_ft <= self.handover_agl:
            self.done = True
        self.status.update(phase="final" if self.final else "transit", stage=self.stage,
                           along_m=g.along, cross_m=g.cross_eff, dev_ft=g.dev_ft,
                           captured=self.captured, vs_cmd=vs_use, speed_tgt=spd,
                           go_around=self.go_around, done=self.done, ils=g.ils_loc and g.ils_gs,
                           agl_ft=st.alt_agl_ft)
        return c


class GoAround:
    """Go-around: full power, rotate to climb attitude, gear up, flaps to the approach stage."""

    def __init__(self, aircraft: Aircraft, runway: Runway, sim=None, target_agl_ft: float = 2000.0):
        self.ac = aircraft
        self.rw = runway
        self.sim = sim
        self.target_agl = target_agl_ft
        self.frame = RunwayFrame(runway)
        self.att = AttitudeHold(aircraft)
        self.spd_pitch = SpeedPitch(aircraft)
        self.done = False
        self.status: dict = {"phase": "go_around"}
        self._thr = 0.0
        self._pitch_cmd = 0.0
        self._first = True
        self._pos_t: Optional[float] = None
        self._gear_sent = False
        self._flaps_cmd: Optional[float] = None
        self._t0 = 0.0
        self.v_go = max(aircraft.v_app + 5.0, min(aircraft.v_climb, aircraft.v_app + 20.0))

    def step(self, st: State, dt: float) -> Controls:
        c = Controls()
        if self.done:
            return c
        a = self.ac
        if self._first:
            self._first = False
            ap_off(self.sim, st)
            self._thr = st.throttle
            self._pitch_cmd = st.pitch_deg
            self._t0 = st.t
            self.base_agl = st.alt_agl_ft
            self.spd_pitch.reset(st)
            self._flaps_cmd = st.flaps
        along, cross = self.frame.locate(st.lat, st.lon)
        self._thr = slew(self._thr, a.climb_throttle, 0.8, dt)
        c.throttle = self._thr
        c.brake_left = c.brake_right = 0.0
        # pitch: first rotate to a fixed go-around attitude, then hold speed
        t = st.t - self._t0
        pmax = 12.0
        if t < 4.0 and st.ias_kt < self.v_go + 10.0:
            pc = slew(self._pitch_cmd, 8.0, 3.0, dt)
        else:
            pc = self.spd_pitch.update(self.v_go, st, dt, 2.0, pmax)
        if st.vs_fpm < 0.0 and st.alt_agl_ft < 300.0:
            pc = max(pc, st.pitch_deg + 1.0)
        if st.ias_kt < ias_floor(a, st.flaps):
            pc = min(pc, st.pitch_deg - 1.0)
        self._pitch_cmd = slew(self._pitch_cmd, pc, 4.0, dt)
        c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
        # straight ahead: hold the runway track
        tcmd = intercept_track(self.rw.heading_true, cross, st.gs_kt, max_angle=15.0)
        terr = geo.wrap180(tcmd - track_for_state(st))
        bank = bank_for_track(terr, st.ias_kt, min(10.0, a.max_bank_deg), gain=0.2, max_rate=2.0)
        c.aileron = self.att.aileron(bank, st, dt)
        # configuration
        if st.vs_fpm > 200.0 and st.alt_agl_ft > 20.0:
            if self._pos_t is None:
                self._pos_t = st.t
            if st.t - self._pos_t > 0.5:
                if a.retractable_gear and not self._gear_sent:
                    c.gear = False
                    self._gear_sent = True
                if st.flaps > a.flaps_approach + 0.01:
                    self._flaps_cmd = slew(self._flaps_cmd, a.flaps_approach, 0.1, dt)
                    c.flaps = self._flaps_cmd
        if st.alt_agl_ft > 500.0 and st.ias_kt > a.v_app + 12.0 and st.vs_fpm > 200.0:
            self._flaps_cmd = slew(self._flaps_cmd, a.flaps_takeoff, 0.05, dt)
            c.flaps = self._flaps_cmd
        if self.att.trim is not None:
            c.trim = self.att.trim
        if st.alt_msl_ft - self.rw.elevation_ft >= self.target_agl:
            self.done = True
        self.status.update(phase="go_around", agl_ft=st.alt_agl_ft, cross_m=cross, ias=st.ias_kt,
                           done=self.done)
        return c
