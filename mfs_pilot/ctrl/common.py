"""Shared hand-flying building blocks (attitude, speed, vertical speed, lateral laws).

Everything here is parameterised by types.Aircraft only: gains are scaled with the aircraft's
reference speeds so the same code flies a C172, a turboprop and a jet.

Conventions follow types.py: bank + = right wing down, pitch + = nose up, elevator + = back stick,
aileron + = roll right, rudder + = yaw right, track/heading in degrees TRUE.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

from .. import geo
from ..types import Aircraft, State
from .pid import PID, clamp, slew

NM = 1852.0
FT = geo.M_PER_FT
G = 9.80665
# vertical speed (ft/min) produced by 1 kt of speed on a 1 degree path
FPM_PER_KT_DEG = 101.2686 * math.pi / 180.0


def ias_floor(ac: Aircraft, flaps: float = 0.0) -> float:
    """Lowest speed we are willing to fly (about 1.2 Vs, a bit lower with flaps)."""
    base = 1.2 * ac.v_stall_clean * (1.0 - 0.15 * clamp(flaps, 0.0, 1.0))
    if flaps >= 0.5:                       # landing config: v_ref is the authority
        base = min(base, 0.93 * ac.v_ref)
    return base


def gamma_deg(vs_fpm: float, ias_kt: float) -> float:
    return vs_fpm / (FPM_PER_KT_DEG * max(ias_kt, 40.0))


def vs_for_gamma(gamma: float, speed_kt: float) -> float:
    return gamma * FPM_PER_KT_DEG * max(speed_kt, 40.0)


def bank_for_rate(rate_dps: float, tas_kt: float) -> float:
    """Bank angle for a coordinated turn at rate_dps (signed)."""
    v = max(tas_kt, 40.0) * geo.KT_TO_MS
    return math.degrees(math.atan(v * math.radians(rate_dps) / G))


def bank_for_track(track_err_deg: float, ias_kt: float, max_bank: float,
                   gain: float = 0.30, max_rate: float = 3.0) -> float:
    """Bank command that turns toward a track/heading error (err = target - current).

    Commands a turn rate proportional to the error (limited to a standard rate) and converts it to
    a bank angle with the aircraft's speed, so a fast jet banks more than a slow piston."""
    rate = clamp(gain * track_err_deg, -max_rate, max_rate)
    return clamp(bank_for_rate(rate, ias_kt), -max_bank, max_bank)


def track_for_state(st: State) -> float:
    """Ground track when moving fast enough to be meaningful, else the heading."""
    return st.track_true if st.gs_kt > 30.0 else st.heading_true


def intercept_track(course: float, xtk_m: float, gs_kt: float, lookahead_s: float = 18.0,
                    max_angle: float = 35.0, min_look_m: float = 700.0) -> float:
    """Track to fly to converge on a course line. xtk_m > 0 means right of the course."""
    look = max(gs_kt * geo.KT_TO_MS * lookahead_s, min_look_m)
    ang = clamp(math.degrees(math.atan2(xtk_m, look)), -max_angle, max_angle)
    return geo.wrap360(course - ang)


def turn_lead_m(delta_deg: float, ias_kt: float, bank_deg: float = 20.0) -> float:
    """Distance before a waypoint at which to start a fly-by turn of delta_deg."""
    d = min(abs(delta_deg), 120.0)
    v = max(ias_kt, 60.0) * geo.KT_TO_MS
    r = v * v / (G * math.tan(math.radians(max(bank_deg, 5.0))))
    return r * math.tan(math.radians(d) / 2.0)


class RunwayFrame:
    """Position relative to a runway: along (+ down the runway from threshold), cross (+ right)."""

    def __init__(self, rw):
        self.rw = rw

    @property
    def heading(self) -> float:
        return self.rw.heading_true

    def locate(self, lat: float, lon: float) -> Tuple[float, float]:
        return geo.along_cross(self.rw.threshold_lat, self.rw.threshold_lon,
                               self.rw.heading_true, lat, lon)

    def point(self, along_m: float, cross_m: float = 0.0) -> Tuple[float, float]:
        lat, lon = geo.offset(self.rw.threshold_lat, self.rw.threshold_lon,
                              self.rw.heading_true, along_m)
        if cross_m:
            lat, lon = geo.offset(lat, lon, self.rw.heading_true + 90.0, cross_m)
        return lat, lon


class AttitudeHold:
    """Pitch and bank hold with speed-scaled gains and slow auto-trim.

    elevator(): PID on pitch with pitch-rate damping. aileron(): PD on bank with roll-rate damping.
    Control effectiveness grows with speed squared, so gains are scaled by (v_app / ias)."""

    def __init__(self, ac: Aircraft):
        self.ac = ac
        self.ref = max(ac.v_app, 1.3 * ac.v_stall_clean, 30.0)
        self.pitch_pid = PID(0.06, 0.02, 0.020, -1.0, 1.0, i_limit=0.6)
        self.trim: Optional[float] = None       # None until the sim told us the trim position
        self._trim_ok = True

    def _scale(self, ias: float) -> float:
        return clamp(self.ref / max(ias, 0.5 * self.ref), 0.55, 1.8)

    def elevator(self, pitch_cmd: float, st: State, dt: float) -> float:
        k = self._scale(st.ias_kt)
        if self.trim is None and self._trim_ok:
            t = st.raw.get("trim") if isinstance(st.raw, dict) else None
            if t is None:
                self._trim_ok = False
            else:
                self.trim = float(t)
        err = pitch_cmd - st.pitch_deg
        out = clamp(k * self.pitch_pid.update_error(err, dt, rate=-st.q_rate), -1.0, 1.0)
        if self.trim is not None and dt > 0:
            # move the trim slowly so the integral term drains into it
            self.trim = clamp(self.trim + 0.03 * self.pitch_pid.integral * dt, -1.0, 1.0)
        return out

    def aileron(self, bank_cmd: float, st: State, dt: float) -> float:
        k = self._scale(st.ias_kt)
        return clamp(k * (0.03 * (bank_cmd - st.bank_deg) - 0.015 * st.p_rate), -1.0, 1.0)

    def reset(self) -> None:
        self.pitch_pid.reset()


class VsPitch:
    """Vertical-speed hold producing a pitch command (deg).

    pitch_cmd = gamma_cmd + O, where O is a learned angle-of-attack offset (PI on flight path
    angle error). gamma = vs / (1.77 * ias) so the gain automatically scales with speed."""

    def __init__(self, ac: Aircraft, kp: float = 0.5, ki: float = 0.12):
        self.ac = ac
        self.pid = PID(kp, ki, 0.0, -10.0, 18.0, i_limit=18.0)
        self._ready = False

    def reset(self, st: Optional[State] = None) -> None:
        self._ready = False
        self.pid.reset()
        if st is not None:
            self._preload(st)

    def _preload(self, st: State) -> None:
        g = gamma_deg(st.vs_fpm, st.ias_kt)
        self.pid.reset(integral=clamp(st.pitch_deg - g, -10.0, 18.0))
        self._ready = True

    def update(self, vs_cmd: float, st: State, dt: float, pmin: float = -10.0,
               pmax: float = 15.0) -> float:
        if not self._ready:
            self._preload(st)
        k = 1.0 / (FPM_PER_KT_DEG * max(st.ias_kt, 40.0))
        g_cmd = vs_cmd * k
        g_now = st.vs_fpm * k
        o = self.pid.update_error(g_cmd - g_now, dt, rate=0.0)
        return clamp(g_cmd + o, pmin, pmax)


class SpeedPitch:
    """Hold an airspeed with pitch (power fixed, e.g. climb at full power)."""

    def __init__(self, ac: Aircraft, kp: float = 0.6, ki: float = 0.05, kd: float = 1.5):
        self.ac = ac
        self.kp0, self.kd0 = kp, kd
        self.pid = PID(kp, ki, kd, -20.0, 25.0, i_limit=25.0)
        self._ready = False
        self._prev_ias: Optional[float] = None
        self._acc = 0.0

    def reset(self, st: Optional[State] = None) -> None:
        self._ready = False
        self._prev_ias = None
        self.pid.reset()
        if st is not None:
            self.pid.reset(integral=clamp(st.pitch_deg, -20.0, 25.0))
            self._ready = True

    def update(self, target_kt: float, st: State, dt: float, pmin: float, pmax: float) -> float:
        if not self._ready:
            self.pid.reset(integral=clamp(st.pitch_deg, -20.0, 25.0))
            self._ready = True
        if self._prev_ias is not None and dt > 0:
            a = (st.ias_kt - self._prev_ias) / dt
            self._acc += 0.2 * (a - self._acc)
        self._prev_ias = st.ias_kt
        # kp/kd scaled so one knot matters less on a fast aircraft
        s = clamp(100.0 / max(st.ias_kt, 50.0), 0.35, 1.5)
        self.pid.kp, self.pid.kd = self.kp0 * s, self.kd0 * s
        # fast -> pitch up: error = ias - target
        out = self.pid.update_error(st.ias_kt - target_kt, dt, rate=self._acc)
        return clamp(out, pmin, pmax)


class SpeedThrottle:
    """Hold an airspeed with the throttle (PI + feed-forward, slew limited)."""

    def __init__(self, ac: Aircraft, slew_rate: float = 0.35):
        self.ac = ac
        self.pid = PID(0.05, 0.012, 0.0, -1.0, 1.0, i_limit=0.6)
        self.slew_rate = slew_rate
        self.out: Optional[float] = None
        self._ready = False

    def reset(self) -> None:
        self._ready = False
        self.out = None
        self.pid.reset()

    def update(self, target_kt: float, st: State, dt: float, ff: float = 0.5,
               tmin: float = 0.0, tmax: float = 1.0) -> float:
        if not self._ready:
            self.pid.reset(integral=clamp(st.throttle - ff, -0.6, 0.6))
            self.out = clamp(st.throttle, tmin, tmax)
            self._ready = True
        raw = ff + self.pid.update_error(target_kt - st.ias_kt, dt)
        tgt = clamp(raw, tmin, tmax)
        self.out = slew(self.out if self.out is not None else tgt, tgt, self.slew_rate, dt)
        return self.out


class GroundTrack:
    """Heading hold on the ground via rudder (+ nose wheel steering at low speed)."""

    def __init__(self, ac: Aircraft):
        self.ac = ac

    def update(self, hdg_cmd: float, st: State, dt: float, kp: float = 0.03,
               kd: float = 0.02) -> Tuple[float, float]:
        err = geo.wrap180(hdg_cmd - st.heading_true)
        u = clamp(kp * err - kd * st.r_rate, -1.0, 1.0)
        rud = u
        steer = 0.0
        if st.ias_kt < 0.5 * self.ac.vr and st.gs_kt < 40.0:
            steer = clamp(0.25 * u, -1.0, 1.0)
        return rud, steer


def ap_off(sim, st: State) -> bool:
    """Disengage the built-in autopilot if it is on (AP_MASTER toggles). True if event was sent."""
    if sim is not None and st.ap_master:
        try:
            sim.event("AP_MASTER")
        except Exception:  # noqa: BLE001
            return False
        return True
    return False
