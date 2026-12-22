"""Takeoff controller: line-up check, power ramp, centreline roll, rotation, initial climb.

step(state, dt) -> Controls.  .done is True when the aircraft passed `handover_agl_ft`, when the
takeoff was rejected and the aircraft has stopped, or when the line-up check refused to go
(status["failed"]).  status["rejected"] tells a rejected takeoff.
"""
from __future__ import annotations

from typing import Optional

from .. import geo
from ..types import Aircraft, Controls, Runway, State
from .common import (AttitudeHold, GroundTrack, RunwayFrame, SpeedPitch, ap_off, bank_for_track,
                     intercept_track, track_for_state)
from .pid import clamp, slew


class Takeoff:
    def __init__(self, aircraft: Aircraft, runway: Runway, sim=None,
                 handover_agl_ft: float = 500.0, rot_pitch_deg: Optional[float] = None,
                 takeoff_throttle: float = 1.0):
        self.ac = aircraft
        self.rw = runway
        self.frame = RunwayFrame(runway)
        self.sim = sim
        self.handover_agl = handover_agl_ft
        self.rot_pitch = rot_pitch_deg if rot_pitch_deg is not None else float(
            aircraft.extra.get("takeoff_pitch_deg", 9.0))
        self.to_throttle = takeoff_throttle
        self.att = AttitudeHold(aircraft)
        self.ground = GroundTrack(aircraft)
        self.spd_pitch = SpeedPitch(aircraft)
        self.phase = "lineup"
        self.done = False
        self.failed = False
        self.rejected = False
        self.status: dict = {"phase": self.phase}
        self._thr = 0.0
        self._pitch_cmd = 0.0
        self._t0: Optional[float] = None
        self._gear_up_sent = False
        self._flaps_cmd: Optional[float] = None
        self._flap_start = False
        self._liftoff_along: Optional[float] = None
        self._first = True
        # rotation rate (deg/s): lighter aircraft rotate a little faster
        self._rot_rate = 3.0 if aircraft.vr < 80 else 2.5 if aircraft.vr < 130 else 2.0
        # v2: a safe climb-out speed derived from the aircraft's own numbers
        self.v2 = max(aircraft.vr + 5.0, min(aircraft.v_climb, aircraft.vr + 12.0))
        self._pos_rate_t: Optional[float] = None

    # ------------------------------------------------------------------ helpers
    def _fail(self, reason: str) -> Controls:
        self.failed = True
        self.done = True
        self.status.update(phase="failed", failed=True, reason=reason)
        return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)

    def _reject(self, st: State, reason: str) -> None:
        self.phase = "reject"
        self.rejected = True
        self.status.update(rejected=True, reason=reason, reject_ias=st.ias_kt)

    def _centreline_cmd(self, cross: float) -> float:
        return geo.wrap360(self.rw.heading_true - clamp(0.6 * cross, -5.0, 5.0))

    # ------------------------------------------------------------------ main
    def step(self, st: State, dt: float) -> Controls:
        if self.done:
            return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0) if self.rejected \
                else Controls()
        if st.crashed:
            return self._fail("crashed")
        along, cross = self.frame.locate(st.lat, st.lon)
        herr = geo.wrap180(self.rw.heading_true - st.heading_true)
        c = Controls()
        if self._first:
            self._first = False
            self._t0 = st.t
            ap_off(self.sim, st)
            self._thr = st.throttle if not st.on_ground else 0.0
            if st.on_ground:
                half = self.rw.width_m / 2.0
                ok = (abs(cross) <= half and abs(herr) <= 20.0
                      and along >= -50.0 and st.engine_running)
                self.status.update(lineup_ok=ok, lineup_cross_m=cross, lineup_hdg_err=herr,
                                   remaining_m=self.rw.length_m - along)
                if not ok:
                    reason = ("engine not running" if not st.engine_running else
                              "not aligned with runway")
                    return self._fail(reason)
            c.flaps = self.ac.flaps_takeoff
            c.mixture = 1.0
            c.prop = 1.0
            c.parking_brake = False
            self.phase = "roll" if st.on_ground else "climb"
            if not st.on_ground:
                self.spd_pitch.reset(st)

        ias, agl = st.ias_kt, st.alt_agl_ft
        s = self.status
        s.update(phase=self.phase, ias=ias, along_m=along, cross_m=cross, agl_ft=agl,
                 t=st.t - (self._t0 or st.t))

        # -------------------------------------------------------------- reject checks
        if self.phase in ("roll", "rotate") and st.on_ground and ias < 0.7 * self.ac.vr:
            t_roll = st.t - (self._t0 or st.t)
            if not st.engine_running and t_roll > 1.0:
                self._reject(st, "engine failure")
            elif abs(cross) > 0.6 * self.rw.width_m / 2.0 + 1.0:
                self._reject(st, "off centreline")
            elif abs(herr) > 25.0:
                self._reject(st, "heading deviation")
            elif t_roll > 14.0 and ias < 0.25 * self.ac.vr:
                self._reject(st, "no acceleration")
        if self.phase == "reject":
            thr = slew(self._thr, 0.0, 1.5, dt)
            self._thr = thr
            c.throttle = thr
            c.brake_left = c.brake_right = 1.0
            c.elevator = 0.0
            c.aileron = 0.0
            rud, steer = self.ground.update(self._centreline_cmd(cross), st, dt)
            c.rudder, c.steering = rud, steer
            if st.gs_kt < 2.0 and ias < 3.0:
                self.done = True
            s["phase"] = "reject"
            return c

        # -------------------------------------------------------------- roll
        if self.phase == "roll":
            self._thr = slew(self._thr, self.to_throttle, 0.3 if self.ac.engines > 0 else 0.3, dt)
            c.throttle = self._thr
            hold = self._thr < 0.5 and st.gs_kt < 3.0
            c.brake_left = c.brake_right = 1.0 if hold else 0.0
            rud, steer = self.ground.update(self._centreline_cmd(cross), st, dt)
            c.rudder, c.steering = rud, steer
            c.aileron = 0.0
            c.elevator = 0.0
            if ias >= self.ac.vr:
                self.phase = "rotate"
                self._pitch_cmd = max(st.pitch_deg, 0.0)
                self.att.reset()
                s.update(rotate_ias=ias, rotate_along_m=along)
            elif not st.on_ground:
                self.phase = "climb"
                self.spd_pitch.reset(st)
            return c

        # -------------------------------------------------------------- rotate
        if self.phase == "rotate":
            self._thr = slew(self._thr, self.to_throttle, 0.3, dt)
            c.throttle = self._thr
            c.brake_left = c.brake_right = 0.0
            self._pitch_cmd = slew(self._pitch_cmd, self.rot_pitch, self._rot_rate, dt)
            c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
            if st.on_ground:
                rud, steer = self.ground.update(self._centreline_cmd(cross), st, dt)
                c.rudder, c.steering = rud, steer
                c.aileron = 0.0
            else:
                c.rudder = 0.0
                c.aileron = self.att.aileron(0.0, st, dt)
                self.phase = "climb"
                self._liftoff_along = along
                s.update(liftoff_ias=ias, liftoff_along_m=along)
                self.spd_pitch.reset(st)
                self._pos_rate_t = None
            return c

        # -------------------------------------------------------------- climb
        if self.phase == "climb":
            self._thr = slew(self._thr, self.to_throttle, 0.3, dt)
            c.throttle = self._thr
            if st.on_ground and agl < 1.0 and ias < self.ac.vr - 5.0:
                # settled back onto the runway: keep it simple and fly the ground roll again
                self.phase = "roll"
                return c
            # pitch: speed hold around v2, but never less than a safe minimum climb attitude
            pmin = 4.0 if agl < 150.0 else 2.0
            pmax = self.rot_pitch + 6.0
            target = self.v2
            pc = self.spd_pitch.update(target, st, dt, pmin, pmax)
            if st.vs_fpm < 0.0 and agl < 200.0:
                pc = max(pc, st.pitch_deg + 1.0)
            self._pitch_cmd = slew(self._pitch_cmd, pc, 4.0, dt)
            c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
            # lateral: hold runway track
            tcmd = intercept_track(self.rw.heading_true, cross, st.gs_kt, max_angle=15.0)
            terr = geo.wrap180(tcmd - track_for_state(st))
            bank = bank_for_track(terr, ias, min(10.0, self.ac.max_bank_deg), gain=0.2,
                                  max_rate=2.0)
            if agl < 50.0:
                bank = clamp(bank, -4.0, 4.0)
            c.aileron = self.att.aileron(bank, st, dt)
            c.rudder = 0.0
            c.steering = 0.0
            c.brake_left = c.brake_right = 0.0
            # positive rate -> gear up
            if st.vs_fpm > 150.0 and agl > 30.0:
                if self._pos_rate_t is None:
                    self._pos_rate_t = st.t
            if (self._pos_rate_t is not None and st.t - self._pos_rate_t > 0.5
                    and self.ac.retractable_gear and not self._gear_up_sent):
                c.gear = False
                self._gear_up_sent = True
                s["gear_up_agl"] = agl
            # flaps: retract on schedule once high and fast enough
            if (agl >= 400.0 and ias >= max(self.v2 + 3.0, 1.25 * self.ac.v_stall_clean)
                    and st.vs_fpm > 200.0):
                if self._flaps_cmd is None:
                    self._flaps_cmd = max(st.flaps, self.ac.flaps_takeoff)
                self._flaps_cmd = slew(self._flaps_cmd, 0.0, 0.05, dt)
                c.flaps = self._flaps_cmd
            if self.att.trim is not None:
                c.trim = self.att.trim
            if agl >= self.handover_agl:
                self.done = True
                s.update(phase="done", handover=True)
            s["phase"] = "done" if self.done else self.phase
            s["v2"] = self.v2
            return c
        return c
