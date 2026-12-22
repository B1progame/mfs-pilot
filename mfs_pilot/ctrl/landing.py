"""Landing controller: final tracking, flare, touchdown and rollout.

step(state, dt) -> Controls; .status; .done (True once the aircraft is at taxi speed / stopped, or
a go-around is requested); .go_around (bool) when an unstable final, a long float or a bounce
needs a go-around (the orchestrator then runs approach.GoAround).

status after touchdown contains the scoring data: td_sink_fpm, td_cross_m, td_along_m, td_ias,
td_pitch, td_bank, td_hdg_err, bounces.
"""
from __future__ import annotations

import math
from typing import Optional

from .. import geo
from ..types import Aircraft, Controls, Runway, State
from .approach import FinalGuidance
from .common import (NM, AttitudeHold, GroundTrack, SpeedPitch, SpeedThrottle, VsPitch, ap_off,
                     bank_for_track,
                     ias_floor, track_for_state)
from .pid import clamp, lerp_table, slew


class Landing:
    FLARE_LEAD_S = 1.7
    FLARE_KP = 2.5
    FLARE_T_S = 3.5
    THR_TAPER = 0.5
    FLARE_FF = 0.4
    DECRAB = None          # None -> aircraft.extra['decrab'] (default False)
    FLARE_KI = 0.4
    FRAC0 = 0.0
    LAT_G_HI = 0.5
    LAT_G_LO = 0.9
    LAT_R_LO = 4.5
    S_SINK_FPM = 150.0         # in-game S grade thresholds are unknown: these are our targets
    S_CROSS_M = 2.0
    S_ZONE_FRAC = 1.0 / 3.0
    AIM_SHORT_M = 0.0
    DEAD_H = 1.0
    DEAD_TD = 170.0
    DEAD_VREF = 6.0
    DEAD_SLOW = 4.0
    DEAD_ESPD = 0.03
    DEAD_PEND = 1.0
    DEAD_EXP = 1.5
    DEAD_TRIM = 0.02
    THR_END = 0.0
    THR_SLEW = 0.5

    def __init__(self, aircraft: Aircraft, runway: Runway, sim=None, use_ils: bool = True,
                 gust_kt: float = 0.0, td_sink_fpm: float = 90.0, deadstick: bool = False):
        self.ac = aircraft
        self.rw = runway
        self.sim = sim
        self.deadstick = deadstick       # True: treat a stopped engine as dead even if never seen running
        self.guid = FinalGuidance(aircraft, runway, use_ils)
        self.frame = self.guid.frame
        self.gust = gust_kt
        self.td_sink_target = td_sink_fpm
        self.att = AttitudeHold(aircraft)
        self.vs_pitch = VsPitch(aircraft)
        self.thr = SpeedThrottle(aircraft, slew_rate=0.5)
        self.thr.pid.kp, self.thr.pid.ki = 0.07, 0.02
        self.ground = GroundTrack(aircraft)
        self.phase = "final"
        self.done = False
        self.go_around = False
        self.status: dict = {"phase": self.phase}
        self._first = True
        self._pitch_cmd = 0.0
        self._vs_smooth = 0.0
        self._air_vs = 0.0
        self._air_vs_prev = 0.0
        self._h_f = aircraft.flare_height_ft
        self._sink_entry = 300.0
        self._frac0: Optional[float] = None
        self._td_t: Optional[float] = None
        self._td_along = 0.0
        self._thr_flare = 0.0
        self._thr_entry = 0.0
        self._pitch_entry = 0.0
        self._bounces = 0
        self._brake = 0.0
        self._spoilers_sent = False
        self._rev_sent = False
        self._rev_off = False
        self._unstable_t = 0.0
        self._decrab = 0.0
        self._dead = False
        self._roll_cross_max = 0.0
        self._roll_gs_prev: Optional[float] = None
        self._roll_decel_max = 0.0
        self._dead_t = 0.0
        self._seen_running = False
        self.spd_pitch = SpeedPitch(aircraft)
        self._flaps_dead = None
        # piston singles respond fast to pitch; heavier / faster types need the softer law
        light = aircraft.v_app < 80.0
        self.flare_kp = self.FLARE_KP if light else 1.5
        self.flare_ki = self.FLARE_KI if light else 0.25
        self.flare_lead = self.FLARE_LEAD_S if light else 1.5
        self._decrab_on = bool(aircraft.extra.get("decrab", False) if self.DECRAB is None else self.DECRAB)

    # ------------------------------------------------------------------ helpers
    def _flare_height(self, st: State) -> float:
        ac = self.ac
        sink = max(-st.vs_fpm, 0.0)
        ratio = clamp(sink / max(5.3 * ac.v_ref, 1.0), 0.8, 1.5)
        h = max(ac.flare_height_ft * ratio, self.FLARE_T_S * sink / 60.0)
        return self.DEAD_H * h if self._dead else h

    def _speed_target(self, agl: float) -> float:
        ac = self.ac
        low = ac.v_ref + 4.0
        return lerp_table(agl, [(30.0, low), (150.0, max(ac.v_app, low))]) + 0.5 * self.gust

    def _unstable(self, st: State, g) -> Optional[str]:
        ac = self.ac
        tol = 60.0 + 0.0087 * max(g.d_thr, 0.0)
        if abs(g.cross_eff) > 2.0 * tol:
            return "off centreline"
        if -st.vs_fpm > 1400.0:
            return "high sink rate"
        if st.ias_kt < ac.v_ref - 8.0:
            return "slow"
        if st.ias_kt > ac.v_app + 25.0:
            return "fast"
        if ac.retractable_gear and not st.gear_down:
            return "gear not down"
        return None

    # ------------------------------------------------------------------ main
    def step(self, st: State, dt: float) -> Controls:
        c = Controls()
        if st.crashed:
            self.done = True
            self.status.update(phase="crashed", crashed=True, done=True)
            return c
        a = self.ac
        g = self.guid.measure(st)
        if self.AIM_SHORT_M and a.v_app >= 100.0 and not self.done:
            # fast types float further in the flare: aim the glidepath a little before the threshold
            g.dev_ft -= self.AIM_SHORT_M * math.tan(math.radians(a.glide_deg)) / geo.M_PER_FT
        if self._first:
            self._first = False
            ap_off(self.sim, st)
            self.thr.reset()
            self.vs_pitch.reset(st)
            self._pitch_cmd = st.pitch_deg
            self._vs_smooth = st.vs_fpm
        if self.done:
            c.throttle = 0.0
            c.brake_left = c.brake_right = 0.5
            return c
        if not st.on_ground:
            self._air_vs_prev, self._air_vs = self._air_vs, st.vs_fpm
            # engine out (deadstick): latch after 1 s without a running engine
            if st.engine_running:
                self._seen_running = True
            if not st.engine_running and (self._seen_running or self.deadstick):
                self._dead_t += dt
                if self._dead_t > 1.0 and not self._dead:
                    self._dead = True
                    self.spd_pitch.reset(st)
                    self.status["deadstick"] = True
            else:
                self._dead_t = 0.0

        if self.phase in ("final", "flare"):
            if st.on_ground and st.alt_agl_ft < 3.0:
                self._touchdown(st, g)
            else:
                c = self._air(st, dt, g)
                if self.go_around:
                    return c
        if self.phase == "rollout":
            c = self._rollout(st, dt, g, c)
        s = self.status
        s.update(phase=self.phase, agl_ft=st.alt_agl_ft, along_m=g.along, cross_m=g.cross_eff,
                 dev_ft=g.dev_ft, go_around=self.go_around, done=self.done, ias=st.ias_kt)
        return c

    # ------------------------------------------------------------------ airborne
    def _air(self, st: State, dt: float, g) -> Controls:
        c = Controls()
        a = self.ac
        agl = st.alt_agl_ft
        # configuration insurance (the approach should already have set it)
        c.flaps = self._dead_flaps(st, g, agl) if self._dead else a.flaps_landing
        if a.retractable_gear:
            c.gear = True
        # lateral
        tcmd = self.guid.track_cmd(g, st)
        terr = geo.wrap180(tcmd - track_for_state(st))
        lim = self.guid.bank_limit(agl)
        if self.phase == "flare":
            lim = min(lim, 8.0)
        bank = bank_for_track(terr, st.ias_kt, lim, gain=self.LAT_G_HI if agl > 60.0 else self.LAT_G_LO,
                              max_rate=3.0 if agl > 60.0 else self.LAT_R_LO)
        c.aileron = self.att.aileron(bank, st, dt)
        floor = ias_floor(a, st.flaps)
        if self.phase == "final":
            h_f = self._flare_height(st)
            if agl <= h_f:
                self.phase = "flare"
                self._h_f = h_f
                if self._dead:
                    self.td_sink_target = max(self.td_sink_target, self.DEAD_TD)
                self._sink_entry = max(-st.vs_fpm, self.td_sink_target + 60.0)
                self._frac0 = None
                self._thr_flare = st.throttle
                self._thr_entry = st.throttle
                self._pitch_entry = st.pitch_deg
                self.vs_pitch.pid.kp = self.flare_kp
                self.vs_pitch.pid.ki = self.flare_ki
            else:
                # go-around checks on short final
                if agl < 300.0 and agl > h_f + 5.0 and not self._dead:
                    r = self._unstable(st, g)
                    self._unstable_t = self._unstable_t + dt if r else 0.0
                    if self._unstable_t > 2.0:
                        self.go_around = True
                        self.done = True
                        self.status["go_around_reason"] = r
                        return c
                if self._dead:
                    return self._dead_final(st, dt, g, c, agl, floor)
                vs_cmd = self.guid.glide_vs(g, st)
                self._vs_smooth = slew(self._vs_smooth, vs_cmd, 500.0, dt)
                vs_use = self._vs_smooth
                if st.ias_kt < floor + 3.0:
                    vs_use = min(vs_use, 0.0)
                pc = self.vs_pitch.update(vs_use, st, dt, -10.0, a.flare_pitch_deg + 2.0)
                thr = self.thr.update(self._speed_target(agl), st, dt, ff=0.4, tmin=0.0,
                                      tmax=a.climb_throttle)
                if st.ias_kt < floor:
                    pc = min(pc, st.pitch_deg - 1.5)
                    thr = max(thr, 0.9)
                self._pitch_cmd = slew(self._pitch_cmd, pc, 4.0, dt)
                c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
                c.throttle = thr
                if self.att.trim is not None:
                    c.trim = self.att.trim
                self.status["vs_cmd"] = vs_use
                return c
        # ---- flare
        h = max(agl, 0.0)
        # lead the flare by the pitch -> flight path lag: judge the height we will have in ~1.5 s
        h_eff = max(h - self.flare_lead * max(-st.vs_fpm, 0.0) / 60.0, 0.0)
        frac = clamp(h_eff / max(self._h_f, 1.0), 0.0, 1.0)
        if self._frac0 is None:
            self._frac0 = max(frac, 0.2)
        sink = self.td_sink_target + (min(frac / self._frac0, 1.0) if self.FRAC0 else frac) * (self._sink_entry - self.td_sink_target)
        vs_cmd = -sink
        self._vs_smooth = slew(self._vs_smooth, vs_cmd, 700.0, dt)
        pmax = a.flare_pitch_deg + 2.0
        if st.ias_kt < 0.9 * a.v_stall_clean or (self._dead and st.ias_kt < a.v_ref - self.DEAD_SLOW and False):
            pmax = min(pmax, st.pitch_deg)
        if self._dead:
            # no power: scheduled pitch ramp by height (energy is spent once), small sink trim
            f = clamp(h / max(self._h_f, 1.0), 0.0, 1.0)
            p_end = a.flare_pitch_deg * self.DEAD_PEND
            base = self._pitch_entry + (p_end - self._pitch_entry) * (1.0 - f) ** self.DEAD_EXP
            err = (-st.vs_fpm) - (self.td_sink_target + f * (self._sink_entry - self.td_sink_target))
            pc = clamp(base + clamp(self.DEAD_TRIM * err, -2.0, 3.0), -3.0, pmax)
        else:
            pc = self.vs_pitch.update(self._vs_smooth, st, dt, -3.0, pmax)
        if self.FLARE_FF and not self._dead:
            pc = min(pc + self.FLARE_FF * (1.0 - frac) * max(a.flare_pitch_deg - self._pitch_entry, 0.0),
                     pmax)
        self._pitch_cmd = slew(self._pitch_cmd, pc, 3.5, dt)
        c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
        # throttle to idle
        cap = clamp((h - self.THR_END * self._h_f) / max(self.THR_TAPER * self._h_f, 1.0), 0.0, 1.0)
        self._thr_flare = slew(self._thr_flare, self._thr_entry * cap, self.THR_SLEW, dt)
        c.throttle = self._thr_flare
        # decrab with the rudder in the last part of the flare
        crab = geo.wrap180(self.rw.heading_true - st.heading_true)
        blend = clamp(1.0 - h / max(0.6 * self._h_f, 1.0), 0.0, 1.0)
        c.rudder = clamp(0.04 * crab, -0.5, 0.5) * blend if (self._decrab_on and abs(crab) > 1.5) else 0.0
        # bounce / long float handling
        if self._dead:
            pass                      # no power: commit to the landing
        elif self._bounces and h > 15.0:
            self.go_around = True
            self.done = True
            self.status["go_around_reason"] = "bounce"
        elif st.vs_fpm > 200.0 and h > 12.0:
            self.go_around = True
            self.done = True
            self.status["go_around_reason"] = "ballooned"
        elif g.along > 0.45 * self.rw.length_m and h > 3.0:
            self.go_around = True
            self.done = True
            self.status["go_around_reason"] = "floated long"
        self.status["vs_cmd"] = self._vs_smooth
        return c

    # ------------------------------------------------------------------ deadstick
    def _dead_flaps(self, st: State, g, agl: float) -> float:
        """Energy management without power: flaps are the only drag / lift lever we have."""
        a = self.ac
        cur = a.flaps_landing if self._flaps_dead is None else self._flaps_dead
        if self._flaps_dead is None:
            cur = st.flaps
        if agl > 120.0:
            if g.dev_ft > 120.0:
                cur = a.flaps_landing                     # high: all the drag we have
            elif g.dev_ft > 40.0:
                cur = max(cur, a.flaps_approach)
            elif g.dev_ft < -70.0:
                cur = min(cur, a.flaps_approach * 0.5)    # low: stretch the glide
        else:
            if g.dev_ft > 20.0:
                cur = a.flaps_landing
        self._flaps_dead = cur
        return cur

    def _dead_final(self, st: State, dt: float, g, c: Controls, agl: float, floor: float) -> Controls:
        a = self.ac
        # best-glide speed until the flare, then the normal threshold speed
        v_glide = float(a.extra.get("v_glide", a.v_app))
        tgt = lerp_table(agl, [(30.0, a.v_ref + self.DEAD_VREF), (120.0, v_glide)]) + 0.5 * self.gust
        # energy: when low, fly a little faster (better glide ratio); when high, slower
        tgt += clamp(self.DEAD_ESPD * g.dev_ft, -3.0, 8.0) if agl > 150.0 else 0.0
        pc = self.spd_pitch.update(max(tgt, floor + 4.0), st, dt, -12.0, a.flare_pitch_deg + 2.0)
        self._pitch_cmd = slew(self._pitch_cmd, pc, 3.0, dt)
        c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
        c.throttle = 0.0
        if self.att.trim is not None:
            c.trim = self.att.trim
        self.status["vs_cmd"] = st.vs_fpm
        return c

    # ------------------------------------------------------------------ touchdown / rollout
    def _touchdown(self, st: State, g) -> None:
        if self._td_t is not None and self.phase == "rollout":
            return
        sink = -min(self._air_vs, self._air_vs_prev) if self._air_vs_prev else -self._air_vs
        first = self._td_t is None
        self._td_t = st.t
        self.phase = "rollout"
        self._brake = 0.0
        self.att.reset()
        self._pitch_cmd = st.pitch_deg
        if first:
            self._td_along = g.along
            self.status.update(
                td_sink_fpm=max(sink, 0.0), td_cross_m=g.cross, td_along_m=g.along,
                td_ias=st.ias_kt, td_pitch=st.pitch_deg, td_bank=st.bank_deg,
                td_hdg_err=geo.wrap180(self.rw.heading_true - st.heading_true),
                td_t=st.t, bounces=self._bounces)
            self._grade_metrics()
            ac = self.ac
            if self.sim is not None and ac.extra.get("spoilers", ac.v_app >= 110.0):
                try:
                    self.sim.event("SPOILERS_ON")
                except Exception:  # noqa: BLE001
                    pass
                self._spoilers_sent = True
            ev = ac.extra.get("reverse_event")
            if self.sim is not None and ev:
                try:
                    self.sim.event(ev)
                    self._rev_sent = True
                except Exception:  # noqa: BLE001
                    pass

    def _grade_metrics(self) -> None:
        """Our own S-grade checklist (sink, centreline, zone, bounce, smooth rollout)."""
        s = self.status
        sink_ok = s.get("td_sink_fpm", 1e9) <= self.S_SINK_FPM
        cross_ok = abs(s.get("td_cross_m", 1e9)) <= self.S_CROSS_M
        zone_ok = 0.0 <= s.get("td_along_m", -1.0) <= self.S_ZONE_FRAC * self.rw.length_m
        bounce_ok = self._bounces == 0
        s.update(s_sink_ok=sink_ok, s_cross_ok=cross_ok, s_zone_ok=zone_ok, s_bounce_ok=bounce_ok,
                 s_ok=bool(sink_ok and cross_ok and zone_ok and bounce_ok),
                 rollout_cross_max_m=self._roll_cross_max, rollout_decel_max_ms2=self._roll_decel_max)

    def _rollout(self, st: State, dt: float, g, c: Controls) -> Controls:
        c = Controls()
        a = self.ac
        if not st.on_ground and st.alt_agl_ft > 1.0:
            # bounced: fly it again
            self._bounces += 1
            self.status["bounces"] = self._bounces
            self.phase = "flare"
            self._sink_entry = self.td_sink_target + 60.0
            self._thr_flare = 0.0
            self.vs_pitch.reset(st)
            self._vs_smooth = st.vs_fpm
            self._pitch_cmd = st.pitch_deg
            return self._air(st, dt, g)
        t = st.t - (self._td_t or st.t)
        along = g.along
        self._roll_cross_max = max(self._roll_cross_max, abs(g.cross))
        if self._roll_gs_prev is not None and dt > 0 and t > 1.0:
            dec = (self._roll_gs_prev - st.gs_kt) * geo.KT_TO_MS / dt
            self._roll_decel_max = max(self._roll_decel_max, dec)
        self._roll_gs_prev = st.gs_kt
        c.throttle = 0.0
        c.flaps = None
        # directional control
        hdg_cmd = geo.wrap360(self.rw.heading_true - clamp(0.8 * g.cross, -6.0, 6.0))
        rud, steer = self.ground.update(hdg_cmd, st, dt)
        c.rudder, c.steering = rud, steer
        c.aileron = self.att.aileron(0.0, st, dt)
        # derotate gently, then neutral
        self._pitch_cmd = slew(self._pitch_cmd, 0.0, 1.5, dt)
        if st.pitch_deg > 1.0:
            c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
        else:
            c.elevator = 0.0
        nose_down = st.pitch_deg < 2.0 or t > 4.0
        # brakes: gentle baseline, more if the remaining runway needs it
        gs_ms = st.gs_kt * geo.KT_TO_MS
        rem = max(self.rw.length_m - along - 60.0, 40.0)
        a_req = gs_ms * gs_ms / (2.0 * rem)
        want = clamp(max(1.8, 1.3 * a_req) / 4.5, 0.0, 1.0) if nose_down else 0.0
        if t < 1.0:
            want = 0.0
        self._brake = slew(self._brake, want, 1.0, dt)
        c.brake_left = c.brake_right = self._brake
        if st.gs_kt < 60.0 and self._rev_sent and not self._rev_off:
            off = a.extra.get("reverse_off_event")
            if off and self.sim is not None:
                try:
                    self.sim.event(off)
                except Exception:  # noqa: BLE001
                    pass
            self._rev_off = True
        if st.gs_kt <= max(a.v_taxi_kt, 4.0) and t > 2.0:
            self.done = True
            self.status["stopped_along_m"] = along
            self._grade_metrics()
        self.status["brake"] = self._brake
        return c
