"""En-route controller: climb, cruise and descent along a waypoint list.

Two modes:
  * "ap"   - the aircraft's own autopilot flies (HDG bug steered along our great-circle legs,
             VS then ALT hold, our own throttle for speed). The readbacks are monitored and on a
             persistent mismatch the controller switches itself to "hand".
  * "hand" - we fly the aircraft: bank-to-track law with cross-track correction, pitch to
             speed (climb), pitch to vertical speed / altitude (cruise, descent), throttle PI.

step(state, dt) -> Controls, .status (dict), .done (True at the final waypoint), .mode.
The last waypoint is the fix handed to the approach controller (its alt_ft is the altitude the
descent aims for; otherwise `end_alt_ft`).
"""
from __future__ import annotations

import math
from typing import List, Optional

from .. import geo
from ..types import Aircraft, Controls, State, Waypoint
from .common import (NM, AttitudeHold, SpeedPitch, SpeedThrottle, VsPitch, ap_off, bank_for_track,
                     ias_floor, intercept_track, track_for_state, turn_lead_m)
from .pid import clamp, lerp_table, slew

_CLIMB_VS_TABLE = [(60.0, 400.0), (80.0, 550.0), (120.0, 1000.0), (190.0, 1700.0), (260.0, 2500.0)]


def climb_vs_for(ac: Aircraft) -> float:
    return float(ac.extra.get("climb_vs_fpm", lerp_table(ac.v_climb, _CLIMB_VS_TABLE)))


def max_descent_for(ac: Aircraft) -> float:
    if "max_descent_fpm" in ac.extra:
        return float(ac.extra["max_descent_fpm"])
    return 700.0 if ac.v_cruise < 150 else 1500.0 if ac.v_cruise < 260 else 2000.0


def arrival_speed(ac: Aircraft) -> float:
    """Speed at the approach fix: comfortably below flap speed, above approach speed."""
    return clamp(1.3 * ac.v_app, ac.v_app + 15.0, ac.v_flap_extend - 5.0)


class Enroute:
    def __init__(self, aircraft: Aircraft, waypoints: List[Waypoint], cruise_alt_ft: float,
                 sim=None, mode: str = "auto", end_alt_ft: Optional[float] = None,
                 dest_elev_ft: float = 0.0, ap_available: Optional[bool] = None,
                 capture_nm: float = 1.0):
        self.ac = aircraft
        self.wps = list(waypoints)
        self.cruise_alt = float(cruise_alt_ft)
        self.sim = sim
        last = self.wps[-1] if self.wps else None
        self.end_alt = float(end_alt_ft if end_alt_ft is not None else
                             (last.alt_ft if last is not None and last.alt_ft is not None
                              else dest_elev_ft + 2500.0))
        self.capture_m = capture_nm * NM
        self.idx = 0
        self.leg_from: Optional[tuple] = None
        self.phase = "climb"
        self._climb_vs = None
        self.done = False
        self.status: dict = {"phase": self.phase}
        # mode selection
        if ap_available is None:
            ap_available = True
            caps = getattr(sim, "capabilities", None)
            if callable(caps):
                try:
                    ap_available = bool(caps().get("ap_available", True))
                except Exception:  # noqa: BLE001
                    ap_available = True
        want = mode.lower()
        self.mode = "hand" if want == "hand" or (want in ("auto", "ap") and not ap_available) \
            or sim is None else "ap"
        self.ap_fail_reason: Optional[str] = None
        # controllers
        self.att = AttitudeHold(aircraft)
        self.vs_pitch = VsPitch(aircraft)
        self.spd_pitch = SpeedPitch(aircraft)
        self.thr = SpeedThrottle(aircraft)
        self._hand_sub: Optional[str] = None      # "spd_pitch" | "vs_pitch"
        self._recover = False
        self._pitch_cmd = 0.0
        self._wca = 0.0
        self.floor_ft = 0.0                        # terrain: never aim below this far from the arrival
        self._planned: Optional[tuple] = None
        self._first = True
        self._flaps_cmd: Optional[float] = None
        # autopilot bookkeeping
        self._ap_next = 0.0
        self._ap_attempts = {"master": 0, "hdg": 0, "vmode": 0}
        self._ap_last_try = {"master": -99.0, "hdg": -99.0, "vmode": -99.0}
        self._ap_settled_at: Optional[float] = None
        self._ap_hdg_sent: Optional[float] = None
        self._ap_hdg_t = -99.0
        self._ap_vs_sent: Optional[float] = None
        self._ap_alt_sent: Optional[float] = None
        self._ap_vmode: Optional[str] = None
        self._ap_vs_t, self._ap_fails, self._ap_retry_at = -99.0, 0, None
        self._away_t = 0.0
        self._retrim = False
        self._levelled = False
        self._bad = {"xtk": 0.0, "alt": 0.0, "vs": 0.0}
        self._vs_cmd_smooth: Optional[float] = None

    # ------------------------------------------------------------------ navigation
    def _alt(self, st: State) -> float:
        """Cruise altitudes (ATC, flight plan) mean the altimeter; descent is planned in true altitude."""
        return st.alt_ind_ft if self.phase != "descent" and st.alt_ind_ft else st.alt_msl_ft

    def _game_waypoint(self, st: State, togo_m: float) -> Optional[tuple]:
        """Next waypoint of the flight plan loaded in the sim, if it plausibly leads to our goal."""
        lat, lon = st.raw.get("gps_wp_lat"), st.raw.get("gps_wp_lon")
        if not st.raw.get("gps_plan") or not lat or not lon or togo_m <= 25.0 * NM:
            return None                  # near the destination our own arrival leads, not the game's loops
        done = getattr(self, "_done_wps", None)
        if done is None:
            done = self._done_wps = set()
        key = (round(lat, 3), round(lon, 3))
        if geo.distance_m(st.lat, st.lon, lat, lon) <= 1.5 * NM:
            done.add(key)                # reached: never turn back to it, or the aircraft circles
        if key in done:
            return None
        goal = self.wps[-1]
        near = geo.distance_m(st.lat, st.lon, lat, lon)
        if not NM < near < 80.0 * NM:
            return None
        here = geo.distance_m(st.lat, st.lon, goal.lat, goal.lon)
        return (lat, lon) if geo.distance_m(lat, lon, goal.lat, goal.lon) < here + 3.0 * NM else None

    def _bank_limit(self, st: State) -> float:
        lim = 0.8 * self.ac.max_bank_deg
        if st.alt_agl_ft < 1000.0:
            lim = min(lim, 15.0)
        return lim

    def _nav(self, st: State):
        """Advance waypoints; return (track_cmd, course, xtk_m, dist_to_go_m, dist_wp_m)."""
        n = len(self.wps)
        while True:
            wp = self.wps[self.idx]
            dist = geo.distance_m(st.lat, st.lon, wp.lat, wp.lon)
            if self.leg_from is not None:
                course = geo.bearing_deg(self.leg_from[0], self.leg_from[1], wp.lat, wp.lon)
                al, xtk = geo.along_cross(self.leg_from[0], self.leg_from[1], course, st.lat, st.lon)
                leg_len = geo.distance_m(self.leg_from[0], self.leg_from[1], wp.lat, wp.lon)
            else:
                course = geo.bearing_deg(st.lat, st.lon, wp.lat, wp.lon)
                xtk, al, leg_len = 0.0, 0.0, 0.0
            last = self.idx == n - 1
            if last:
                lead = 0.0
            else:
                nxt = self.wps[self.idx + 1]
                nc = geo.bearing_deg(wp.lat, wp.lon, nxt.lat, nxt.lon)
                lead = turn_lead_m(geo.wrap180(nc - course), st.ias_kt, 18.0)
            reached = dist <= max(lead, 250.0) or (
                not last and self.leg_from is not None and leg_len > 600.0 and al > leg_len)
            if last:
                reached = False
            if reached and not last:
                self.leg_from = (wp.lat, wp.lon)
                self.idx += 1
                continue
            break
        rest = 0.0
        for i in range(self.idx, n - 1):
            a, b = self.wps[i], self.wps[i + 1]
            rest += geo.distance_m(a.lat, a.lon, b.lat, b.lon)
        togo = dist + rest
        if self.leg_from is None:
            tcmd = course
        else:
            tcmd = intercept_track(course, xtk, st.gs_kt, lookahead_s=20.0, max_angle=40.0)
            # when far off the line, aim straight at the waypoint instead of away from it
            if abs(xtk) > 4.0 * NM:
                tcmd = geo.bearing_deg(st.lat, st.lon, wp.lat, wp.lon)
        return tcmd, course, xtk, togo, dist

    # ------------------------------------------------------------------ vertical profile
    def _tod_m(self, st: State) -> float:
        loss = max(st.alt_msl_ft - self.end_alt, 0.0)
        gs = max(st.gs_kt, st.ias_kt, 60.0)
        vs_plan = max(300.0, min(5.3 * gs, 0.85 * max_descent_for(self.ac)))
        slow = max(0.0, self.ac.v_cruise - arrival_speed(self.ac))
        return loss / vs_plan * 60.0 * gs * geo.KT_TO_MS + (2.0 + 0.05 * slow) * NM

    def _speed_target(self, st: State, togo_m: float) -> float:
        ac = self.ac
        if self.phase == "climb":
            return ac.v_climb
        if self.phase == "cruise":
            return ac.v_cruise
        arr = arrival_speed(ac)
        top = min(ac.v_cruise, ac.v_flap_extend + 60.0 if ac.v_cruise > ac.v_flap_extend else ac.v_cruise)
        d_nm = togo_m / NM
        ramp = 2.0 + 0.06 * max(top - arr, 0.0)
        return clamp(arr + (top - arr) * clamp((d_nm - 3.0) / ramp, 0.0, 1.0),
                     min(arr, top), max(arr, top))

    def _vs_cmd(self, st: State, togo_m: float, speed_tgt: float) -> float:
        """Vertical speed demand for the altitude-managed phases (cruise, descent)."""
        alt = self._alt(st)
        if self.phase == "descent":
            target = self.end_alt
            gs_ms = max(st.gs_kt, 50.0) * geo.KT_TO_MS
            t_left = max(togo_m - self.capture_m, 500.0) / gs_ms
            need = -(alt - target) / t_left * 60.0 if alt > target else 0.0
            cap = max_descent_for(self.ac)
            vs = clamp(need, -cap, 0.0)
            vs = min(vs, -250.0) if alt - target > 250.0 else vs
            capture = 3.0 * (target - alt)
            vs = min(max(vs, capture), climb_vs_for(self.ac))
            over = st.ias_kt - (speed_tgt + 8.0)
            if over > 0.0:
                vs *= 1.0 - clamp(over / 15.0, 0.0, 1.0)
            return vs
        target = self.cruise_alt
        vmax = climb_vs_for(self.ac)
        return clamp(3.0 * (target - alt), -0.8 * max_descent_for(self.ac), vmax)

    # ------------------------------------------------------------------ configuration
    def _config(self, st: State, c: Controls, dt: float) -> None:
        ac = self.ac
        lean_from = ac.extra.get("lean_above_ft")          # piston: thin air needs less fuel for full power
        if lean_from:
            c.mixture = clamp(1.0 - (st.alt_msl_ft - float(lean_from)) / 25000.0, 0.7, 1.0)
        if ac.retractable_gear and st.gear_down and st.alt_agl_ft > 150.0 and st.vs_fpm > 100.0:
            c.gear = False
        if st.flaps > 0.01:
            if st.ias_kt >= max(1.3 * ac.v_stall_clean, ac.vr + 10.0) and st.alt_agl_ft > 300.0:
                if self._flaps_cmd is None:
                    self._flaps_cmd = st.flaps
                self._flaps_cmd = slew(self._flaps_cmd, 0.0, 0.05, dt)
                c.flaps = self._flaps_cmd

    def set_cruise_alt(self, alt_ft: float) -> None:
        """A newly assigned altitude. The terrain floor still applies on top of it."""
        self.cruise_alt = float(alt_ft)
        if self._planned is not None:
            self._planned = (self.cruise_alt, self._planned[1])
        self._levelled = False
        if self.phase == "cruise":
            self.status["alt_err_ft"] = 0.0

    # ------------------------------------------------------------------ main
    def step(self, st: State, dt: float) -> Controls:
        c = Controls()
        if self.done or not self.wps:
            self.done = True
            return c
        if self._first:
            self._first = False
            self.thr.reset()
            self.status["mode"] = self.mode
        tcmd, course, xtk, togo, dwp = self._nav(st)
        game = self._game_waypoint(st, togo)
        if game is not None:                       # follow the game's own route (the blue markers)
            tcmd = geo.bearing_deg(st.lat, st.lon, game[0], game[1])
        self.status["route"] = "game" if game is not None else "direct"
        # terrain floor (not in the last miles, where the approach takes over)
        if self._planned is None:
            self._planned = (self.cruise_alt, self.end_alt)
        floor = self.floor_ft if togo > 4.0 * NM else 0.0
        self.cruise_alt, self.end_alt = max(self._planned[0], floor), max(self._planned[1], floor)
        # wind correction angle (used by the AP heading bug)
        if st.gs_kt > 30.0:
            raw = geo.wrap180(st.heading_true - st.track_true)
            self._wca += (1.0 - math.exp(-dt / 6.0)) * (raw - self._wca)
        # ---- phase logic
        alt = self._alt(st)
        if self.phase != "descent":
            if alt > self.end_alt + 300.0 and togo <= self._tod_m(st):
                self.phase = "descent"
            elif self.phase == "climb" and alt >= self.cruise_alt - 60.0:
                self.phase = "cruise"
        spd = self._speed_target(st, togo)
        # ---- final fix reached?
        last = self.idx == len(self.wps) - 1
        if last and dwp <= self.capture_m:
            self.done = True
        s = self.status
        s.update(phase=self.phase, mode=self.mode, leg=self.idx, xtk_m=xtk,
                 dist_to_go_nm=togo / NM, tod_nm=self._tod_m(st) / NM, alt_err_ft=
                 (self.end_alt if self.phase == "descent" else self.cruise_alt) - alt,
                 speed_tgt=spd, done=self.done, ap_fail=self.ap_fail_reason)
        if self.mode == "hand" and self._ap_retry_at is not None and st.t >= self._ap_retry_at \
                and st.alt_agl_ft > 1000.0 and abs(st.bank_deg) < 10.0 and not self._recover:
            self._ap_retry()
        if self.mode == "ap":
            c = self._step_ap(st, dt, tcmd, xtk, togo, spd)
            if self.mode == "hand":              # AP failed during this step: fly it right now
                c = self._step_hand(st, dt, tcmd, togo, spd, c)
        else:
            c = self._step_hand(st, dt, tcmd, togo, spd, Controls())
        self._config(st, c, dt)
        if self._retrim and self.mode == "hand":
            c.trim, self._retrim = 0.0, False
        return c

    # ------------------------------------------------------------------ hand flying
    def _unusual(self, st: State) -> bool:
        """Upset: recover first, navigate afterwards. Ends only once clearly calm again."""
        if self._recover:
            self._recover = not (abs(st.bank_deg) < 10.0 and -5.0 < st.pitch_deg < 12.0 and st.vs_fpm > -1000.0
                                 and st.ias_kt > ias_floor(self.ac, st.flaps) + 3.0)
        else:
            self._recover = (abs(st.bank_deg) > 35.0 or not -12.0 <= st.pitch_deg <= 18.0
                             or st.vs_fpm < -1800.0 or st.ias_kt < ias_floor(self.ac, st.flaps) - 3.0)
        return self._recover

    def _recovery(self, st: State, dt: float, c: Controls) -> Controls:
        """Wings level, gentle pitch; idle only when diving fast, otherwise climb power."""
        floor = ias_floor(self.ac, st.flaps)
        slow = st.ias_kt < floor + 3.0
        pc = -2.0 if slow else 3.0
        self._pitch_cmd = slew(self._pitch_cmd or st.pitch_deg, pc, 5.0, dt)
        c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
        c.aileron = self.att.aileron(0.0, st, dt)
        c.throttle = 0.0 if st.ias_kt > 1.15 * self.ac.v_cruise else self.ac.climb_throttle
        self._hand_sub = None            # fresh vertical controller afterwards
        self._vs_cmd_smooth = None
        self.status["bank_cmd"] = 0.0
        return c

    def _step_hand(self, st: State, dt: float, tcmd: float, togo: float, spd: float,
                   c: Controls) -> Controls:
        ac = self.ac
        if self._unusual(st):
            return self._recovery(st, dt, c)
        alt = self._alt(st)
        floor = ias_floor(ac, st.flaps)
        climbing = self.phase == "climb"
        alt_err = self.cruise_alt - alt
        capture = max(100.0, abs(st.vs_fpm) / 4.5)
        if climbing and alt_err > capture:
            sub = "spd_pitch"
        else:
            sub = "vs_pitch"
        if sub != self._hand_sub:
            if sub == "spd_pitch":
                self.spd_pitch.reset(st)
            else:
                self.vs_pitch.reset(st)
            self.thr.reset()
            self._hand_sub = sub
        # ---- pitch / throttle
        if sub == "spd_pitch":
            thr = ac.climb_throttle
            self.thr.out = thr
            pc = self.spd_pitch.update(spd, st, dt, 1.0, 14.0)
        else:
            vs_cmd = self._vs_cmd(st, togo, spd)
            if self._vs_cmd_smooth is None:
                self._vs_cmd_smooth = st.vs_fpm
            self._vs_cmd_smooth = slew(self._vs_cmd_smooth, vs_cmd, 700.0, dt)
            vs_use = self._vs_cmd_smooth
            if st.ias_kt < floor + 3.0:
                vs_use = min(vs_use, 0.0)
            pmax = 12.0 if not climbing else 14.0
            pc = self.vs_pitch.update(vs_use, st, dt, -7.0, pmax)
            ff = ac.climb_throttle if climbing else \
                (0.35 * ac.cruise_throttle if self.phase == "descent" else ac.cruise_throttle)
            tmin = 0.0
            thr = self.thr.update(spd, st, dt, ff=ff, tmin=tmin, tmax=ac.climb_throttle)
            target = self.end_alt if self.phase == "descent" else self.cruise_alt
            # climbing needs power, whatever the speed hold thinks
            if (vs_use > 150.0 or target - alt > 200.0) and st.ias_kt < spd + 20.0:
                thr = self.thr.out = ac.climb_throttle
            self.status["vs_cmd"] = vs_use
        if st.ias_kt < floor:
            pc = min(pc, st.pitch_deg - 1.5)
            thr = max(thr, 0.9)
        self._pitch_cmd = slew(self._pitch_cmd or st.pitch_deg, pc, 4.0, dt)
        c.elevator = self.att.elevator(self._pitch_cmd, st, dt)
        c.throttle = thr
        # ---- lateral
        terr = geo.wrap180(tcmd - track_for_state(st))
        bank = bank_for_track(terr, st.ias_kt, min(20.0, self._bank_limit(st)))
        c.aileron = self.att.aileron(bank, st, dt)
        if self.att.trim is not None:
            c.trim = self.att.trim
        self.status["bank_cmd"] = bank
        return c

    # ------------------------------------------------------------------ autopilot flying
    def _ap_fail(self, st: State, reason: str) -> None:
        self.ap_fail_reason = reason
        self.mode = "hand"
        self.status.update(mode="hand", ap_fail=reason)
        ap_off(self.sim, st)
        self._hand_sub = None
        self._retrim = True              # the autopilot may leave the trim fully deflected
        self._ap_fails += 1
        self._ap_retry_at = st.t + 45.0 if self._ap_fails <= 3 else None
        self._vs_cmd_smooth = st.vs_fpm
        self._pitch_cmd = st.pitch_deg

    def _ap_retry(self) -> None:
        """Give the autopilot another chance after a failure."""
        self.mode, self.ap_fail_reason, self._ap_retry_at = "ap", None, None
        self.status.update(mode="ap", ap_fail=None)
        self._ap_attempts = {k: 0 for k in self._ap_attempts}
        self._bad = {k: 0.0 for k in self._bad}
        self._ap_settled_at = self._ap_vs_sent = self._ap_alt_sent = self._ap_hdg_sent = None

    def _ap_event(self, key: str, name: str, st: State) -> bool:
        """Send an engagement event with retry accounting. False -> out of attempts."""
        if st.t - self._ap_last_try[key] < 1.5:
            return True
        if self._ap_attempts[key] >= 3:
            return False
        self._ap_attempts[key] += 1
        self._ap_last_try[key] = st.t
        try:
            self.sim.event(name)
        except Exception:  # noqa: BLE001
            pass
        return True

    def _step_ap(self, st: State, dt: float, tcmd: float, xtk: float, togo: float,
                 spd: float) -> Controls:
        ac = self.ac
        c = Controls()
        alt = self._alt(st)
        # ---- decide vertical sub-mode and command
        if self.phase in ("climb", "cruise"):
            alt_err = self.cruise_alt - alt
            # ALT hold keeps the altitude of the moment it is engaged, so fly in VS until close
            self._levelled = abs(alt_err) < (200.0 if self._levelled else 60.0)
            if st.ap_alt and abs(alt_err) < 200.0:
                self._levelled = True                  # the autopilot captured it itself
            if self._levelled:
                want, alt_set, vs_cmd = "alt", self.cruise_alt, 0.0
            elif self.phase == "climb" and alt_err > 500.0:
                # hold a climb speed: faster than that means the aircraft can climb steeper
                base = self._climb_vs if self._climb_vs is not None else climb_vs_for(ac)
                base = clamp(base + clamp(st.ias_kt - (ac.v_climb + 4.0), -10.0, 30.0) * 3.0 * dt,
                             climb_vs_for(ac), max(1.8 * climb_vs_for(ac), 900.0))     # only ever steeper than usual
                self._climb_vs = base
                deficit = max(0.0, ac.v_climb - 3.0 - st.ias_kt)
                vs_cmd = max(200.0, base - 80.0 * deficit)
                want, alt_set = "vs", self.cruise_alt
            else:                                      # close to the altitude: ease onto it
                vs_cmd = clamp(2.0 * alt_err, -500.0, 500.0)
                vs_cmd = math.copysign(max(abs(vs_cmd), 100.0), alt_err)
                want, alt_set = "vs", self.cruise_alt
        else:
            alt_err = alt - self.end_alt
            capture = max(100.0, abs(st.vs_fpm) / 4.5)
            if alt_err > capture and alt > self.end_alt:
                vs_cmd = self._vs_cmd(st, togo, spd)
                vs_cmd = min(vs_cmd, -200.0)
                want, alt_set = "vs", self.end_alt
            else:
                want, alt_set, vs_cmd = "alt", self.end_alt, 0.0
        if st.ias_kt < ias_floor(ac, st.flaps) + 3.0 and want == "vs" and vs_cmd > 0:
            vs_cmd = 0.0
        hdg_cmd = geo.wrap360(tcmd + self._wca)
        s = self.status
        s.update(hdg_cmd=hdg_cmd, vs_cmd=vs_cmd, ap_vmode=want)
        # ---- throttle (own speed hold: many autopilots have no autothrottle)
        if self.phase == "climb":
            if want == "alt":
                thr = self.thr.update(ac.v_cruise, st, dt, ff=ac.cruise_throttle,
                                      tmax=ac.climb_throttle)
            else:
                thr = ac.climb_throttle
                self.thr.reset()
        elif self.phase == "cruise":
            thr = self.thr.update(spd, st, dt, ff=ac.cruise_throttle, tmax=ac.climb_throttle)
        else:
            thr = self.thr.update(spd, st, dt, ff=0.35 * ac.cruise_throttle, tmin=0.0,
                                  tmax=ac.climb_throttle)
        if st.ias_kt < ias_floor(ac, st.flaps):
            thr = max(thr, 0.9)
        c.throttle = thr
        # ---- engagement sequencing (master -> lateral -> vertical)
        sim = self.sim
        if self._ap_hdg_sent is None or (abs(geo.wrap180(hdg_cmd - self._ap_hdg_sent)) >= 1.0
                                         and st.t - self._ap_hdg_t >= 1.0):
            sim.set_ap_targets(heading=hdg_cmd)
            self._ap_hdg_sent, self._ap_hdg_t = hdg_cmd, st.t
        if want == "vs" and (self._ap_vs_sent is None or abs(vs_cmd - self._ap_vs_sent) >= 50.0):
            sim.set_ap_targets(vs_fpm=round(vs_cmd / 50.0) * 50.0)
            self._ap_vs_sent, self._ap_vs_t = vs_cmd, st.t
        if self._ap_alt_sent != alt_set:
            # the autopilot works with the altimeter: convert a true (terrain) altitude while descending
            off = st.alt_ind_ft - st.alt_msl_ft if self.phase == "descent" and st.alt_ind_ft else 0.0
            sim.set_ap_targets(altitude_ft=alt_set + 100.0 * round(off / 100.0))
            self._ap_alt_sent = alt_set
        ok = True
        if not st.ap_master:
            if self._ap_settled_at is not None:
                self._ap_settled_at = None
                self._ap_attempts["master"] = max(self._ap_attempts["master"], 1)
            ok = self._ap_event("master", "AP_MASTER", st)
            if not ok:
                self._ap_fail(st, "autopilot master will not engage")
                return c
            return c                                  # let the master settle first
        self._ap_attempts["master"] = 0
        if not st.ap_hdg:
            ok = self._ap_event("hdg", "AP_HDG_HOLD_ON", st)
            if not ok:
                self._ap_fail(st, "heading mode will not engage")
                return c
        else:
            self._ap_attempts["hdg"] = 0
        vmode_on = st.ap_vs if want == "vs" else st.ap_alt
        if not vmode_on:
            name = "AP_VS_ON" if want == "vs" else "AP_ALT_HOLD_ON"
            ok = self._ap_event("vmode", name, st)
            if not ok:
                self._ap_fail(st, "vertical mode will not engage")
                return c
            self._ap_settled_at = None
            self._ap_vs_sent = None
        else:
            self._ap_attempts["vmode"] = 0
            if want == "vs" and self._ap_vs_sent is not None and st.t - self._ap_vs_t >= 3.0 \
                    and abs(st.ap_vs_target_fpm - vs_cmd) > 120.0:
                self._ap_vs_sent = None                # the autopilot shows another target than ours
            self._ap_vmode = want
            if st.ap_hdg and self._ap_settled_at is None:
                self._ap_settled_at = st.t
        if want == "alt" and self._ap_vs_sent is not None:
            self._ap_vs_sent = None
        # ---- hard limits, independent of what the autopilot claims to be doing
        err = alt_set - alt
        away = abs(err) > 300.0 and st.vs_fpm * math.copysign(1.0, err) < -250.0
        self._away_t = self._away_t + dt / max(st.sim_rate, 1.0) if away else 0.0
        if self._away_t > 6.0:
            self._away_t = 0.0
            self._ap_fail(st, "autopilot flies away from the altitude")
            return c
        if st.ias_kt < ias_floor(ac, st.flaps) + 4.0:
            self._ap_fail(st, "airspeed too low with the autopilot")
            c.throttle = 1.0
            return c
        # ---- monitor performance once settled (in wall seconds: at 16x, 30 sim seconds are 2 real ones)
        speed = max(st.sim_rate, 1.0)
        if self._ap_settled_at is not None and st.t - self._ap_settled_at > 8.0 * speed:
            reason = self._ap_monitor(st, dt / speed, xtk, want, vs_cmd, alt_set)
            if reason:
                self._ap_fail(st, reason)
        s["ap_settled"] = self._ap_settled_at is not None
        return c

    def _ap_monitor(self, st: State, dt: float, xtk: float, want: str, vs_cmd: float,
                    alt_set: float) -> Optional[str]:
        b = self._bad
        b["xtk"] = b["xtk"] + dt if abs(xtk) > 2.0 * NM and self.leg_from is not None else 0.0
        if want == "alt":
            b["alt"] = b["alt"] + dt if abs(self._alt(st) - alt_set) > 300.0 and \
                abs(st.vs_fpm) < 150.0 else 0.0
            b["vs"] = 0.0
        else:
            b["alt"] = 0.0
            wrong = abs(st.vs_fpm - vs_cmd) > 700.0 and st.ias_kt > ias_floor(self.ac) + 5.0
            b["vs"] = b["vs"] + dt if wrong else 0.0
        if b["xtk"] > 40.0:
            return "autopilot not holding the route"
        if b["alt"] > 25.0:
            return "autopilot not holding altitude"
        if b["vs"] > 30.0:
            return "autopilot not following vertical speed"
        return None
