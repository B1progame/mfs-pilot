"""Pilot: the orchestrator that flies a whole flight, any aircraft, with the Phase state machine.

PREFLIGHT -> ENGINE_START -> TAXI_OUT (ATC, taxi route, hold, line-up) -> TAKEOFF -> CLIMB/CRUISE/
DESCENT (``ctrl.enroute``: uses the aircraft autopilot when available, else hand flies) -> APPROACH
(``ctrl.approach``, go-around loop) -> LANDING (``ctrl.landing`` incl. rollout) -> TAXI_IN ->
SHUTDOWN -> DONE.

Only the active controller writes controls each tick. On top of it the independent ``SafetyMonitor``
may override minimal commands. Everything that talks to MSFS goes through the ``Sim`` protocol, so the
same code runs on ``FakeSim`` (offline) and ``MsfsSim``.

UNVERIFIED live (no MSFS here): start sequences of every non-profiled aircraft, the user-takeover
detection (needs YOKE SimVars), ATC menu interaction, hold-short crossing handling (we do not stop
at hold-short nodes that are not the departure runway's: no crossing clearance logic yet).
"""
from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

from . import divert as dv
from . import geo
from .atc.policy import AtcGoal, ParsedClearance, choose_option, parse_clearance
from .ctrl.approach import Approach, GoAround, default_final_fix_nm, glide_alt_ft, plan_arrival
from .ctrl.common import (NM, AttitudeHold, ap_off, RunwayFrame, SpeedPitch, bank_for_track, intercept_track,
                          track_for_state)
from .ctrl.enroute import Enroute, max_descent_for
from .ctrl.landing import Landing
from .ctrl.takeoff import Takeoff
from .ctrl.taxi import TaxiController
from .progress import FlightProgress
from .ui.arrows import GameRouteGuide
from .ui.ocr import normalize
from .logbook import Logbook
from .mind import Mind
from .nav.taxi_graph import fillet_latlon, norm_name
from .airdata import AirspeedCheck
from .profile import _AUTO_SHUTDOWN, _AUTO_START
from .safety import SafetyMonitor
from .terrain import TerrainWatch
from .types import Aircraft, Controls, Phase, Plan, Runway, State, Waypoint

log = logging.getLogger("mfs_pilot.pilot")

GROUND_PHASES = (Phase.PREFLIGHT, Phase.ENGINE_START, Phase.TAXI_OUT, Phase.TAKEOFF, Phase.TAXI_IN,
                 Phase.SHUTDOWN)
AIR_PHASES = (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT, Phase.APPROACH, Phase.LANDING)


# ======================================================================================== rate
@dataclass
class RatePolicy:
    """Sim-rate management. ``max_rate`` only in straight, level cruise with the autopilot engaged.
    On the autopilot, climb/cruise/descent never drop below ``cruise_min_rate`` for small things
    (turns, bumps, sink, low ground, TOD). Always 1x on the ground, in approach, hand flying, in an
    unusual attitude or with any other real danger (see ``danger``)."""
    max_rate: float = 4.0
    cruise_min_rate: float = 1.0         # autopilot cruise: small bumps and turns do not go below this
    low_agl_ft: float = 3000.0
    cruise_low_agl_ft: float = 700.0     # level on the autopilot in cruise: high ground below is fine
    tod_margin_s: float = 150.0          # wall-equivalent seconds of real time we want before TOD
    tod_lead_s: Optional[float] = None   # own margin for the top of descent (else tod_margin_s)
    turn_lookahead_s: float = 120.0
    turn_deg: float = 8.0
    max_turn_rate_dps: float = 1.0
    min_dwell_s: float = 10.0            # between increases
    safe_agl_ft: float = 500.0           # safely airborne
    mode: str = "auto"                   # "auto": the pilot picks the rate; "manual": the user's rate
    user_rate: float = 1.0               # manual mode: wanted rate (0.25 .. 16)
    final_lead_nm: float = 8.0           # the approach starts about this far from the runway
    _last_change: float = field(default=-1e9, repr=False)
    _current: float = field(default=1.0, repr=False)
    reason: str = field(default="", repr=False)     # why target() picked less than the maximum
    RATES = (1.0, 2.0, 4.0, 8.0, 16.0)
    ALL_RATES = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0)

    @classmethod
    def snap(cls, r: float) -> float:
        return min(cls.ALL_RATES, key=lambda x: abs(x - r))

    @classmethod
    def floor(cls, cap: float) -> float:
        """Largest allowed rate that does not exceed ``cap`` (never below 0.25)."""
        ok = [r for r in cls.ALL_RATES if r <= cap + 1e-9]
        return ok[-1] if ok else cls.ALL_RATES[0]

    def danger(self, st: State, phase: Phase, *, ap_engaged: bool, terrain_close: bool = False) -> str:
        """A real danger in climb/cruise/descent: 1x in every rate mode. "" = none."""
        if phase not in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT) or st.on_ground:
            return ""
        if not ap_engaged:
            return "hand-flown"
        if abs(st.bank_deg) > 35.0 or not -12.0 <= st.pitch_deg <= 18.0 or st.vs_fpm < -2500.0:
            return "unusual attitude"
        if st.alt_agl_ft < self.safe_agl_ft or (terrain_close and st.alt_agl_ft < 1000.0):
            return "terrain close"
        return ""

    def safety_cap(self, st: State, phase: Phase, *, ap_engaged: bool, hand_fly: bool,
                   turn_pending: bool = False, time_to_tod_s: Optional[float] = None,
                   time_to_final_s: Optional[float] = None, atc_pending: bool = False,
                   recent_go_around: bool = False, engine_out: bool = False, taxi_fast: bool = False, diverting: bool = False,
                   terrain_close: bool = False) -> tuple:
        """Highest rate that is safe right now: (cap, reason). Applies to the user's rate in manual
        mode (and bounds the automatic one). Lead times scale with the rate: ``time_to_*`` are sim
        seconds and the margin is wall-clock seconds, so a faster rate needs a longer lead."""
        cap, why = 16.0, ""
        danger = ""

        def lim(c: float, reason: str) -> None:
            nonlocal cap, why
            if c < cap:
                cap, why = c, reason
        if engine_out:
            lim(1.0, "engine failure")
        if diverting:
            lim(1.0, "emergency landing")
        if recent_go_around:
            lim(1.0, "go-around")
        if atc_pending:
            lim(1.0, "waiting for ATC")
        if taxi_fast and phase in (Phase.TAXI_OUT, Phase.TAXI_IN):
            lim(4.0, "taxiing")                    # straight taxi only; turns and stops are 1x
        elif phase in GROUND_PHASES or phase in (Phase.ROLLOUT, Phase.DONE, Phase.ABORT) or st.on_ground:
            lim(1.0, "ground operations")
        elif phase in (Phase.APPROACH, Phase.LANDING):
            lim(1.0, "approach and landing")
        else:
            danger = self.danger(st, phase, ap_engaged=ap_engaged, terrain_close=terrain_close)
            if danger:
                lim(1.0, danger)
            if st.alt_agl_ft < self._low_agl(st, phase, ap_engaged, terrain_close):
                lim(1.0, "low altitude")
            if danger:
                pass
            elif phase == Phase.CLIMB:
                lim(max(4.0, self.cruise_min_rate), "climb")
            elif phase == Phase.DESCENT:
                lim(max(4.0, self.cruise_min_rate), "descent")
            # the autopilot's small course corrections (bank up to 15 deg) are not a reason to slow down
            bank_lim, yaw_lim = (15.0, 3.0) if ap_engaged else (5.0, self.max_turn_rate_dps)
            if abs(st.bank_deg) >= bank_lim or abs(st.r_rate) >= yaw_lim or turn_pending:
                lim(1.0, "turning")
            # wind makes the plane wobble; the autopilot copes, so only rough air slows the sim down
            p_lim, q_lim = (30.0, 20.0) if ap_engaged else (12.0, 8.0)
            if abs(st.p_rate) > p_lim or abs(st.q_rate) > q_lim:
                lim(1.0, "turbulence")
            if abs(st.vs_fpm) >= 1000.0 and phase == Phase.CRUISE:
                lim(1.0, "large vertical speed")
            if (phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT) and ap_engaged and cap < self.cruise_min_rate and not danger
                    and why in ("turning", "turbulence", "large vertical speed", "low altitude",
                                "waiting for ATC")):
                cap, why = self.cruise_min_rate, why
            for t, label in ((time_to_tod_s, "top of descent"), (time_to_final_s, "the final approach")):
                if t is None:
                    continue
                margin = self._tod_s() if label == "top of descent" else self.tod_margin_s
                ok = [r for r in self.ALL_RATES if r >= 1.0 and t >= margin * r]
                best = ok[-1] if ok else 1.0
                if label == "top of descent" and ap_engaged:      # the descent itself runs fast as well
                    best = max(best, self.cruise_min_rate)
                lim(best, f"{label} in {max(t, 0.0) / 60.0:.1f} min")
        return cap, why

    def _low_agl(self, st: State, phase: Phase, ap_engaged: bool, terrain_close: bool = False) -> float:
        """Below this height the rate is 1x. Cruising on the autopilot (not sinking, no higher ground
        ahead) needs much less than climbing out, approaching or flying by hand."""
        if phase == Phase.CRUISE and ap_engaged and st.vs_fpm > -500.0 and not terrain_close:
            return min(self.low_agl_ft, self.cruise_low_agl_ft)
        return self.low_agl_ft

    def _tod_s(self) -> float:
        return self.tod_margin_s if self.tod_lead_s is None else self.tod_lead_s

    def lead_warning(self, rate: float, time_to_tod_s: Optional[float],
                     time_to_final_s: Optional[float]) -> str:
        """Non-empty when the current ``rate`` will have to be lowered soon (within twice the margin)."""
        if rate <= 1.0:
            return ""
        for t, label in ((time_to_tod_s, "top of descent"), (time_to_final_s, "the final approach")):
            if t is not None and t < 2.0 * self.tod_margin_s * rate and t >= 0:
                return f"{label} in about {t / 60.0:.1f} min of flight, the rate will be lowered to 1x"
        return ""

    def target(self, st: State, phase: Phase, *, ap_engaged: bool, hand_fly: bool,
               turn_pending: bool = False, time_to_tod_s: Optional[float] = None,
               urgent: bool = False, terrain_close: bool = False) -> float:
        want = 1.0
        low = self._low_agl(st, phase, ap_engaged, terrain_close)
        bank_lim, yaw_lim = (15.0, 3.0) if ap_engaged else (5.0, self.max_turn_rate_dps)
        sinking = phase in (Phase.CLIMB, Phase.DESCENT) and ap_engaged     # climbing and sinking: up to 4x
        ok = ((phase == Phase.CRUISE or sinking) and not urgent and not st.on_ground
              and st.alt_agl_ft >= low and abs(st.bank_deg) < bank_lim
              and abs(st.vs_fpm) < (1800.0 if sinking else 1000.0) and not turn_pending
              and abs(st.r_rate) < yaw_lim)
        self.reason = "" if ok and ap_engaged else (
            "hand-flown" if not ap_engaged else "low altitude" if st.alt_agl_ft < low
            else "turning" if turn_pending or abs(st.bank_deg) >= bank_lim or abs(st.r_rate) >= yaw_lim
            else "large vertical speed")
        if ok and ap_engaged:
            cap = min(self.max_rate, 4.0) if sinking else self.max_rate
        elif phase == Phase.CRUISE and ap_engaged and not urgent and st.alt_agl_ft >= self.safe_agl_ft:
            cap = self.cruise_min_rate
        else:
            cap = 1.0
        for r in self.RATES:
            if r > cap:
                break
            if time_to_tod_s is not None and time_to_tod_s < self._tod_s() * r:
                self.reason = self.reason or "top of descent"
                break
            want = r
        # never below the minimum on the autopilot until the approach (the safety cap handles that part)
        if (ap_engaged and not urgent and not st.on_ground and st.alt_agl_ft >= self.safe_agl_ft
                and phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT)):
            want = max(want, min(self.cruise_min_rate, self.max_rate))
        if want > self._current:       # increase: only after dwell
            if st.t - self._last_change < self.min_dwell_s:
                return self._current
        if want != self._current:
            self._last_change = st.t
            self._current = want
        return want

    def force_one(self, t: float) -> None:
        self._current = 1.0
        self._last_change = t


# ======================================================================================== ATC
class AtcAgent:
    """Interface. ``request(goal, pilot)`` asks ATC for something and returns the heard clearance
    text (or None when unknown). Goals: clearance, taxi, lineup, takeoff, approach, landing,
    vacated, parking."""

    def request(self, goal: str, pilot: "Pilot") -> Optional[str]:   # pragma: no cover - interface
        return None

    def ask_divert(self, icao: str, emergency: bool, note: Callable[[list], None]) -> tuple:
        """May we land at ``icao``? -> (status, heard text); status: approved, refused, not_listed,
        no_option, no_answer. ``note(options)`` receives every menu that was seen."""
        return "no_answer", None


class NullAtc(AtcAgent):
    pass


class MenuAtc(AtcAgent):
    """Drives the MSFS ATC menu with ``atc.menu.AtcMenu`` + the keyword policy.
    ``text_reader()`` (optional) returns the last spoken clearance text (e.g. OCR of the subtitle)."""

    GOALS = {
        "clearance": [AtcGoal.REQUEST_IFR_CLEARANCE, AtcGoal.REQUEST_VFR_CLEARANCE, AtcGoal.ACK_ATIS],
        "taxi": [AtcGoal.REQUEST_TAXI, AtcGoal.ACK_TAXI],
        "lineup": [AtcGoal.REQUEST_LINEUP, AtcGoal.REQUEST_TAKEOFF],
        "takeoff": [AtcGoal.REQUEST_TAKEOFF, AtcGoal.ACK_TAKEOFF],
        "approach": [AtcGoal.REQUEST_APPROACH, AtcGoal.REQUEST_FLIGHT_FOLLOWING],
        "landing": [AtcGoal.REQUEST_LANDING, AtcGoal.REQUEST_ILS],
        "vacated": [AtcGoal.EXIT_RUNWAY],
        "parking": [AtcGoal.TAXI_TO_PARKING],
    }

    def __init__(self, menu, text_reader: Optional[Callable[[], str]] = None, max_acks: int = 3):
        self.menu, self.text_reader, self.max_acks = menu, text_reader, max_acks

    def request(self, goal: str, pilot: "Pilot") -> Optional[str]:
        goals = self.GOALS.get(goal, [])
        self.menu.open()
        opts = self.menu.wait_for_menu()
        chosen = False
        for g in goals:
            idx = choose_option(opts, g, fallback=False)
            if idx is not None:
                self.menu.choose(idx)
                chosen = True
                break
        if not chosen:
            self.menu.close()
            return None
        for _ in range(self.max_acks):      # readback / acknowledge follow-up menus
            nxt = self.menu.wait_for_menu_change(timeout=20.0)   # ATC talks first
            if not nxt:
                break
            idx = choose_option(nxt, AtcGoal.ACK_TAXI if goal == "taxi" else AtcGoal.ACK)
            if idx is None:
                break
            self.menu.choose(idx)
        self.menu.close()
        return self.text_reader() if self.text_reader else None

    def acknowledge(self, note: Callable[[str], None]) -> bool:
        """Answer a radio handoff through the ATC window: acknowledge, then "contact" if offered."""
        from .atc.menu import pick_ack_option
        self.menu.open()
        opts = self.menu.wait_for_menu()
        if not opts:                      # the window may have been open already, so the key closed it
            self.menu.open()
            opts = self.menu.wait_for_menu()
        note(f"ATC window: {[(o.index, o.text) for o in opts]}")
        if not opts:
            return False
        done: set = set()
        try:
            for _ in range(3):
                pick = pick_ack_option(opts, normalize)
                if pick is None or pick.text in done:
                    break
                done.add(pick.text)
                note(f"ATC window: choosing {pick.index}. {pick.text}")
                self.menu.choose(pick.index)
                opts = self.menu.wait_for_menu_change(timeout=8.0)
                if not opts:
                    break
        finally:
            self.menu.close()
        return bool(done)

    def ask_divert(self, icao: str, emergency: bool, note: Callable[[list], None]) -> tuple:
        first =[AtcGoal.NEAREST_AIRPORT, AtcGoal.CHANGE_DESTINATION, AtcGoal.REQUEST_LANDING]
        first = [AtcGoal.DECLARE_EMERGENCY] + first if emergency else first + [AtcGoal.DECLARE_EMERGENCY]
        self.menu.open()
        opts = self.menu.wait_for_menu()
        note(opts)
        try:
            if not opts:
                return "no_answer", None
            for goal in first:
                idx = choose_option(opts, goal, fallback=False)
                if idx is not None:
                    break
            else:
                return "no_option", None
            self.menu.choose(idx)
            asked = goal in (AtcGoal.REQUEST_LANDING, AtcGoal.DECLARE_EMERGENCY)
            listed = False
            for _ in range(4):                       # submenus, then ATC's answer
                nxt = self.menu.wait_for_menu_change(timeout=15.0)
                text = self.text_reader() if self.text_reader else None
                if text:
                    low = normalize(text)
                    if any(w in low for w in ("unable", "negative", "denied", "not available", "nicht moglich",
                                              "abgelehnt", "negativ", "nicht verfugbar")):
                        return "refused", text
                    if any(w in low for w in ("cleared", "approved", "genehmigt", "freigegeben", "landefreigabe")):
                        return "approved", text
                if not nxt:
                    break
                note(nxt)
                ours = next((o.index for o in nxt if icao.lower() in normalize(o.text)), None)
                land = choose_option(nxt, AtcGoal.REQUEST_LANDING, fallback=False)
                ack = choose_option(nxt, AtcGoal.ACK, fallback=False)
                if ours is not None and not listed:
                    self.menu.choose(ours)
                    listed = asked = True
                elif land is not None:
                    self.menu.choose(land)
                    asked = True
                elif ack is not None and asked:      # ATC said something we are to read back
                    self.menu.choose(ack)
                    return "approved", text
                else:
                    return ("no_answer" if asked else "not_listed"), text
            return "no_answer", None
        finally:
            self.menu.close()


# ======================================================================================== sequences
class _Sequence:
    """Runs profile start/shutdown steps with sim-time waits."""

    def __init__(self, sim, steps: list):
        self.sim, self.steps = sim, [dict(s) for s in steps]
        self.i = 0
        self.next_t: Optional[float] = None

    @property
    def finished(self) -> bool:
        return self.i >= len(self.steps)

    def _skip(self, step: dict) -> bool:
        cond = step.get("skip_if")
        rv = getattr(self.sim, "read_var", None)
        if not cond or rv is None:
            return False
        try:
            v = rv(cond["var"], cond.get("unit", "number"))
        except Exception:  # noqa: BLE001
            return False
        if v is None:
            return False
        return ((("gte" in cond) and v >= cond["gte"]) or (("lte" in cond) and v <= cond["lte"])
                or (("eq" in cond) and abs(v - cond["eq"]) < 1e-6))

    def tick(self, t: float) -> None:
        if self.finished:
            return
        if self.next_t is None:
            self.next_t = t
        if t < self.next_t:
            return
        step = self.steps[self.i]
        self.i += 1
        if not self._skip(step):
            try:
                if "event" in step:
                    self.sim.event(step["event"], step.get("value"))
                elif "var" in step:
                    self.sim.set_var(step["var"], step.get("value", 0), step.get("unit", "number"))
                elif "input_event" in step:
                    fn = getattr(self.sim, "input_event", None)
                    if fn:
                        fn(step["input_event"], step.get("value", 1))
            except Exception as e:  # noqa: BLE001
                log.warning("sequence step %s failed: %s", step, e)
        self.next_t = t + float(step.get("wait", 0.0))


class GlideController:
    """Power-off glide to a runway (engine failure): best-glide speed with pitch, track to the
    centreline, flaps/gear late, hand over to ``Landing`` at ``handover_agl_ft``. Deliberately
    simple: the aim is a survivable landing, not a perfect one. UNVERIFIED live."""

    def __init__(self, aircraft: Aircraft, runway: Runway, sim=None, handover_agl_ft: float = 90.0):
        self.ac, self.rw, self.sim = aircraft, runway, sim
        self.frame = RunwayFrame(runway)
        self.att = AttitudeHold(aircraft)
        self.spd = SpeedPitch(aircraft)
        self.handover = handover_agl_ft
        self.v_bg = float(aircraft.extra.get("v_best_glide",
                                             max(1.4 * aircraft.v_stall_clean, aircraft.v_ref + 6.0)))
        self.done = False
        self.status: dict = {"phase": "glide"}
        self._first = True
        self._pitch: Optional[float] = None
        self._orbit = False

    def step(self, st: State, dt: float) -> Controls:
        c = Controls(throttle=0.0)
        if self.done:
            return c
        if self._first:
            self._first = False
            ap_off(self.sim, st)          # the AP would hold altitude and stall an engine-out aircraft
            self.spd.reset(st)
            self._pitch = st.pitch_deg
        al, cr = self.frame.locate(st.lat, st.lon)
        d_thr = -al
        agl = st.alt_agl_ft
        ratio = float(self.ac.extra.get("glide_ratio", 9.0 if self.ac.v_cruise < 160 else 12.0))
        need_ft = max(math.hypot(d_thr, cr), 300.0) / geo.M_PER_FT / ratio
        excess = agl - need_ft
        if not self._orbit and excess > 900.0 and agl > 800.0 and d_thr < 7000.0:
            self._orbit = True
        elif self._orbit and (excess < 300.0 or agl < 700.0):
            self._orbit = False
        if self._orbit:
            tcmd = geo.wrap360(st.heading_true + 40.0)         # circle to dump altitude
        elif d_thr > 1500.0 and abs(cr) > 150.0:
            aim = self.frame.point(-1200.0)
            tcmd = geo.bearing_deg(st.lat, st.lon, aim[0], aim[1])
        else:
            tcmd = intercept_track(self.rw.heading_true, cr, st.gs_kt, lookahead_s=12.0,
                                   max_angle=30.0, min_look_m=300.0)
        bank = bank_for_track(geo.wrap180(tcmd - track_for_state(st)), st.ias_kt,
                              min(20.0, self.ac.max_bank_deg))
        c.aileron = self.att.aileron(bank, st, dt)
        pc = self.spd.update(self.v_bg, st, dt, -10.0, 6.0)
        self._pitch = pc if self._pitch is None else self._pitch + max(-4.0 * dt, min(4.0 * dt, pc - self._pitch))
        c.elevator = self.att.elevator(self._pitch, st, dt)
        if self.att.trim is not None:
            c.trim = self.att.trim
        if self.ac.retractable_gear and agl < 1500.0:
            c.gear = True
        if agl < 500.0 or (self._orbit and agl < 2500.0):
            c.flaps = self.ac.flaps_approach
        if agl <= self.handover:
            self.done = True
        self.status.update(phase="glide", d_thr_m=d_thr, cross_m=cr, agl_ft=agl, v_bg=self.v_bg,
                           excess_ft=excess, orbit=self._orbit)
        return c


# ======================================================================================== summary
@dataclass
class FlightSummary:
    ok: bool = False
    reason: str = ""
    phase: Phase = Phase.PREFLIGHT
    sim_s: float = 0.0
    touchdown: dict = field(default_factory=dict)
    go_arounds: int = 0
    log_path: Optional[str] = None
    alerts: list = field(default_factory=list)
    crashed: bool = False


STOP_STAGES = ("engine_start", "taxi_out", "takeoff", "climb", "cruise")


class PilotError(RuntimeError):
    pass


# ======================================================================================== Pilot
class Pilot:
    def __init__(self, sim, aircraft: Aircraft, plan: Plan, *, taxi_graph=None, arr_graph=None, intercom=None,
                 atc: Optional[AtcAgent] = None, ui=None, rate_policy: Optional[RatePolicy] = None,
                 logger: Optional[Logbook] = None, safety: Optional[SafetyMonitor] = None,
                 dt: float = 0.05, factories: Optional[dict] = None, takeover: str = "off",
                 emergency_runways: Optional[list] = None, divert_hook: Optional[Callable] = None,
                 max_go_arounds: int = 2, hard_go_around_limit: int = 6, atc_async: bool = True,
                 max_sim_s: float = 8 * 3600.0, sleep: Callable[[float], None] = time.sleep,
                 caps: Optional[dict] = None, taxi_in: bool = True, bus=None,
                 realtime: float = 0.0, publish_hz: float = 10.0, write_note: bool = True,
                 notes_dir=None, stop_after: Optional[str] = None, weather_rules: Optional[dict] = None, prompts=None,
                 mind=None, mind_hz: float = 4.0, airports=None):
        self.sim, self.ac, self.plan = sim, aircraft, plan
        self.airports = airports            # divert.AirportSource; made on first use when None
        self.diverting = False              # set for the rest of the flight: sim rate stays 1x
        self.divert_result: Optional[dict] = None
        self._divert_lock = threading.Lock()
        self._divert_req: Optional[tuple] = None
        self._divert_found: Optional[dict] = None
        self._divert_texts: Optional[tuple] = None      # (now, why) shown by the dashboard
        self._divert_thread: Optional[threading.Thread] = None
        self._atc_lock = threading.Lock()
        self.dep_rw: Runway = plan.dep_runway
        self.arr_rw: Runway = plan.arr_runway
        self._taxi_name, self._hold_t = "", 0.0
        self.prompts, self._takeoff_wait = prompts, 0.0
        # the game's own "Hold Short X NM" marker on screen (only with the real screen watcher)
        self.guide = GameRouteGuide(self.graph, sim, log=self._event) if prompts is not None else None
        self._axes: dict = {}
        self._breakaway_t = 0.0
        self.terrain = TerrainWatch() if type(self.sim).__name__ == "MsfsSim" else None
        self._terrain_floor = 0.0
        self._frozen_key, self._frozen_t = None, 0.0
        self._assigned_ft = None
        self.intercom = intercom        # callable: press Enter in the game (welcome / announce)
        self._said = 0
        self.graph = taxi_graph
        self.arr_graph = arr_graph if arr_graph is not None else (
            taxi_graph if plan.origin == plan.destination else None)
        self.atc = atc or NullAtc()
        self.ui = ui
        self.rate = rate_policy or RatePolicy()
        self.log = logger or Logbook(enabled=False)
        self.safety = safety or SafetyMonitor(aircraft)
        self.dt = dt
        self.factories = dict(factories or {})
        self.takeover_mode = takeover
        self.emergency_runways = list(emergency_runways or [])
        self.divert_hook = divert_hook
        self.max_go_arounds = max_go_arounds
        self.hard_go_around_limit = hard_go_around_limit
        self.atc_async = atc_async
        self.max_sim_s = max_sim_s
        self._sleep = sleep
        self.caps = caps
        self.do_taxi_in = taxi_in
        self.bus = bus
        self.write_note = write_note
        if stop_after and stop_after not in STOP_STAGES:
            raise ValueError(f"stop_after must be one of {STOP_STAGES}")
        self.stop_after = stop_after
        self.weather_rules = dict(weather_rules or {})   # wait_for_weather, wait_max_s, poll_s, check, warn_only
        self.weather = None
        self.weather_decision = None
        self._wx_checked = False
        self.stage_complete = False
        self.notes_dir = notes_dir
        self.note_path = None
        self.realtime = realtime            # 0 = as fast as possible; 1 = real time; 10 = 10x faster
        self._pub_period = 1.0 / publish_hz
        self._last_pub = 0.0
        self._cmd_paused = False
        self._setup_sent = False
        # state
        self.phase = Phase.PREFLIGHT
        self.sub = ""
        self.state: Optional[State] = None
        self._prev: Optional[State] = None
        self._last_t: Optional[float] = None
        self._phase_t = 0.0
        self._sim_t0: Optional[float] = None
        self.sim_elapsed = 0.0
        self.ctl = None                    # the single active airborne controller
        self.taxi: Optional[TaxiController] = None
        self._taxi_queue: list = []
        self._taxi_stuck_t = 0.0
        self._taxi_replans = 0
        self.clearance = ParsedClearance()
        self.go_arounds = 0
        self.engine_out = False
        self._eng_off_t = 0.0
        self.touchdown: dict = {}
        self._td_done = False
        self.reason = ""
        self.ok = False
        self.alerts: list = []
        self.hand_fly = False
        self.airdata, self._pitot_on = AirspeedCheck(), False
        self._danger_until, self._danger_why = -1e9, ""
        self._clear_wait, self._clear_skip = 0.0, False
        self.ap_ok = True
        self._seq: Optional[_Sequence] = None
        self._start_attempt = 0
        self._engine_ok_t: Optional[float] = None
        self._last_cmd = Controls()
        self._wp_i = 0
        self._rate_change_t = -1e9
        self._paused_ticks = 0
        self._disc_tries = 0
        self._yoke_t = -1e9
        self._takeover_hits = 0
        self._takeover_quiet_t: Optional[float] = None
        self.yielded = False
        self._atc_done: set = set()
        self._threads: list = []
        self._rate_urgent_until = -1.0
        self._rate_set_t = -1e9
        self._rate_info: dict = {}
        self._sim_paused_by_us = False
        self._pause_reason = ""
        self._eng_alarmed = False
        self._prog: Optional[FlightProgress] = None
        self._stuck_ref: Optional[tuple] = None
        self.mind = mind if mind is not None else Mind()
        self._mind_period = 1.0 / mind_hz if mind_hz > 0 else 0.0
        self._last_mind_pub = 0.0
        self._ga_reason = ""
        self._begun = False
        self._wx_waiting = False
        self._preflight_items: list = []
        self._baro_next, self._baro_fails = -1e18, 0
        if prompts is not None and hasattr(prompts, "fallback"):
            prompts.fallback, prompts.alarm = self._ack_by_atc, self._radio_alarm

    # ================================================================== factories
    def _make(self, name: str, **kw):
        f = self.factories.get(name)
        if f is not None:
            return f(self, **kw)
        ac, sim = self.ac, self.sim
        if name == "taxi":
            return TaxiController(ac)
        if name == "takeoff":
            return Takeoff(ac, self.dep_rw, sim=sim)
        if name == "enroute":
            return Enroute(ac, kw["waypoints"], kw.get("cruise_alt_ft", self.plan.cruise_alt_ft),
                           sim=sim, mode="auto", dest_elev_ft=self.arr_rw.elevation_ft,
                           ap_available=self.ap_ok, end_alt_ft=kw.get("end_alt_ft"))
        if name == "approach":
            return Approach(ac, self.arr_rw, sim=sim, final_fix_nm=kw.get("final_fix_nm"),
                            use_ils=not self.diverting)      # radios are still on the old ILS
        if name == "goaround":
            return GoAround(ac, self.arr_rw, sim=sim)
        if name == "landing":
            return Landing(ac, self.arr_rw, sim=sim, use_ils=not self.diverting)
        if name == "glide":
            return GlideController(ac, self.arr_rw, sim=sim)
        raise KeyError(name)

    # ================================================================== helpers
    def _event(self, name: str, **kw) -> None:
        t = self.state.t if self.state else 0.0
        self.log.event(t, name, phase=self.phase.value, **kw)
        if name != "atc":
            self.mind.on_event(name, **kw)
        if self.bus is not None and name not in ("rate",):
            lvl = "warn" if name in ("safety", "go_around", "engine_failure", "takeover", "timeout",
                                     "taxi_stuck", "retry", "disconnect", "divert") else (
                "error" if name in ("abort", "crash") else "info")
            txt = name.replace("_", " ") + (": " + ", ".join(f"{k}={v}" for k, v in kw.items()
                                                              if k not in ("caps",) and v is not None)
                                            if kw else "")
            self.bus.push_event(lvl, txt[:200])
        log.info("[%s] %s %s", self.phase.value, name, kw)

    def goto(self, phase: Phase, reason: str = "") -> None:
        if phase == self.phase:
            return
        if self._stage_reached(phase):
            return
        t = self.state.t if self.state else 0.0
        self.log.phase(t, self.phase, phase, reason)
        if self.bus is not None:
            self.bus.push_event("info", f"Phase: {phase.value}" + (f" ({reason})" if reason else ""))
        log.info("phase %s -> %s %s", self.phase.value, phase.value, reason)
        self.mind.on_phase(phase, reason)
        self.phase = phase
        self._phase_t = 0.0
        self.sub = ""
        if phase in (Phase.TAKEOFF, Phase.APPROACH, Phase.LANDING, Phase.TAXI_IN):
            self.rate.force_one(t)

    def _stage_reached(self, nxt: Optional[Phase], agl_hit: bool = False) -> bool:
        """--stop-after: True when the requested test stage just finished; the pilot then holds
        (ground: brakes on, idle) or releases the controls (airborne) and the flight ends cleanly."""
        sa = self.stop_after
        if not sa or self.stage_complete or self.phase in (Phase.DONE, Phase.ABORT):
            return False
        hit = agl_hit and sa == "takeoff" or (
            (sa == "engine_start" and self.phase == Phase.ENGINE_START and nxt == Phase.TAXI_OUT) or
            (sa == "taxi_out" and self.phase == Phase.TAXI_OUT and nxt == Phase.TAKEOFF) or
            (sa == "climb" and nxt == Phase.CRUISE) or
            (sa == "cruise" and self.phase == Phase.CRUISE and nxt == Phase.DESCENT))
        if not hit:
            return False
        self.stage_complete = True
        on_ground = bool(self.state and self.state.on_ground)
        try:
            if on_ground:
                self.sim.apply(Controls(throttle=0.0, brake_left=1.0, brake_right=1.0))
        except Exception:  # noqa: BLE001
            pass
        self._event("stage_complete", stage=sa)
        if self.bus is not None:
            self.bus.push_event("info", "Test stage complete, you are in control")
        self.ok, self.reason = True, f"test stage complete: {sa}"
        t = self.state.t if self.state else 0.0
        self.log.phase(t, self.phase, Phase.DONE, self.reason)
        self.phase = Phase.DONE
        self._phase_t = 0.0
        return True

    def _abort(self, reason: str) -> None:
        self.reason = reason
        self._event("abort", reason=reason)
        self.goto(Phase.ABORT, reason)

    def _ack_by_atc(self) -> bool:
        """The game ignored Enter: answer through the ATC window (called by the mission watcher)."""
        from .ui.intercom import write_log
        ack = getattr(self.atc, "acknowledge", None)
        note = getattr(self.prompts, "note", write_log)
        if ack is None or self.yielded or self._cmd_paused or self.diverting:
            note("ATC window not used (no radio, paused or diverting)")
            return False
        if not self._atc_lock.acquire(timeout=20.0):
            note("ATC window busy")
            return False
        try:
            return ack(note)
        finally:
            self._atc_lock.release()

    def _radio_alarm(self, text: Optional[str]) -> None:
        if self.bus is None:
            return
        if text:
            self.bus.raise_alarm("radio_ack", "warn", text, sound=True)
        else:
            self.bus.clear_alarm("radio_ack")

    def _altimeter(self, st: State) -> None:
        """Keep the altimeter on the local pressure (29.92 / 1013 from 18000 ft, like the game's B key).
        ATC and the autopilot both go by what the altimeter shows."""
        if st.paused or st.t < self._baro_next:
            return
        self._baro_next = st.t + 20.0
        slp, cur = st.raw.get("slp"), st.raw.get("baro")
        if slp is None or cur is None or not 850.0 <= slp <= 1085.0:
            return
        want = 1013.25 if st.alt_msl_ft >= 18000.0 else slp
        if abs(cur - want) < 0.7:
            if self._baro_fails and self.bus is not None:
                self.bus.clear_alarm("altimeter")
            self._baro_fails = 0
            return
        if self._baro_fails >= 4:            # neither event moved it: say so, retry now and then
            self._baro_next = st.t + 120.0
            if self.bus is not None:
                self.bus.raise_alarm("altimeter", "warn", "Höhenmesser lässt sich nicht einstellen. "
                                     "Bitte im Spiel die Taste B drücken.", sound=True)
        # first the game's own "set altimeter", if that changed nothing the exact value (millibar * 16)
        if self._baro_fails % 2 == 0:
            self.sim.event("BAROMETRIC")
        else:
            self.sim.event("KOHLSMAN_SET", int(round(want * 16)))
        if self._baro_fails < 4:
            self._baro_next = st.t + 3.0
        self._baro_fails += 1
        self._event("altimeter", was_hpa=round(cur, 1), set_hpa=round(want, 1))

    def _raise_cruise_for_high_field(self) -> None:
        """No terrain data: at a mountain destination stay at least 4000 ft above it until the arrival."""
        safe = 500.0 * math.ceil((self.arr_rw.elevation_ft + 4000.0) / 500.0)
        if self.arr_rw.elevation_ft > 3000.0 and (self.plan.cruise_alt_ft or 0.0) < safe:
            self.plan.cruise_alt_ft = safe
            self._event("cruise_raised", cruise_ft=safe)

    def _finish(self, ok: bool, reason: str) -> None:
        self.ok, self.reason = ok, reason
        self.goto(Phase.DONE, reason)

    def _ask_atc(self, goal: str, blocking: bool = True) -> Optional[str]:
        """Ask ATC. Airborne requests run on a thread so flying never blocks."""
        if isinstance(self.atc, NullAtc):
            return None
        if not blocking and self.atc_async:
            t = threading.Thread(target=self._ask_atc, args=(goal, True), daemon=True)
            t.start()
            self._threads.append(t)
            return None
        try:
            with self._atc_lock:
                txt = self.atc.request(goal, self)
        except Exception as e:  # noqa: BLE001
            self.log.error(self.state.t if self.state else 0.0, f"atc {goal}: {e}", e)
            return None
        self._event("atc", goal=goal, text=txt)
        self.mind.on_atc(goal, txt, self.state.t if self.state else None)
        if txt:
            c = parse_clearance(txt)
            for f in ("runway", "hold_short_target", "altitude_ft", "squawk", "frequency_mhz", "heading"):
                if getattr(c, f) is not None:
                    setattr(self.clearance, f, getattr(c, f))
            if c.taxiways:
                self.clearance.taxiways = c.taxiways
            self.clearance.hold_short |= c.hold_short
            self.clearance.cleared_takeoff |= c.cleared_takeoff
            self.clearance.cleared_land |= c.cleared_land
        return txt

    # ================================================================== public loop
    def _begin(self) -> None:
        if self._begun:
            return
        self._begun = True
        self.mind.attach(self.plan, self.ac)
        if self.bus is not None:
            self.bus.set_plan(self.plan)
            try:
                r = self.bus.get_snapshot(False).get("rate") or {}
                if r.get("mode") in ("auto", "manual"):
                    self.rate.mode = r["mode"]
                if r.get("user_rate"):
                    self.rate.user_rate = float(r["user_rate"])
            except Exception:  # noqa: BLE001
                pass

    def run(self, max_wall_s: Optional[float] = None) -> FlightSummary:
        t0 = time.monotonic()
        self._begin()
        self.log.meta(aircraft=self.ac.name, origin=self.plan.origin, destination=self.plan.destination,
                      dep_runway=self.dep_rw.ident, arr_runway=self.arr_rw.ident,
                      cruise_alt_ft=self.plan.cruise_alt_ft)
        try:
            while self.phase not in (Phase.DONE, Phase.ABORT) and not self.yielded:
                self.step()
                if max_wall_s is not None and time.monotonic() - t0 > max_wall_s:
                    self._abort("wall-clock limit")
                if self.sim_elapsed > self.max_sim_s:
                    self._abort("sim-time limit")
        except KeyboardInterrupt:
            self._abort("interrupted")
        except Exception as e:  # noqa: BLE001 - KillSwitch etc.: leave the aircraft safe, then report
            self.log.error(self.state.t if self.state else 0.0, f"{type(e).__name__}: {e}", e)
            self._abort(f"{type(e).__name__}: {e}")
        finally:
            self._finalize()
        return self.summary()

    def _finalize(self) -> None:
        try:
            if self.phase == Phase.ABORT and self.state is not None and self.state.on_ground:
                self.sim.apply(Controls(throttle=0.0, brake_left=1.0, brake_right=1.0))
            if self._sim_paused_by_us:
                self._pause_sim(False)
                self._sim_paused_by_us = False
            if self.state is not None and abs(self.state.sim_rate - 1.0) > 1e-6:
                self.sim.set_sim_rate(1.0)
        except Exception:  # noqa: BLE001
            pass
        if self.bus is not None:
            if self.state is not None:
                self._publish(self.state)
            self.bus.push_event("info" if self.ok else "error",
                                ("Flight finished: " if self.ok else "Flight ended: ") + self.reason)
        t = self.state.t if self.state else 0.0
        self.log.end(t, "ok" if self.ok else "failed", reason=self.reason, phase=self.phase.value,
                     go_arounds=self.go_arounds)
        self.log.close()
        self._write_note()

    def _write_note(self, extra=None) -> None:
        """Flight note (never raises). Career passes ``extra`` later to rewrite it with credits/grade."""
        try:
            if not self.write_note or not self.log.path:
                return
            from .logbook import build_flight_note, write_flight_note
            p = write_flight_note(self.log.path, self.notes_dir, extra, rewrite=self.note_path)
            if p is None:
                return
            self.note_path = p
            if self.bus is not None:
                _, verdict, _ = build_flight_note(self.log.path, extra)
                self.bus.push_event("info", f"Flight note: {verdict} ({p.name})")
        except Exception:  # noqa: BLE001
            pass

    def summary(self) -> FlightSummary:
        st = self.state
        return FlightSummary(ok=self.ok, reason=self.reason, phase=self.phase, sim_s=self.sim_elapsed,
                             touchdown=dict(self.touchdown), go_arounds=self.go_arounds,
                             log_path=str(self.log.path) if self.log.path else None,
                             alerts=list(self.alerts), crashed=bool(st and st.crashed))

    # ================================================================== one tick
    def step(self) -> Phase:
        st = self._read()
        if st is None:
            return self.phase
        prev = self._prev
        dt = self.dt
        if self._last_t is not None and st.t > self._last_t:
            dt = min(max(st.t - self._last_t, 0.005), 1.0)
        self._last_t = st.t
        if self._sim_t0 is None:
            self._sim_t0 = st.t
        self.state = st
        self._airspeed_watch(st)
        if prev is None:
            self._begin()
            self._mind_update(st)           # the very first tick: explain the preflight right away
        if self.bus is not None:
            self._handle_commands()
            if self.yielded:
                self._mind_update(st)
                self._publish(st)
                return self.phase
            if self._cmd_paused:
                self._mind_update(st)
                self._publish(st)
                self.sim.tick(self.dt)
                if self.realtime > 0:
                    self._sleep(self.dt / self.realtime)
                return self.phase
        if st.paused:
            self._paused_ticks += 1
            self.sim.tick(self.dt)
            return self.phase
        self.sim_elapsed += dt
        self._phase_t += dt
        if st.crashed:
            self._event("crash")
            self._abort("crashed")
            return self.phase
        self._altimeter(st)
        self._detect_touchdown(prev, st)
        self._engine_watch(st, dt)
        self._check_emergencies(st)
        self._divert_tick(st)
        self._terrain_tick(st)
        cmd: Controls = Controls()
        if (self.stop_after == "takeoff" and self.phase in (Phase.TAKEOFF, Phase.CLIMB)
                and not st.on_ground and st.alt_agl_ft >= 500.0):
            self._stage_reached(None, agl_hit=True)
        if self._frozen(st, dt):
            pass                                    # the game hangs or shows a dialog: send nothing
        elif self.phase not in (Phase.DONE, Phase.ABORT) and not self._takeover_pause(st):
            handler = getattr(self, "_ph_" + self.phase.value)
            cmd = handler(st, dt) or Controls()
            sr = self.safety.check(st, self.phase, cmd,
                                   hand_flying=not (st.ap_master and getattr(self.ctl, "mode", "") == "ap"))
            for a in sr.alerts:
                self.alerts.append(a)
                self._event("safety", alert=a)
            if sr.override:
                cmd = cmd.merged(sr.controls)
                if st.sim_rate > 1.0 + 1e-6:
                    self._emergency("safety", "Safety override at a high sim rate, lowered to 1x", pause=False)
                self.rate.force_one(st.t)
            if sr.go_around and self.phase in (Phase.APPROACH, Phase.LANDING) and not st.on_ground:
                self._go_around("safety")
            self._check_phase_timeout()
            self._takeover_check(st, cmd)
            self._centre_released_axes(cmd)
            self.sim.apply(cmd)
            self._last_cmd = cmd
            self._manage_rate(st)
        self.log.sample(st, self.phase)
        ctl = self._active_status()
        if ctl:
            self.log.status(st.t, self.phase, ctl)
        if self._last_cmd is not None and self.phase not in (Phase.DONE, Phase.ABORT):
            self.log.command(st.t, self.phase, st, self._last_cmd, ctl or {})
        self._prev = st
        self._mind_update(st)
        if self.bus is not None:
            self._publish(st)
        self.sim.tick(self.dt)
        if self.realtime > 0:
            self._sleep(self.dt * max(st.sim_rate, 1.0) / self.realtime)
        return self.phase

    def _mind_ctx(self) -> dict:
        reason = self._pause_reason
        if self._cmd_paused and reason == "paused by you":
            reason = "pause.cmd"
        alarms = []
        if self.bus is not None:
            try:
                alarms = self.bus.alarms()
            except Exception:  # noqa: BLE001
                alarms = []
        atc_hist = getattr(self.atc, "history", None)
        return dict(
            ac=self.ac, plan=self.plan, dep_rw=self.dep_rw, arr_rw=self.arr_rw, sub=self.sub,
            ap_ok=self.ap_ok if self._wx_checked or self.phase != Phase.PREFLIGHT else None,
            go_arounds=self.go_arounds, engine_out=self.engine_out, yielded=self.yielded,
            takeover=self._takeover_quiet_t is not None, rate=dict(self._rate_info, mode=self.rate.mode,
                                                                    user_rate=self.rate.user_rate),
            weather=self.weather, preflight=self._preflight_items, alarms=alarms,
            safety_alerts=self.alerts[-3:], paused_reason=reason if (self._cmd_paused or reason) else "",
            wx_waiting=self._wx_waiting, start_attempt=self._start_attempt, last_ga_reason=self._ga_reason,
            reason=self.reason, clearance=self.clearance,
            atc_history=atc_hist if isinstance(atc_hist, list) else None)

    def _mind_update(self, st: State) -> None:
        try:
            self.mind.update(st, self.phase, self._active_status() or {}, self._mind_ctx)
        except Exception:  # noqa: BLE001 - the mind must never break the flight
            log.debug("mind update failed", exc_info=True)

    def _push_td(self) -> None:
        td = self.touchdown
        self.mind.decide("info", self.mind.t("d.touchdown", sink=td.get("sink_fpm") or 0,
                                              ias=td.get("ias_kt") or 0, cross=td.get("cross_m") or 0),
                         key="touchdown")
        if self.bus is not None:
            self.bus.push_event("info", "Touchdown: sink %.0f fpm, %.0f kt, %.1f m off centre" % (
                td.get("sink_fpm") or 0, td.get("ias_kt") or 0, td.get("cross_m") or 0))

    def _pause_sim(self, on: bool) -> None:
        """Really pause / unpause the simulator (SimConnect PAUSE_SET, fallback PAUSE_ON/OFF)."""
        ok = None
        try:
            ok = self.sim.event("PAUSE_SET", 1 if on else 0)
        except Exception:  # noqa: BLE001
            ok = False
        if ok is False:
            try:
                self.sim.event("PAUSE_ON" if on else "PAUSE_OFF")
            except Exception:  # noqa: BLE001
                pass

    def _resume(self) -> None:
        self._cmd_paused = False
        if self._sim_paused_by_us:
            self._pause_sim(False)
            self._sim_paused_by_us = False
        self._pause_reason = ""
        self.rate.user_rate = min(self.rate.user_rate, 1.0)     # come back slowly after an emergency
        self.rate.force_one(self.state.t if self.state else 0.0)
        if self.bus is not None:
            for k in ("emergency", "engine_failure", "safety"):
                self.bus.clear_alarm(k)

    def _terrain_tick(self, st: State) -> None:
        ctl = self.ctl
        if self.terrain is None or self.phase not in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT) \
                or not hasattr(ctl, "floor_ft"):
            return
        courses = [st.track_true]
        wps = getattr(ctl, "wps", None)
        if wps:
            wp = wps[ctl.idx]
            want = geo.bearing_deg(st.lat, st.lon, wp.lat, wp.lon)
            if abs(geo.wrap180(want - st.track_true)) > 10.0:
                courses.append(want)
        floor = self.terrain.floor_ft(st.lat, st.lon, st.t, courses)
        if floor > ctl.floor_ft and floor > st.alt_msl_ft - 200.0:
            self._event("terrain", safe_ft=floor)
        ctl.floor_ft = floor
        if self.terrain.failed and not self._terrain_floor:
            self._terrain_floor = -1.0
            self._event("terrain_unknown")

    def _airspeed_watch(self, st: State) -> None:
        """Pitot heat on once airborne; a frozen airspeed is replaced by an estimate (see airdata)."""
        if st.on_ground:
            self._pitot_on = False
        elif not self._pitot_on and self.phase in AIR_PHASES:
            self._pitot_on = True
            self.sim.event("PITOT_HEAT_ON")
        was = self.airdata.bad
        if self.airdata.update(st) and not was:
            self.sim.event("PITOT_HEAT_ON")
            self._event("airspeed_invalid", estimate_kt=round(st.ias_kt))
            if self.bus is not None:
                self.bus.raise_alarm("airspeed", "warn", "Die Fahrtanzeige haengt (Staurohr vereist?). Pitotheizung "
                                     "ist an, es wird mit geschaetzter Fahrt geflogen.", sound=True)
        elif was and not self.airdata.bad:
            self._event("airspeed_ok")
            if self.bus is not None:
                self.bus.clear_alarm("airspeed")

    def _frozen(self, st: State, dt: float) -> bool:
        """Position and heading unchanged although the sim reports speed: no live data any more."""
        key = (st.lat, st.lon, st.heading_true)
        self._frozen_t = self._frozen_t + dt if key == self._frozen_key and st.gs_kt > 1.0 else 0.0
        self._frozen_key = key
        if self._frozen_t < 12.0:
            return False
        if self._frozen_t - dt < 12.0:
            self._emergency("sim_frozen", "Der Simulator liefert keine neuen Daten (Fehlermeldung oder Haenger "
                                          "im Spiel?). Der Pilot sendet nichts, bis wieder Daten kommen.", pause=False)
        return True

    def _emergency(self, key: str, text: str, pause: bool) -> None:
        """Safety event at a high sim rate: back to 1x at once, optionally pause the sim and tell the user."""
        try:
            self.sim.set_sim_rate(1.0)
        except Exception:  # noqa: BLE001
            pass
        self.rate.user_rate = min(self.rate.user_rate, 1.0)
        self.rate.force_one(self.state.t if self.state else 0.0)
        if pause and not self._sim_paused_by_us:
            self._pause_sim(True)
            self._sim_paused_by_us = True
            self._cmd_paused = True
            self._pause_reason = text
            text += " (simulator paused, press Resume)"
        if self.bus is not None:
            self.bus.raise_alarm(key, "critical" if pause else "warn", text, sound=True)
        self._event("emergency", key=key, text=text, paused=pause)

    def _check_emergencies(self, st: State) -> None:
        if self.engine_out and not self._eng_alarmed and not st.on_ground:
            self._eng_alarmed = True
            self._emergency("engine_failure", "Engine failure, gliding to the nearest runway",
                            pause=st.sim_rate > 1.0 + 1e-6)

    def _handle_commands(self) -> None:
        for cmd in self.bus.pop_commands():
            n, v = cmd["name"], cmd.get("value")
            if n == "pause":
                if not self._cmd_paused:
                    self._cmd_paused = True
                    self._pause_sim(True)
                    self._sim_paused_by_us = True
                    self._pause_reason = "paused by you"
            elif n == "resume":
                self._resume()
            elif n == "divert":
                self.request_divert()
            elif n == "stop":
                self._abort("stopped from dashboard")
            elif n == "kill":
                self.reason = "killed from dashboard"
                self.yielded = True              # stop commanding: controls are simply released
            elif n == "set_sim_rate_max":
                self.rate.max_rate = float(v)
            elif n == "set_sim_rate":
                self.rate.mode = "unlocked" if self.rate.mode == "unlocked" else "manual"
                self.rate.user_rate = float(v)
                self.rate._last_change = -1e9
            elif n == "rate_mode":
                self.rate.mode = str(v)
                if self.rate.mode == "auto":
                    self.bus.clear_alarm("rate_forced")
                    self.bus.clear_alarm("rate_warning")
            elif n == "skip_to_phase":
                safe = {"taxi_out": Phase.TAXI_OUT, "takeoff": Phase.TAKEOFF, "taxi_in": Phase.TAXI_IN,
                        "shutdown": Phase.SHUTDOWN}
                tgt = safe.get(str(v).lower()) if v else None
                if tgt is not None and self.phase in GROUND_PHASES:
                    if tgt == Phase.TAKEOFF:
                        self.ctl = None
                    self.goto(tgt, "skipped from dashboard")
                elif v is None and self.phase == Phase.TAXI_OUT and self.sub == "drive":
                    pass
                else:
                    self.bus.push_event("warn", f"skip to {v!r} not possible in {self.phase.value}")

    def _publish(self, st: State) -> None:
        now = time.monotonic()
        if now - self._last_pub < self._pub_period and self.phase not in (Phase.DONE, Phase.ABORT):
            return
        self._last_pub = now
        extra = {"go_arounds": self.go_arounds, "engine_out": self.engine_out, "sub": self.sub,
                 "paused_cmd": self._cmd_paused, "sim_elapsed_s": round(self.sim_elapsed, 1),
                 "touchdown": self.touchdown or None}
        if not self._setup_sent:
            self._setup_sent = True
            extra.update(connection="connected", aircraft=self.ac.name, profile=self.ac.name,
                         capabilities=self.caps or {})
        extra["pause_reason"] = self._pause_reason
        self.bus.publish(st, self.phase, self._active_status(), extra)
        if now - self._last_mind_pub >= self._mind_period or self.phase in (Phase.DONE, Phase.ABORT):
            self._last_mind_pub = now
            try:
                snap = self.mind.snapshot()
                if self._divert_texts:
                    snap["now"], snap["why"] = self._divert_texts
                self.bus.set_mind(snap)
            except Exception:  # noqa: BLE001
                log.debug("mind publish failed", exc_info=True)
        try:
            self.bus.set_rate_state(mode=self.rate.mode, user_rate=self.rate.user_rate,
                                    actual=st.sim_rate, paused_reason=self._pause_reason,
                                    auto_max=self.rate.max_rate, **self._rate_info)
            if self._prog is None:
                self._prog = FlightProgress(self.plan, self.arr_rw, self.dep_rw)
            self._prog.arr_rw = self.arr_rw
            self.bus.set_progress(self._prog.update(st, self.phase, sim_rate=st.sim_rate))
        except Exception:  # noqa: BLE001 - the dashboard must never break the flight
            log.debug("progress/rate publish failed", exc_info=True)

    def _active_status(self) -> Optional[dict]:
        c = self.taxi if self.phase in (Phase.TAXI_OUT, Phase.TAXI_IN) else self.ctl
        s = getattr(c, "status", None)
        if callable(s):
            s = s()
            if hasattr(s, "__dict__"):
                s = dict(vars(s))
        return s if isinstance(s, dict) else None

    # ---- reading / disconnects
    def _read(self) -> Optional[State]:
        try:
            st = self.sim.read()
            self._disc_tries = 0
            return st
        except (ConnectionError, OSError) as e:
            self._disc_tries += 1
            t = self.state.t if self.state else 0.0
            self.log.event(t, "disconnect", n=self._disc_tries, err=str(e))
            if self._disc_tries > 8:
                self._abort("sim disconnected")
                return None
            self._sleep(min(10.0, 0.5 * 2 ** self._disc_tries))
            try:
                fn = getattr(self.sim, "reconnect", None) or self.sim.connect
                fn()
            except Exception as e2:  # noqa: BLE001
                log.warning("reconnect failed: %s", e2)
            return None

    # ================================================================== generic checks
    _TIMEOUT = {Phase.PREFLIGHT: 60.0, Phase.ENGINE_START: 400.0, Phase.TAXI_OUT: 2400.0,
                Phase.TAKEOFF: 300.0, Phase.CLIMB: 3600.0, Phase.CRUISE: 6 * 3600.0,
                Phase.DESCENT: 3600.0, Phase.APPROACH: 1500.0, Phase.LANDING: 600.0,
                Phase.TAXI_IN: 2400.0, Phase.SHUTDOWN: 200.0}

    def _check_phase_timeout(self) -> None:
        lim = self._TIMEOUT.get(self.phase)
        if lim is None or self._phase_t <= lim:
            return
        if self.sub == "blocked":     # waiting for the user to taxi: no time limit
            return
        self._event("timeout", limit=lim)
        if self.phase in (Phase.PREFLIGHT, Phase.ENGINE_START, Phase.TAXI_OUT, Phase.TAKEOFF,
                          Phase.TAXI_IN):
            if self.phase == Phase.TAXI_IN:
                self.goto(Phase.SHUTDOWN, "taxi-in timeout")
            elif self.phase == Phase.SHUTDOWN:
                self._finish(True, "shutdown timeout")
            else:
                self._abort(f"{self.phase.value} timeout")
        elif self.phase == Phase.SHUTDOWN:
            self._finish(True, "shutdown timeout (engine may still run)")
        else:
            self._phase_t = 0.0        # airborne: never give up flying, just record it

    def _detect_touchdown(self, prev: Optional[State], st: State) -> None:
        if prev is None or self._td_done:
            return
        if prev.on_ground is False and st.on_ground and self.phase in (Phase.APPROACH, Phase.LANDING):
            al, cr = RunwayFrame(self.arr_rw).locate(st.lat, st.lon)
            self.touchdown = dict(sink_fpm=max(-prev.vs_fpm, 0.0), ias_kt=st.ias_kt, pitch=st.pitch_deg,
                                  bank=st.bank_deg, along_m=al, cross_m=cr,
                                  hdg_err=geo.wrap180(self.arr_rw.heading_true - st.heading_true))
            self._td_done = True
            self.log.touchdown(st.t, self.touchdown)
            self._push_td()

    def _engine_watch(self, st: State, dt: float) -> None:
        if self.phase not in AIR_PHASES or st.on_ground:
            self._eng_off_t = 0.0
            return
        if st.engine_running:
            self._eng_off_t = 0.0
            return
        self._eng_off_t += dt
        if self._eng_off_t > 3.0 and not self.engine_out:
            self.engine_out = True
            self._event("engine_failure", engines=self.ac.engines, agl=st.alt_agl_ft)
            if self.ac.engines <= 1:
                self._engine_out_landing(st)

    def _engine_out_landing(self, st: State) -> None:
        cands = [self.arr_rw, self.dep_rw] + list(self.emergency_runways)
        rw = min(cands, key=lambda r: geo.distance_m(st.lat, st.lon, r.threshold_lat, r.threshold_lon))
        d_nm = geo.distance_m(st.lat, st.lon, rw.threshold_lat, rw.threshold_lon) / NM
        self.arr_rw = rw
        try:
            self.sim.event("ENGINE_AUTO_START")        # one restart attempt, harmless otherwise
        except Exception:  # noqa: BLE001
            pass
        self.ctl = self._make("glide")
        self._td_done = False
        self.rate.force_one(st.t)
        self.goto(Phase.APPROACH, f"engine failure: glide to {rw.ident} ({d_nm:.1f} nm)")
        self.sub = "glide"

    # ================================================================== rate management
    def _time_to_tod(self, st: State) -> Optional[float]:
        d = geo.distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
        loss_ft = max(st.alt_msl_ft - self.arr_rw.elevation_ft - 2000.0, 0.0)
        desc_m = loss_ft / 1000.0 * 3.0 * NM + 5.0 * NM
        gs = max(st.gs_kt, 40.0) * geo.KT_TO_MS
        return (d - desc_m) / gs

    def _turn_pending(self, st: State) -> bool:
        wps = self.plan.waypoints
        if not wps:
            return False
        while self._wp_i < len(wps) - 1 and geo.distance_m(st.lat, st.lon, wps[self._wp_i].lat,
                                                           wps[self._wp_i].lon) < 2.0 * NM:
            self._wp_i += 1
        wp = wps[self._wp_i]
        dist = geo.distance_m(st.lat, st.lon, wp.lat, wp.lon)
        tgo = dist / (max(st.gs_kt, 40.0) * geo.KT_TO_MS)
        if self._wp_i + 1 < len(wps):
            nxt = wps[self._wp_i + 1]
            nb = (nxt.lat, nxt.lon)
        else:
            nb = (self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
        c1 = geo.bearing_deg(st.lat, st.lon, wp.lat, wp.lon)
        c2 = geo.bearing_deg(wp.lat, wp.lon, nb[0], nb[1])
        return abs(geo.wrap180(c2 - c1)) > self.rate.turn_deg and tgo < self.rate.turn_lookahead_s \
            or abs(geo.wrap180(c1 - st.track_true)) > 12.0

    def _rate_ctx(self, st: State) -> dict:
        mode = getattr(self.ctl, "mode", "")
        enroute = self.phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT)
        tod = self._time_to_tod(st) if self.phase in (Phase.CLIMB, Phase.CRUISE) else None
        final = None
        if enroute:
            d = geo.distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
            final = (d - self.rate.final_lead_nm * NM) / (max(st.gs_kt, 40.0) * geo.KT_TO_MS)
            togo = (getattr(self.ctl, "status", None) or {}).get("dist_to_go_nm")
            if togo is not None:        # along the route: it may pass the field before the final fix
                final = (togo - 1.0) * NM / (max(st.gs_kt, 40.0) * geo.KT_TO_MS)
        floor = getattr(self.ctl, "floor_ft", 0.0)     # safe altitude: highest ground ahead + 1000 ft
        return dict(terrain_close=enroute and floor > 0.0 and st.alt_msl_ft < floor - 500.0,
                    ap_engaged=bool(st.ap_master and mode == "ap"), hand_fly=(mode != "ap"),
                    turn_pending=self._turn_pending(st) if self.phase == Phase.CRUISE else False,
                    time_to_tod_s=tod, time_to_final_s=final,
                    atc_pending=any(t.is_alive() for t in self._threads),
                    recent_go_around=st.t < self._rate_urgent_until, engine_out=self.engine_out,
                    diverting=self.diverting, taxi_fast=self._taxi_fast(st))

    def _taxi_fast(self, st: State) -> bool:
        """Rolling straight with room ahead: the sim may run faster."""
        if self.phase not in (Phase.TAXI_OUT, Phase.TAXI_IN) or self.sub != "drive" or st.gs_kt < 3.0:
            return False
        s = self.taxi.status()
        return (abs(getattr(s, "heading_err_deg", 99.0)) < 8.0 and abs(getattr(s, "xtk_m", 99.0)) < 2.0
                and getattr(s, "remaining_m", 0.0) > 60.0
                and getattr(s, "target_kt", 0.0) >= 0.95 * self.ac.v_taxi_kt)    # no turn or stop coming

    def _manage_rate(self, st: State) -> None:
        pol = self.rate
        ctx = self._rate_ctx(st)
        cap, why = pol.safety_cap(st, self.phase, **ctx)
        forced = False
        danger = pol.danger(st, self.phase, ap_engaged=ctx["ap_engaged"], terrain_close=ctx["terrain_close"])
        if not danger and not st.on_ground and self.prompts is not None \
                and getattr(self.prompts, "alarmed", False):
            danger = "waiting for you"
        if danger:                              # hold 1x a moment longer: wait until it is steady again
            self._danger_why, self._danger_until = danger, st.t + 15.0
        elif st.t < self._danger_until and self.phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT):
            danger = self._danger_why
        pol.reason = ""
        if danger:
            want = pol.snap(pol.user_rate)
            eff, forced = 1.0, pol.mode != "auto" and want > 1.0
            cap, why = 1.0, danger
            pol.force_one(st.t)
        elif (pol.mode == "unlocked" and self.phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT)
                and not (self.engine_out or self.diverting or st.t < self._rate_urgent_until)):
            # the user lifted the advisory limits; approach, landing, ground and emergencies still slow down
            eff = pol.snap(pol.user_rate if pol.user_rate > 1.0 else pol.max_rate)
        elif pol.mode in ("manual", "unlocked"):
            want = pol.snap(pol.user_rate)
            if want > cap + 1e-6:
                eff, forced = pol.floor(cap), True
            else:
                eff = want
            dwell = 4.0 if ctx["taxi_fast"] else pol.min_dwell_s
            if eff > st.sim_rate + 1e-6 and not forced and st.t - pol._last_change < dwell:
                eff = st.sim_rate             # a hazard just passed: wait before speeding up again
        else:
            urgent = self.engine_out or self.diverting or st.t < self._rate_urgent_until
            if ctx["taxi_fast"] and not urgent:
                eff = 2.0
            elif not (self.phase == Phase.CRUISE or (self.phase in (Phase.CLIMB, Phase.DESCENT) and ctx["ap_engaged"])) or urgent:
                eff = 1.0
                pol.reason = why
                pol.force_one(st.t)
            else:
                eff = pol.target(st, self.phase, ap_engaged=ctx["ap_engaged"], hand_fly=ctx["hand_fly"],
                                 turn_pending=ctx["turn_pending"], time_to_tod_s=ctx["time_to_tod_s"],
                                 urgent=False, terrain_close=ctx["terrain_close"])
            eff = min(eff, pol.floor(cap))
        if abs(eff - st.sim_rate) > 1e-6 and (eff < st.sim_rate or st.t - self._rate_set_t >= 1.5):
            self.sim.set_sim_rate(eff)
            self._rate_set_t = st.t
            if eff > st.sim_rate:
                pol._last_change = st.t
            pol._current = eff
            real = why if why and eff <= pol.floor(cap) + 1e-6 else (pol.reason or why or "max rate")
            self._event("rate", rate=eff, why=real, mode=pol.mode)
        self._rate_info = {"target": eff, "cap": cap, "cap_reason": why, "forced": forced}
        if self.bus is None:
            return
        if forced:
            self.bus.raise_alarm("rate_forced", "warn",
                                 f"Sim rate lowered from {want:g}x to {eff:g}x: {why}", sound=True)
        else:
            self.bus.clear_alarm("rate_forced")
        warn = pol.lead_warning(st.sim_rate, ctx["time_to_tod_s"], ctx["time_to_final_s"]) \
            if pol.mode == "manual" and not forced else ""
        if warn:
            self.bus.raise_alarm("rate_warning", "warn", f"Sim rate {st.sim_rate:g}x: {warn}")
        else:
            self.bus.clear_alarm("rate_warning")

    # ================================================================== user takeover (optional)
    def _takeover_check(self, st: State, cmd: Controls) -> None:
        if self.takeover_mode == "off" or self.phase in GROUND_PHASES[:3]:
            return
        rv = getattr(self.sim, "read_var", None)
        if rv is None or st.t - self._yoke_t < 1.0:
            return
        self._yoke_t = st.t
        if getattr(self.ctl, "mode", "") == "ap" and st.ap_master:
            return                       # AP may move the yoke itself; do not mistake it for the user
        try:
            x = rv("YOKE X POSITION", "percent over 100")
            y = rv("YOKE Y POSITION", "percent over 100")
        except Exception:  # noqa: BLE001
            return
        if x is None or y is None:
            return
        ax = self._last_cmd.aileron if self._last_cmd.aileron is not None else 0.0
        ey = self._last_cmd.elevator if self._last_cmd.elevator is not None else 0.0
        off = abs(x - ax) > 0.5 or min(abs(-y - ey), abs(y - ey)) > 0.5
        self._takeover_hits = self._takeover_hits + 1 if off else 0
        if self._takeover_hits >= 3:
            self._event("takeover", x=x, y=y)
            if self.takeover_mode == "yield":
                self.reason = "user takeover"
                self.yielded = True
            else:
                self._takeover_quiet_t = st.t

    def _takeover_pause(self, st: State) -> bool:
        if self._takeover_quiet_t is None:
            return False
        if st.t - self._takeover_quiet_t > 10.0:
            self._takeover_quiet_t = None
            self._takeover_hits = 0
            self._event("takeover_end")
            return False
        return True

    # ================================================================== phases
    # ---------------------------------------------------------------- PREFLIGHT
    def _ph_preflight(self, st: State, dt: float) -> Controls:
        caps = self.caps
        if caps is None:
            fn = getattr(self.sim, "capabilities", None)
            try:
                caps = fn() if fn else {}
            except Exception:  # noqa: BLE001
                caps = {}
            self.caps = caps
        self.ap_ok = bool(caps.get("ap_available", self.ac.has_gps_ap)) if caps else self.ac.has_gps_ap
        self.hand_fly = not self.ap_ok
        if not self._wx_checked:
            self._event("preflight", ap=self.ap_ok, caps=caps, on_ground=st.on_ground, fuel=st.fuel_gal)
        if st.on_ground and self.weather_rules.get("check", True):
            verdict = self._preflight_weather(st)
            if verdict == "wait":
                return Controls(parking_brake=True, throttle=0.0) if not st.engine_running else Controls()
            if verdict == "abort":
                return Controls()
        elif not st.on_ground:
            self._preflight_weather(st, airborne=True)
        if not st.on_ground:            # airborne start (e.g. user is already flying): join the enroute
            here = 100.0 * round((st.alt_ind_ft or st.alt_msl_ft) / 100.0)          # taking over: never start by descending
            self.plan.cruise_alt_ft = max(100.0 * round((self.plan.cruise_alt_ft or 0.0) / 100.0), here)
            self._enter_enroute(st, from_here=True)     # take over: only the waypoints still ahead
            self.goto(Phase.CRUISE, "airborne start")
            return Controls()
        if st.fuel_gal <= 0.01 and not st.engine_running:
            self._abort("no fuel")
            return Controls()
        self.goto(Phase.ENGINE_START, "preflight ok")
        return Controls(parking_brake=True, throttle=0.0) if st.gs_kt < 1.0 and not st.engine_running \
            else Controls()

    def _checklist(self, items: dict) -> None:
        self._preflight_items = [{"id": k, "state": v[0], "detail": v[1]} for k, v in items.items()]
        if self.bus is None:
            return
        labels = {"weather": "Weather", "route": "Route", "fuel": "Fuel", "engine": "Engine"}
        self.bus.set_setup(preflight=[{"id": k, "label": labels[k], "state": v[0], "detail": v[1]}
                                      for k, v in items.items()])

    def _preflight_weather(self, st: State, airborne: bool = False) -> str:
        """Weather, route and fuel check. -> 'ok' | 'wait' | 'abort'."""
        from . import weather as wx
        rules = self.weather_rules
        poll = float(rules.get("poll_s", 30.0))
        if self._wx_checked and self._phase_t % poll > self.dt * 1.5 and self._phase_t > self.dt * 2:
            return "wait"
        first = not self._wx_checked
        self._wx_checked = True
        w = wx.read_weather(self.sim)
        dec = wx.assess(w, self.ac, self.dep_rw, self.arr_rw, self.plan, rules)
        self.weather, self.weather_decision = w, dec
        steps = {"weather": ("running", ""), "route": ("pending", ""), "fuel": ("pending", ""),
                 "engine": ("pending", "starts next")}
        verdict_txt = {True: "go", "caution": "caution", False: "no-go"}[dec.go]
        if not w.valid:
            steps["weather"] = ("skipped", "no weather data")
        else:
            steps["weather"] = ("ok" if dec.go is True else "warn" if dec.go == "caution" else "fail",
                                f"{verdict_txt}: " + "; ".join(dec.reasons)[:160])
            if first:
                self.bus and self.bus.push_event(
                    "info" if dec.go is True else "warn",
                    f"Weather {verdict_txt}: wind {w.wind_dir:.0f}/{w.wind_kt:.0f} kt, "
                    f"vis {(w.visibility_m or 0) / 1000:.0f} km; " + "; ".join(dec.reasons))
                self._event("weather", go=str(dec.go), reasons="; ".join(dec.reasons), wind_kt=w.wind_kt,
                            wind_dir=w.wind_dir, v_app_add=dec.v_app_add)
        # someone is watching: warn and try it anyway instead of cancelling
        if dec.go is False and not airborne and self.bus is not None and rules.get("warn_only"):
            self._event("weather_override", reasons="; ".join(dec.reasons))
            self.bus.raise_alarm("risk", "warn", "Riskanter Flug, der Pilot versucht es trotzdem: "
                                 + "; ".join(dec.reasons), sound=True)
            dec.go = "caution"
        if not airborne and rules.get("warn_only"):
            self._raise_cruise_for_high_field()
        if dec.go is False and not airborne:
            self._checklist(steps)
            if rules.get("wait_for_weather"):
                if self._phase_t > float(rules.get("wait_max_s", 1800.0)):
                    self._abort("weather no-go: " + "; ".join(dec.reasons))
                    return "abort"
                self._wx_waiting = True
                if first and self.bus is not None:
                    self.bus.push_event("warn", "Waiting for the weather to improve")
                return "wait"
            self._abort("weather no-go: " + "; ".join(dec.reasons))
            return "abort"
        # route and fuel
        try:
            pts = [(self.dep_rw.threshold_lat, self.dep_rw.threshold_lon)] + \
                  [(wp.lat, wp.lon) for wp in self.plan.waypoints] + \
                  [(self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)]
            dist_nm = sum(geo.distance_m(*a, *b) for a, b in zip(pts, pts[1:])) / 1852.0
            steps["route"] = ("ok", f"{self.plan.origin} to {self.plan.destination}, {dist_nm:.0f} nm, "
                                    f"{len(self.plan.waypoints)} waypoints")
            burn = self.ac.extra.get("fuel_burn_gph")
            if burn:
                need = (dist_nm / max(self.ac.v_cruise, 1.0) + 0.75) * float(burn)
                ok = st.fuel_gal >= need
                steps["fuel"] = ("ok" if ok else "warn", f"{st.fuel_gal:.0f} gal, need about {need:.0f}")
            else:
                steps["fuel"] = ("ok" if st.fuel_gal > 0.01 or st.engine_running else "fail",
                                 f"{st.fuel_gal:.0f} gal")
        except Exception as e:  # noqa: BLE001
            steps["route"] = ("warn", f"route check failed: {e}")
        self._checklist(steps)
        self._wx_waiting = False
        # approach speed additive for gusts / headwind
        add = dec.v_app_add if w.valid else 0.0
        if add > 0.0 and "v_app_add" not in self.ac.extra:
            from dataclasses import replace
            add = min(add, max(0.0, self.ac.v_flap_extend - 5.0 - self.ac.v_app))
            self.ac = replace(self.ac, v_app=self.ac.v_app + add, v_ref=self.ac.v_ref + add,
                              extra={**self.ac.extra, "v_app_add": add})
            self._event("approach_speed", add_kt=add, v_app=self.ac.v_app)
        return "ok"

    # ---------------------------------------------------------------- ENGINE START
    def _start_steps(self) -> list:
        base = list(self.ac.start_sequence or _AUTO_START)
        if self._start_attempt >= 1:
            base = [{"event": "ENGINE_AUTO_START", "value": None, "wait": 10.0}]
            base += list(self.ac.extra.get("start_fallback", []))
        return base

    def _ph_engine_start(self, st: State, dt: float) -> Controls:
        c = Controls(throttle=0.0)
        if st.engine_running:
            if self._engine_ok_t is None:
                self._engine_ok_t = st.t
                self._event("engine_running")
            c.mixture = 1.0
            if st.t - self._engine_ok_t > 3.0:
                self.goto(Phase.TAXI_OUT, "engine running")
            return c
        if self._seq is None:
            self._seq = _Sequence(self.sim, self._start_steps())
            self._seq_t0 = st.t
        self._seq.tick(st.t)
        if self._seq.finished:
            verify = float(self.ac.extra.get("start_verify_s", 45.0))
            if st.t - (self._seq.next_t or st.t) > verify:
                self._start_attempt += 1
                self._event("retry", what="engine start", attempt=self._start_attempt)
                if self._start_attempt > 2:
                    self._abort("engine did not start")
                    return c
                self._seq = _Sequence(self.sim, self._start_steps())
        return c

    # ---------------------------------------------------------------- TAXI OUT
    def _taxi_radius(self) -> float:
        return float(self.ac.extra.get("turn_radius_m", 15.0))

    def _start_node(self, g, st: State) -> int:
        """Nearest taxi node, preferring one ahead of the aircraft within 150 m."""
        best, bd = None, 1e18
        for n in g.nodes.values():
            if n.kind != "point":
                continue
            d = geo.distance_m(st.lat, st.lon, n.lat, n.lon)
            if d > 400.0:
                continue
            brg = geo.bearing_deg(st.lat, st.lon, n.lat, n.lon)
            behind = d > 15.0 and abs(geo.wrap180(brg - st.heading_true)) > 100.0
            score = d + (150.0 if behind else 0.0)
            if score < bd:
                best, bd = n.id, score
        if best is None:
            r = g.nearest_node(st.lat, st.lon)
            best = r[0]
        return best

    def _lined_up(self, st: State) -> bool:
        al, cr = RunwayFrame(self.dep_rw).locate(st.lat, st.lon)
        return (abs(cr) <= min(8.0, self.dep_rw.width_m / 2.0) and -40.0 <= al <= 400.0
                and abs(geo.wrap180(self.dep_rw.heading_true - st.heading_true)) <= 12.0)

    def _runway_tail_points(self) -> list:
        fr = RunwayFrame(self.dep_rw)
        return [fr.point(30.0), fr.point(70.0)]

    def _plan_taxi_out(self, st: State) -> list:
        """-> queue of (name, [(lat,lon)...]); empty when already lined up."""
        pos = (st.lat, st.lon)
        r = self._taxi_radius()
        if self._lined_up(st):
            return []
        g = self.graph
        rw = self.dep_rw
        if g is not None and g.nodes:
            ident = norm_name(self.clearance.runway or rw.ident)
            if ident not in g.runways:
                ident = norm_name(rw.ident)
            if ident in g.runways:
                start = self._start_node(g, st)
                route: list = []
                holds = g.runway_holds.get(ident) or None
                if self.clearance.taxiways:
                    route = g.route_by_names(start, self.clearance.taxiways, until=holds)
                    if route and holds and route[-1] not in holds:
                        route = []
                if not route:
                    route = g.route_to_runway(start, ident)
                if route:
                    return self._split_at_runways(g, route, pos, ident, holds, r)
            self._event("taxi_fallback", why="runway/route not in graph")
        # no graph: a straight segment is only safe right next to the runway, facing roughly along it.
        # Anywhere else it would cut through grass and buildings, so hold still and wait.
        fr = RunwayFrame(rw)
        al, cr = fr.locate(*pos)
        if not (abs(cr) <= 60.0 and -120.0 <= al <= 400.0
                and abs(geo.wrap180(rw.heading_true - st.heading_true)) <= 60.0):
            return [("blocked", [])]
        tail = self._runway_tail_points()
        pts = [pos] + ([] if (abs(cr) < 15.0 and al > -60.0) else [fr.point(-45.0)]) + tail
        return [("lineup", fillet_latlon(pts, r, 2.0))]

    def _split_at_runways(self, g, route: list, pos: tuple, ident: str, holds, r: float) -> list:
        """Taxi-out queue: one "hold" piece up to each place where a runway is entered, then "lineup"."""
        nodes = g.route_latlon(route)
        pts = ([pos] if geo.distance_m(*pos, *nodes[0]) > 3.0 else []) + nodes
        lead = len(pts) - len(nodes)
        entry = g.runway_entry(ident)
        back = False
        k = next((i for i, p in enumerate(pts) if g.on_runway(ident, p)), None)
        if k is not None and entry is not None:
            fr = RunwayFrame(self.dep_rw)
            along = [fr.locate(*p)[0] for i, p in enumerate(pts) if i >= k and g.on_runway(ident, p)]
            if max(along) - min(along) > 100.0:        # down the runway itself: stay on it to the end
                t = g.route(route[max(0, k - lead)], entry, runway_penalty=1.0)
                if t:
                    pts = pts[:k + 1] + g.route_latlon(t)[1:]
                    back = True
        end_of_route = len(pts) - 1
        if not back and entry is not None and entry != route[-1]:
            t = g.route(route[-1], entry, runway_penalty=1.0)
            pts += g.route_latlon(t)[1:]
        cuts = [c[:3] for c in g.runway_stops(pts, ident)]
        if not back and holds and route[-1] in holds:
            d = sum(geo.distance_m(*a, *b) for a, b in zip(pts[:end_of_route], pts[1:end_of_route + 1]))
            cuts.append((d, pts[end_of_route], True))
        if back:
            pts = self._turn_on_runway(pts)
        else:
            pts = pts + self._runway_tail_points()
        queue, rest, done, last = [], list(pts), 0.0, -1e9
        for d, point, at_node in sorted(cuts, key=lambda c: c[0]):
            if d - last < 30.0:                        # the same stop seen twice
                continue
            last = d
            seg, rest = self._cut(rest, d - done, point)
            done = d
            wps = fillet_latlon(seg, r, 2.0)
            if at_node:
                wps = self._short_of_line(wps)
            if sum(geo.distance_m(*a, *b) for a, b in zip(wps, wps[1:])) < 3.0:
                wps = []                               # already there: just stop and wait
            queue.append(("hold", wps))
        return queue + [("lineup", fillet_latlon(rest, r, 2.0))]

    @staticmethod
    def _cut(path: list, dist_m: float, point: tuple) -> tuple:
        """Split ``path`` ``dist_m`` metres along it, at ``point``."""
        left = dist_m
        for i, (a, b) in enumerate(zip(path, path[1:])):
            d = geo.distance_m(*a, *b)
            if left <= d + 0.5:
                return path[:i + 1] + [point], [point] + path[i + 1:]
            left -= d
        return list(path), [point]

    def _turn_on_runway(self, pts: list) -> list:
        """After a back-taxi: if the path ends against the takeoff direction, turn round within the width."""
        fr = RunwayFrame(self.dep_rw)
        al = [fr.locate(*p)[0] for p in pts]
        if al[-1] >= al[-2]:
            return pts + self._runway_tail_points()
        radius = max(5.0, min(9.0, self.dep_rw.width_m / 2.0 - 3.0))
        top = radius + 21.0
        keep = list(pts)
        while len(keep) > 2 and fr.locate(*keep[-1])[0] < top + 45.0:
            keep.pop()

        def at(along: float, cross: float) -> tuple:
            return geo.offset(*fr.point(along), self.dep_rw.heading_true + 90.0, cross)

        loop = [at(top + 45.0, 0.0), at(top + 20.0, radius * 0.7), at(top, radius)]
        loop += [at(top - radius * math.sin(math.radians(a)), radius * math.cos(math.radians(a)))
                 for a in range(15, 181, 15)]
        loop += [at(top + 20.0, -radius * 0.7), at(top + 45.0, 0.0), at(top + 65.0, 0.0)]
        return keep + loop

    @staticmethod
    def _short_of_line(path: list, back_m: float = 8.0) -> list:
        """End the path ``back_m`` before the hold-short node, so the nose stays behind the painted line."""
        pts, left = list(path), back_m
        while len(pts) > 2:
            d = geo.distance_m(*pts[-2], *pts[-1])
            if d >= left:
                break
            left -= d
            pts.pop()
        if len(pts) >= 2:
            (a, b), (x, y) = pts[-2], pts[-1]
            d = geo.distance_m(a, b, x, y)
            if d > left:
                f = 1.0 - left / d
                pts[-1] = (a + (x - a) * f, b + (y - b) * f)
        return pts

    def _ph_taxi_out(self, st: State, dt: float) -> Controls:
        c = Controls()
        if self.sub == "":
            c = Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            for goal in ("clearance", "taxi"):
                self._ask_atc(goal)
            self._taxi_queue = self._plan_taxi_out(st)
            self.taxi = self._make("taxi")
            self.sub = "announce" if self.intercom is not None else "next"
            self._said, self._say_t = 0, 0.0
            c.parking_brake = False
            return c
        if self.guide is not None and self.phase == Phase.TAXI_OUT and self.sub in ("announce", "drive") \
                and self.guide.update(st, self.clearance.runway or self.dep_rw.ident):
            self._taxi_queue = self._plan_taxi_out(st)
            if self.sub == "drive":
                self._taxi_name, self.sub = "", "next"
        if self.sub == "announce":            # stand still: welcome the passengers, announce taxi
            self._say_t += dt
            if self._said < 2 and self._say_t >= 1.0 + 5.0 * self._said:
                self._said += 1
                self._event("announce", n=self._said)
                self.intercom()
            if self._said >= 2 and self._say_t >= 10.0 \
                    and ((not self._prompted() and not self._taxi_held()) or self._say_t >= 90.0):
                self.sub = "next"
            return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
        if self.sub == "next":
            if self._taxi_name == "hold" and self.phase == Phase.TAXI_OUT:
                self._taxi_name, self._hold_t, self.sub = "", 0.0, "holdshort"
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            if not self._taxi_queue:
                self.goto(Phase.TAKEOFF, "lined up")
                return Controls(parking_brake=False)
            name, wps = self._taxi_queue.pop(0)
            if name == "blocked":
                self._event("taxi_blocked", why="no taxiway data for this airport")
                self._emergency("taxi_blocked", "Kein Rollweg bekannt. Bitte selbst zur Piste rollen "
                                "(oder ALT+N im Spiel), dann uebernimmt der Pilot.", pause=False)
                self.sub = "blocked"
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            if name == "lineup" and "lineup" not in self._atc_done:
                self._atc_done.add("lineup")
                self._ask_atc("lineup")
                self._ask_atc("takeoff")
                if self.intercom is not None:
                    self.intercom()
            if len(wps) < 2:
                if name == "hold":
                    self._hold_t, self.sub = 0.0, "holdshort"
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            self.taxi.set_route(wps)
            self._taxi_name = name
            self._taxi_stuck_t = 0.0
            self.sub = "drive"
            return Controls(parking_brake=False)
        if self.sub == "holdshort":               # full stop before the holding position line
            return self._hold_wait(st, dt, "next")
        if self.sub == "blocked":                 # hands off: the user taxis, we watch for line-up
            if self._lined_up(st):
                self.goto(Phase.TAKEOFF, "lined up")
                return Controls(parking_brake=False)
            return Controls()                     # no commands at all: the user has the aircraft
        if self.sub == "drive":
            if self._wait_clearance(dt):
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            c = self.taxi.update(st, dt)
            if self.taxi.done:
                self.sub = "next"
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            self._taxi_watch(st, dt)
            if st.gs_kt < 0.5 and (c.throttle or 0.0) > 0.3 and not (c.brake_left or 0.0) > 0.05:
                self._breakaway_t += dt
                if self._breakaway_t > 16.0:       # still stuck: something is in the way, stop pushing
                    c.throttle, c.brake_left, c.brake_right = 0.0, 1.0, 1.0
                    if self._breakaway_t > 45.0:
                        self._breakaway_t = 0.0
                elif self._breakaway_t > 6.0:      # not moving: a little more power (thin air, friction)
                    c.throttle = min(0.6, c.throttle + 0.03 * (self._breakaway_t - 6.0))
                    c.parking_brake = False
            else:
                self._breakaway_t = 0.0
            return c
        return c

    def _hold_wait(self, st: State, dt: float, then: str) -> Controls:
        self._hold_t = self._hold_t + dt if st.gs_kt < 0.5 else 0.0
        if self._hold_t >= 20.0 and (not self._prompted() or self._hold_t >= 30.0):
            self._event("holdshort", stopped_s=round(self._hold_t))
            self.sub = then
        return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)

    def _taxi_watch(self, st: State, dt: float) -> None:
        s = self.taxi.status()
        if st.gs_kt < 0.5 and not getattr(s, "held", False):
            self._taxi_stuck_t += dt
        else:
            self._taxi_stuck_t = 0.0
        if self._taxi_stuck_t > 40.0:
            self._taxi_stuck_t = 0.0
            self._taxi_replans += 1
            self._event("taxi_stuck", n=self._taxi_replans, remaining=getattr(s, "remaining_m", None))
            if self._taxi_replans > 3:
                self._abort("taxi stuck")
                return
            # re-plan from here
            if self.phase == Phase.TAXI_OUT:
                self._taxi_queue = self._plan_taxi_out(st)
            else:
                self._taxi_queue = self._plan_taxi_in(st)
            self.sub = "next" if self.phase == Phase.TAXI_OUT else "wait"

    # ---------------------------------------------------------------- TAKEOFF
    def _centre_released_axes(self, cmd: Controls) -> None:
        """An axis keeps its last value in the sim: send centre once when we stop steering it."""
        for k in ("elevator", "aileron", "rudder"):
            v = getattr(cmd, k)
            if v is None and self._axes.get(k):
                setattr(cmd, k, 0.0)
                v = 0.0
            if v is not None:
                self._axes[k] = v

    def _prompted(self) -> bool:
        """True while the game's mission panel still asks for Enter (announcement not done yet)."""
        return bool(self.prompts is not None and self.prompts.pending)

    def _taxi_held(self) -> bool:
        """The mission panel says "Wait for clearance" or still wants the taxi call on the radio."""
        return bool(getattr(self.prompts, "taxi_hold", False))

    def _wait_clearance(self, dt: float, limit_s: float = 90.0) -> bool:
        """True: stand still. After ``limit_s`` we roll anyway, so a misread panel never traps us."""
        if not self._taxi_held():
            self._clear_wait, self._clear_skip = 0.0, False
            return False
        if self._clear_skip:
            return False
        if self._clear_wait == 0.0:
            self._event("taxi_wait_clearance")
        self._clear_wait += dt
        if self._clear_wait < limit_s:
            return True
        self._clear_skip = True
        self._event("taxi_clearance_timeout", waited_s=round(self._clear_wait))
        return False

    def _ph_takeoff(self, st: State, dt: float) -> Controls:
        if self.prompts is not None and self.ctl is None and st.on_ground and st.gs_kt < 3.0:
            self._takeoff_wait += dt              # lined up: let "announce takeoff" appear and be answered
            if self._takeoff_wait < 6.0 or (self._prompted() and self._takeoff_wait < 30.0):
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
        if self.ctl is None or self.sub == "":
            self.ctl = self._make("takeoff")
            self.sub = "roll"
            self._td_done = False
        c = self.ctl.step(st, dt)
        if self.ctl.done:
            s = self.ctl.status
            if getattr(self.ctl, "failed", False) or getattr(self.ctl, "rejected", False):
                self._abort("takeoff " + ("rejected: " if self.ctl.rejected else "failed: ")
                            + str(s.get("reason", "")))
            else:
                self._enter_enroute(st)
                self.goto(Phase.CLIMB, "airborne")
        return c

    # ---------------------------------------------------------------- ENROUTE
    def _follow_assigned_altitude(self) -> None:
        """ATC / Mission Steps name another altitude: fly that one (not while descending)."""
        alt = getattr(self.prompts, "altitude_ft", None)
        if self.diverting:                  # the old mission's altitude no longer applies
            return
        if (alt and alt != self._assigned_ft and 1500.0 <= alt <= 45000.0
                and self.phase in (Phase.CLIMB, Phase.CRUISE) and hasattr(self.ctl, "cruise_alt")):
            self._assigned_ft = alt
            self.plan.cruise_alt_ft = float(alt)
            self.ctl.set_cruise_alt(alt)
            self._event("assigned_altitude", alt_ft=alt)

    def _waypoints_ahead(self, st: State) -> list:
        """Drop plan waypoints already behind us: keep those closer to the destination than we are."""
        dest = (self.arr_rw.threshold_lat, self.arr_rw.threshold_lon)
        here = geo.distance_m(st.lat, st.lon, *dest)
        wps = list(self.plan.waypoints)
        for i, w in enumerate(wps):
            if geo.distance_m(w.lat, w.lon, *dest) < here - 1852.0:
                return wps[i:]
        return []

    def _enter_enroute(self, st: State, from_here: bool = False) -> None:
        wps = self._waypoints_ahead(st) if from_here else list(self.plan.waypoints)
        kept = len(wps)
        if wps:
            fl = (wps[-1].lat, wps[-1].lon)
        else:
            fl = (st.lat, st.lon)
        wps += plan_arrival(self.ac, self.arr_rw, fl[0], fl[1])
        self._wps_enroute = wps
        if self.bus is not None:
            try:
                self.bus.set_route_fixes(wps[kept:])
            except Exception:  # noqa: BLE001
                pass
        self.ctl = self._make("enroute", waypoints=wps)
        self._wp_i = 0

    def _ph_enroute_common(self, st: State, dt: float) -> Controls:
        self._follow_assigned_altitude()
        err = getattr(self.ctl, "status", {}).get("alt_err_ft", 0.0)      # target minus altitude
        if self.phase == Phase.CRUISE and abs(err) > 300.0 and st.vs_fpm * (1 if err > 0 else -1) < -300.0:
            self._rate_urgent_until = max(self._rate_urgent_until, st.t + 15.0)     # 1x while flying away from it
        c = self.ctl.step(st, dt)
        ph = {"climb": Phase.CLIMB, "cruise": Phase.CRUISE, "descent": Phase.DESCENT}.get(
            self.ctl.phase, self.phase)
        if ph != self.phase and self.phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT):
            self.goto(ph, "enroute")
            if ph == Phase.DESCENT:
                self._ask_atc("approach", blocking=False)
        if self.ctl.done:
            self.ctl = self._make("approach")
            self._td_done = False
            self._ask_atc("landing", blocking=False)
            self.goto(Phase.APPROACH, "final fix reached")
        return c

    _ph_climb = _ph_cruise = _ph_descent = _ph_enroute_common

    # ---------------------------------------------------------------- forced / emergency landing
    def request_divert(self, emergency: bool = False) -> bool:
        """Land at the nearest suitable airport. Thread safe; the flight loop does the work.
        False when a divert is already running or the flight is over."""
        with self._divert_lock:
            if self.phase in (Phase.DONE, Phase.ABORT) or self._divert_req is not None \
                    or self._divert_found is not None \
                    or (self._divert_thread is not None and self._divert_thread.is_alive()):
                return False
            self._divert_req = (bool(emergency),)
            return True

    def _divert_say(self, level: str, text: str, why: str = "") -> None:
        self._divert_texts = (text, why or "Notlandung: Simulationsrate bleibt auf 1x.")
        self.mind.decide("warn", text, why=why)
        self.log.event(self.state.t if self.state else 0.0, "divert_info", phase=self.phase.value, text=text)
        log.warning("divert: %s", text)
        if self.bus is not None:
            self.bus.push_event(level, text[:200])
            self.bus.raise_alarm("divert", "warn", text[:200], sound=True)

    def _divert_tick(self, st: State) -> None:
        with self._divert_lock:
            req, self._divert_req = self._divert_req, None
            found, self._divert_found = self._divert_found, None
        if found is not None:
            self._divert_apply(st, found)
        if req is None:
            return
        if st.on_ground or self.phase not in AIR_PHASES:
            if self.phase == Phase.TAKEOFF:          # ask again as soon as we are flying
                with self._divert_lock:
                    self._divert_req = req
                return
            self._divert_say("warn", "Notlandung nicht möglich: das Flugzeug ist am Boden.")
            self._divert_texts = None
            return
        if self.phase == Phase.LANDING and st.alt_agl_ft < 300.0:
            self._divert_say("warn", "Schon kurz vor dem Aufsetzen, ich lande hier auf Piste "
                             f"{self.arr_rw.ident}.")
            return
        emergency = req[0] or self.engine_out
        self.diverting = True
        self.rate.force_one(st.t)
        self.rate.user_rate = min(self.rate.user_rate, 1.0)
        if st.sim_rate > 1.0 + 1e-6:
            self.sim.set_sim_rate(1.0)
        self._divert_say("warn", "Notlandung: ich suche den nächsten geeigneten Flughafen.")
        wind = None
        try:
            from . import weather as wx
            w = wx.read_weather(self.sim)            # here: the sim link belongs to this thread
            if w.valid:
                wind = (w.wind_dir, w.wind_kt)
        except Exception:  # noqa: BLE001
            log.debug("no wind", exc_info=True)
        args = (st.lat, st.lon, wind, st.alt_msl_ft - st.alt_agl_ft, emergency)
        if self.atc_async:
            self._divert_thread = threading.Thread(target=self._divert_search, args=args, daemon=True)
            self._divert_thread.start()
        else:
            self._divert_search(*args)

    def _divert_search(self, lat: float, lon: float, wind, ground_ft: float, emergency: bool) -> None:
        """Worker: candidates, then the radio. Only hands a result to the flight loop."""
        try:
            if self.airports is None:
                self.airports = dv.default_source(self.sim)
            cands = self.airports.candidates(self.ac, lat, lon, wind, ground_ft,
                                             extra_runways=(self.plan.arr_runway, self.plan.dep_runway))
        except Exception as e:  # noqa: BLE001
            self.log.error(self.state.t if self.state else 0.0, f"divert search: {e}", e)
            cands = []
        found = dict(cand=None, radio="", emergency=emergency, asked=[])
        if cands:
            found.update(cand=cands[0], radio="none")
            if emergency:                            # fly there first, tell ATC afterwards
                with self._divert_lock:
                    self._divert_found = dict(found)
                found["radio"] = self._ask_divert(cands[0], True)[0]
                self._event("divert_radio", icao=cands[0].icao, answer=found["radio"])
                return
            for c in cands[:3]:
                if c.too_short and c is not cands[0]:
                    break
                status, text = self._ask_divert(c, False)
                found["asked"].append((c.icao, status))
                self._event("divert_radio", icao=c.icao, answer=status, text=text)
                if status == "approved":
                    found.update(cand=c, radio="approved")
                    break
                found["radio"] = status
                if isinstance(self.atc, NullAtc):
                    break
        with self._divert_lock:
            self._divert_found = found

    def _ask_divert(self, cand, emergency: bool) -> tuple:
        ask = getattr(self.atc, "ask_divert", None)
        if ask is None:
            return "no_answer", None

        def note(opts):
            self._event("divert_menu", icao=cand.icao, options=" | ".join(o.text for o in opts)[:160])
        try:
            with self._atc_lock:
                return ask(cand.icao, emergency, note)
        except Exception as e:  # noqa: BLE001
            self.log.error(self.state.t if self.state else 0.0, f"atc divert: {e}", e)
            return "no_answer", None

    def _divert_apply(self, st: State, found: dict) -> None:
        c = found["cand"]
        self.divert_result = dict(icao=c.icao if c else None, runway=c.runway.ident if c else None,
                                  radio=found["radio"], asked=found["asked"])
        if st.on_ground or self.phase not in AIR_PHASES:
            return
        if c is None or (c.too_short and not found["emergency"]):
            self._divert_say("warn", "Kein Flughafen mit ausreichend langer Piste gefunden. Ich fliege "
                             f"weiter nach {self.plan.destination or self.arr_rw.icao}.")
            return
        rw = c.runway
        radio = {"approved": "Landung genehmigt", "refused": "Funk hat abgelehnt, ich lande trotzdem",
                 "not_listed": "Flughafen nicht im Funkmenü, ich lande trotzdem",
                 "no_option": "Keine passende Funkoption, ich lande trotzdem",
                 "no_answer": "Keine Antwort vom Funk, ich lande trotzdem",
                 "none": "Funkmeldung folgt, ich fliege sofort hin"}.get(found["radio"], "ohne Funkantwort")
        text = (f"Notlandung in {c.icao}, {c.dist_nm:.0f} NM, Piste {rw.ident} ({c.length_m:.0f} m). "
                f"Funk: {radio}.")
        why = "Nächster geeigneter Flughafen"
        why += ", befestigte Piste" if c.paved else ", unbefestigte Piste" if c.paved is False else ""
        if c.headwind_kt >= 3.0:
            why += f", {c.headwind_kt:.0f} kt Gegenwind"
        if c.too_short:
            why = "Achtung: die Piste ist eigentlich zu kurz, es gibt keine längere in der Nähe"
        if self.engine_out and self.ac.engines <= 1:
            reach = st.alt_agl_ft * geo.M_PER_FT * float(self.ac.extra.get("glide_ratio", 9.0)) * 0.8
            if geo.distance_m(st.lat, st.lon, rw.threshold_lat, rw.threshold_lon) > reach:
                self._divert_say("warn", f"{c.icao} ist im Gleitflug nicht erreichbar, ich gleite weiter "
                                 f"zur Piste {self.arr_rw.ident}.")
                return
        self._divert_say("warn", text, why + ".")
        same = (rw.ident == self.arr_rw.ident
                and geo.distance_m(rw.threshold_lat, rw.threshold_lon,
                                   self.arr_rw.threshold_lat, self.arr_rw.threshold_lon) < 100.0)
        if same and self.phase in (Phase.DESCENT, Phase.APPROACH, Phase.LANDING):
            return                                   # already on the way down to exactly this runway
        self._event("divert", to=rw.ident, icao=c.icao)
        self.arr_rw = self.plan.arr_runway = rw
        self.plan.destination = c.icao
        self.plan.parking_lat = self.plan.parking_lon = 0.0
        self.arr_graph = c.graph
        self.clearance = ParsedClearance()
        if self.guide is not None:
            self.guide.reset()
        self.go_arounds, self.sub, self._td_done = 0, "", False
        self._prog = None
        self.plan.waypoints = []
        if self.engine_out and self.ac.engines <= 1:
            self.ctl = self._make("glide")
            self.goto(Phase.APPROACH, f"emergency glide to {c.icao}")
            self.sub = "glide"
        else:
            alt = 100.0 * round(st.alt_msl_ft / 100.0)
            fix_nm = default_final_fix_nm(self.ac)
            fix_alt = glide_alt_ft(self.ac, rw, -fix_nm * NM)
            self.plan.cruise_alt_ft = max(alt, 100.0 * math.ceil(fix_alt / 100.0))
            self.plan.waypoints = self._divert_extension(st, rw, fix_nm, max(alt - fix_alt, 0.0))
            self._enter_enroute(st)
            self.goto(Phase.CRUISE, f"emergency landing at {c.icao}")
            self._phase_t = 0.0
        self.mind.attach(self.plan, self.ac)
        if self.bus is not None:
            self.bus.set_plan(self.plan)

    def _divert_extension(self, st: State, rw: Runway, fix_nm: float, loss_ft: float) -> list:
        """Too close to get down on a straight line: one extra waypoint further out."""
        gs = max(st.gs_kt, 60.0)
        vs = max(300.0, min(5.3 * gs, 0.85 * max_descent_for(self.ac)))
        need_nm = loss_ft / vs * gs / 60.0 + 2.0
        fr = RunwayFrame(rw)
        f_lat, f_lon = fr.point(-fix_nm * NM)
        have_nm = geo.distance_m(st.lat, st.lon, f_lat, f_lon) / NM
        if need_nm <= have_nm + 1.0:
            return []
        out_nm = min(max((need_nm - have_nm) / 2.0 + 2.0, 3.0), 25.0)
        _, cross = fr.locate(st.lat, st.lon)
        brg = geo.wrap360(rw.heading_true + 180.0 + (-45.0 if cross >= 0 else 45.0))
        la, lo = geo.offset(f_lat, f_lon, brg, out_nm * NM)
        return [Waypoint(la, lo, name="DESC")]

    # ---------------------------------------------------------------- APPROACH / go-around
    def _go_around(self, reason: str) -> None:
        st = self.state
        if self.sub == "goaround" or self.engine_out:
            return
        self.go_arounds += 1
        self._ga_reason = reason
        self._event("go_around", reason=reason, n=self.go_arounds)
        self.rate.force_one(st.t if st else 0.0)
        self._rate_urgent_until = (st.t if st else 0.0) + 90.0
        if st is not None and st.sim_rate > 1.0 + 1e-6:
            self._emergency("go_around", "Go-around, sim rate lowered to 1x", pause=False)
        if self.go_arounds > self.max_go_arounds and self.divert_hook is not None:
            new = None
            try:
                new = self.divert_hook(self)
            except Exception as e:  # noqa: BLE001
                self.log.error(st.t, "divert hook failed", e)
            if new is not None:
                self._divert(new)
                return
        if self.go_arounds > self.hard_go_around_limit:
            if self.bus is None:
                self._abort("go-around limit reached")
                return
            self._emergency("handover", "Landung nach %d Versuchen nicht gelungen. Spiel pausiert: jetzt "
                            "landest du selbst." % self.go_arounds, pause=True)
            self._finish(True, "handover: land it yourself")
            return
        self.ctl = self._make("goaround")
        self._td_done = False
        if self.phase in (Phase.LANDING, Phase.ROLLOUT):
            self.goto(Phase.APPROACH, "go-around")
        self.sub = "goaround"

    def _divert(self, new_rw: Runway) -> None:
        """Hook returned an alternate runway: fly a fresh arrival to it."""
        st = self.state
        self._event("divert", to=new_rw.ident, icao=new_rw.icao)
        self.arr_rw = new_rw
        self.plan.arr_runway = new_rw
        self.plan.destination = new_rw.icao or self.plan.destination
        self.plan.waypoints = []
        self.go_arounds = 0
        self.sub = ""
        self._enter_enroute(st)
        self.goto(Phase.CLIMB, "divert")

    def _start_pattern(self, st: State) -> None:
        """After a go-around: fly a fresh arrival (lead-in + final fix) back to the glidepath."""
        wps = plan_arrival(self.ac, self.arr_rw, st.lat, st.lon)
        ialt = wps[-1].alt_ft or (self.arr_rw.elevation_ft + 2000.0)
        self.ctl = self._make("enroute", waypoints=wps, cruise_alt_ft=max(st.alt_msl_ft, ialt),
                              end_alt_ft=ialt)
        self.sub = "pattern"
        self._event("pattern", n=self.go_arounds, fix_alt=ialt)

    def _ph_approach(self, st: State, dt: float) -> Controls:
        if self.sub == "goaround":
            c = self.ctl.step(st, dt)
            if self.ctl.done:
                self._start_pattern(st)
            return c
        if self.sub == "glide":
            c = self.ctl.step(st, dt)
            if self.ctl.done:
                self.sub = ""
                self.ctl = self._make("landing")
                self.goto(Phase.LANDING, "engine out: handover to landing")
            return c
        if self.sub == "pattern":
            c = self.ctl.step(st, dt)
            if self.ctl.done:
                self.sub = ""
                self.ctl = self._make("approach")
                self._event("reapproach", n=self.go_arounds)
            return c
        c = self.ctl.step(st, dt)
        if self.ctl.done:
            if getattr(self.ctl, "go_around", False):
                self._go_around(self.ctl.status.get("go_around_reason", "unstable"))
            else:
                self.ctl = self._make("landing")
                self.goto(Phase.LANDING, "stabilised")
        return c

    def _ph_landing(self, st: State, dt: float) -> Controls:
        c = self.ctl.step(st, dt)
        s = self.ctl.status
        if self.ctl.done:
            if getattr(self.ctl, "go_around", False):
                if self.engine_out:                       # no power for a go-around: land it
                    self.ctl = self._make("landing")
                    return c
                self._go_around(s.get("go_around_reason", "landing"))
                return c
            self._collect_touchdown(s)
            self.goto(Phase.ROLLOUT, "touchdown")
        elif s.get("phase") == "rollout":
            self._collect_touchdown(s)
            self.goto(Phase.ROLLOUT, "touchdown")
        return c

    def _collect_touchdown(self, s: dict) -> None:
        if "td_sink_fpm" in s:
            self.touchdown.update(sink_fpm=s["td_sink_fpm"], ias_kt=s.get("td_ias"), pitch=s.get("td_pitch"),
                                  bank=s.get("td_bank"), along_m=s.get("td_along_m"),
                                  cross_m=s.get("td_cross_m"), hdg_err=s.get("td_hdg_err"),
                                  bounced=bool(s.get("bounces")))
            if not self._td_done:
                self._td_done = True
                self.log.touchdown(self.state.t, self.touchdown)
                self._push_td()

    # ---------------------------------------------------------------- ROLLOUT
    def _ph_rollout(self, st: State, dt: float) -> Controls:
        c = self.ctl.step(st, dt)
        self._collect_touchdown(self.ctl.status)
        if self.ctl.status.get("bounces"):
            self.touchdown["bounced"] = True
        if getattr(self.ctl, "go_around", False) and not st.on_ground:
            self._go_around("bounce/float")
            return c
        if self.ctl.done or (st.on_ground and st.gs_kt < 1.0 and self._phase_t > 3.0):
            c = Controls(throttle=0.0, brake_left=1.0, brake_right=1.0, flaps=0.0)
            if self.do_taxi_in:
                self.goto(Phase.TAXI_IN, "rollout complete")
            else:
                self.goto(Phase.SHUTDOWN, "rollout complete")
        return c

    # ---------------------------------------------------------------- TAXI IN
    def _plan_taxi_in(self, st: State) -> list:
        g = self.arr_graph
        if g is None or not g.nodes:
            return []
        r = self._taxi_radius()
        pos = (st.lat, st.lon)
        start = self._start_node(g, st)
        spot = None
        if self.plan.parking_lat or self.plan.parking_lon:
            best, bd = None, 1e18
            for n in g.parking_spots():
                d = geo.distance_m(self.plan.parking_lat, self.plan.parking_lon, n.lat, n.lon)
                if d < bd:
                    best, bd = n.id, d
            spot = best if bd < 200.0 else None
        route = g.route_to_parking(start, spot)
        if not route:
            route = g.route_to_parking(start, None)
        if not route:
            return []
        pts = g.route_latlon(route)
        if geo.distance_m(*pos, *pts[0]) > 3.0:
            pts = [pos] + pts
        queue, done = [], 0.0
        for d, point, at_node, _ in g.runway_stops(pts):       # runways to cross on the way in
            if d - done < 30.0:
                continue
            seg, pts = self._cut(pts, d - done, point)
            done = d
            wps = fillet_latlon(seg, r, 2.0)
            queue.append(("hold", self._short_of_line(wps) if at_node else wps))
        return queue + [("parking", fillet_latlon(pts, r, 2.0))]

    def _ph_taxi_in(self, st: State, dt: float) -> Controls:
        if self.sub == "":
            self.taxi = self._make("taxi")
            self.sub = "wait"
            self._ask_atc("vacated")
            self._ask_atc("parking")
            self._taxi_queue = self._plan_taxi_in(st)
            if not self._taxi_queue:
                self._event("no_taxi_in", why="no graph/route: stopping where we are")
            return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0, flaps=0.0,
                            parking_brake=False)
        if self.sub == "wait":
            if not self._taxi_queue:
                if st.gs_kt < 1.0:
                    self.goto(Phase.SHUTDOWN, "stopped (no taxi route)")
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            name, wps = self._taxi_queue.pop(0)
            if len(wps) < 2:
                self.goto(Phase.SHUTDOWN, "no route")
                return Controls()
            self.taxi.set_route(wps)
            self._taxi_name = name
            self._taxi_stuck_t = 0.0
            self.sub = "drive"
            return Controls(flaps=0.0, parking_brake=False)
        if self.sub == "drive":
            if self._wait_clearance(dt):
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            c = self.taxi.update(st, dt)
            if self.taxi.done:
                if self._taxi_name == "hold":
                    self._hold_t, self.sub = 0.0, "holdshort"
                    return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
                self.goto(Phase.SHUTDOWN, "parked")
                return Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            self._taxi_watch(st, dt)
            return c
        if self.sub == "holdshort":
            return self._hold_wait(st, dt, "wait")
        return Controls()

    # ---------------------------------------------------------------- SHUTDOWN
    def _ph_shutdown(self, st: State, dt: float) -> Controls:
        c = Controls(throttle=0.0, brake_left=1.0, brake_right=1.0, parking_brake=True)
        if self._seq is None or self.sub == "":
            self._seq = _Sequence(self.sim, list(self.ac.shutdown_sequence or _AUTO_SHUTDOWN))
            self.sub = "seq"
        self._seq.tick(st.t)
        if self._seq.finished:
            if not st.engine_running:
                self._finish(True, "shutdown complete")
            elif self._phase_t > 60.0:
                self._finish(True, "engine still running after shutdown sequence")
            elif int(self._phase_t) % 15 == 0 and self.sub == "seq":
                try:
                    self.sim.event("ENGINE_AUTO_SHUTDOWN")
                except Exception:  # noqa: BLE001
                    pass
        return c
