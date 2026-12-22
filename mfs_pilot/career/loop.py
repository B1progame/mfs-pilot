"""Hands-off career money farming loop.

One iteration (``CareerLoop.run_one``):
  hub -> contract board -> accept best pay/hour -> planner / aircraft / fuel (FlightplanStateMachine)
  -> wait until the sim is really in flight -> build a ``Plan`` -> run the ``Pilot`` -> results screen
  (parse credits) -> back to the hub -> server-sync check (balance rose) -> next contract.

NOTHING in the UI half of this file has been validated against the real MSFS 2024 UI. What needs
live calibration (see also the debug_dir screenshots of ``CareerUi``):
  * every anchor / button label in ``career/ui.py`` and ``career/flightplan_ui.py`` (EN + DE guesses)
  * ``FlightplanStateMachine`` cannot set departure / destination by itself; it relies on the
    accepted contract pre-filling the planner. If the planner is incomplete the flight is skipped
    through the error recovery path (``PlanNeeded``).
  * the balance read-back used for the server-sync check is an OCR heuristic (see ``read_balance``)
  * ``_recover`` presses Escape and tries a few button labels; abandoning a mid-air mission is a
    guess at the in-game pause menu.
Stop conditions: ``max_flights``, ``max_hours`` (sim wall hours), a stop file (default ``STOP`` in
the working dir; delete it to run again), the F12 kill switch of ``ui.input.InputController`` (any
input call raises ``KillSwitch``), too many consecutive errors, failed server sync (strict mode).
"""
from __future__ import annotations

import json
import logging
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

from ..geo import bearing_deg, offset
from ..types import Plan, Runway, Waypoint
from ..ui.ocr import find_text
from .flightplan_ui import FP_BUTTONS, FlightplanStateMachine, PlanInfo
from .ui import ScreenId, parse_all_money

log = logging.getLogger("mfs_pilot.career")

BALANCE_KEYWORDS = ("balance", "funds", "credits", "cash", "guthaben", "kontostand", "kredit", "vermogen")


class CareerError(RuntimeError):
    pass


class PlanNeeded(CareerError):
    """The flight planner is incomplete (needs departure/destination); cannot be clicked yet."""


@dataclass
class FlightResult:
    ok: bool = False
    reason: str = ""
    reward: Optional[int] = None
    minutes: float = 0.0
    contract: str = ""
    synced: Optional[bool] = None
    phase: str = ""


@dataclass
class CareerStats:
    flights: int = 0
    ok: int = 0
    failed: int = 0
    credits: int = 0
    wall_s: float = 0.0
    stop_reason: str = ""
    results: list = field(default_factory=list)

    @property
    def credits_per_hour(self) -> float:
        return self.credits / (self.wall_s / 3600.0) if self.wall_s > 1 else 0.0


def runway_from_graph(graph, ident: str, icao: str = "") -> Optional[Runway]:
    """Runway data from a TaxiGraph (facility reader or profiles/airports cache)."""
    rw = graph.runways.get(ident) if graph is not None else None
    if not rw:
        return None
    hdg, ln = float(rw["heading"]), float(rw["length_m"])
    far = offset(rw["lat"], rw["lon"], hdg, ln)
    return Runway(icao=icao or graph.icao, ident=ident, threshold_lat=rw["lat"], threshold_lon=rw["lon"],
                  heading_true=hdg, length_m=ln, width_m=float(rw.get("width_m", 30.0)),
                  elevation_ft=float(rw.get("alt_m", 0.0)) / 0.3048, far_lat=far[0], far_lon=far[1])


def best_runway_for_wind(graph, wind_from_deg: Optional[float]) -> Optional[str]:
    """Longest runway end, preferring the one with the most headwind when the wind is known."""
    if graph is None or not graph.runways:
        return None
    import math

    def score(rw):
        s = rw["length_m"] / 1000.0
        if wind_from_deg is not None:
            s += 3.0 * math.cos(math.radians(rw["heading"] - wind_from_deg))
        return s
    return max(graph.runways.values(), key=score)["ident"]


class PlanBuilder:
    """Build a ``Plan`` from the planner read-out (PlanInfo) and whatever data is available.

    Runway source priority: ``graphs`` ({ICAO: TaxiGraph}, e.g. from facility.get_graph) ->
    ``runways`` ({ICAO: [Runway,...]} user supplied JSON) -> synthetic runway estimated from the GPS
    flight plan SimVars (UNVERIFIED: only good enough to head the right way; a warning is logged).
    ``graph_loader(icao)`` is called lazily when an ICAO has no graph yet.
    """

    def __init__(self, graphs: Optional[dict] = None, runways: Optional[dict] = None,
                 graph_loader: Optional[Callable[[str], object]] = None, default_cruise_ft: float = 5500.0):
        self.graphs = graphs or {}
        self.runways = runways or {}
        self.graph_loader = graph_loader
        self.default_cruise_ft = default_cruise_ft

    def graph(self, icao: str):
        icao = icao.upper()
        if icao not in self.graphs and self.graph_loader is not None:
            try:
                self.graphs[icao] = self.graph_loader(icao)
            except Exception as e:  # noqa: BLE001
                log.warning("graph loader failed for %s: %s", icao, e)
                self.graphs[icao] = None
        return self.graphs.get(icao)

    def _runway(self, icao: str, ident: str, wind_from: Optional[float], prefer_pos=None):
        g = self.graph(icao)
        ident = (ident or "").upper()
        if g is not None:
            if not ident or ident not in g.runways:
                ident = best_runway_for_wind(g, wind_from) or ident
            r = runway_from_graph(g, ident, icao)
            if r:
                return r
        for r in self.runways.get(icao.upper(), []):
            if not ident or r.ident.upper() == ident:
                return r
        return None

    def build(self, sim, info: PlanInfo, st=None) -> Plan:
        st = st or sim.read()
        wind_from = None
        try:
            wind_from = sim.read_var("AMBIENT WIND DIRECTION", "degrees")
        except Exception:  # noqa: BLE001
            pass
        origin = info.origin or ""
        dest = info.destination or ""
        dep = self._runway(origin, info.dep_runway, wind_from) if origin else None
        arr = self._runway(dest, info.arr_runway, wind_from) if dest else None
        wps: list = []
        dest_pos = None
        if dep is None or arr is None:
            gps = _gps_route(sim)
            if gps:
                wps = [Waypoint(la, lo, name=f"WP{i}") for i, (la, lo) in enumerate(gps[:-1])]
                dest_pos = gps[-1]
        if dep is None:
            # we are standing on the departure runway/apron: use own position + heading
            dep = Runway(icao=origin, ident=info.dep_runway or "00", threshold_lat=st.lat,
                         threshold_lon=st.lon, heading_true=st.heading_true, length_m=1500.0,
                         elevation_ft=st.alt_msl_ft)
            log.warning("no departure runway data for %s: using current position/heading", origin)
        if arr is None:
            if dest_pos is None:
                raise CareerError(f"no runway data for destination {dest!r} and no GPS flight plan")
            prev = (wps[-1].lat, wps[-1].lon) if wps else (st.lat, st.lon)
            hdg = bearing_deg(prev[0], prev[1], dest_pos[0], dest_pos[1])
            arr = Runway(icao=dest, ident=info.arr_runway or "00", threshold_lat=dest_pos[0],
                         threshold_lon=dest_pos[1], heading_true=hdg, length_m=1500.0,
                         elevation_ft=dep.elevation_ft)
            arr.far_lat, arr.far_lon = offset(dest_pos[0], dest_pos[1], hdg, arr.length_m)
            log.warning("no arrival runway data for %s: SYNTHETIC runway from GPS destination", dest)
        cruise = float(info.cruise_alt_ft or self.default_cruise_ft)
        g = self.graph(dest) if dest else None
        plat = plon = 0.0
        if g is not None and g.parking_spots():
            sp = g.parking_spots()[0]
            plat, plon = sp.lat, sp.lon
        return Plan(origin=origin, destination=dest, dep_runway=dep, arr_runway=arr,
                    cruise_alt_ft=cruise, waypoints=wps, parking_lat=plat, parking_lon=plon)


def _gps_route(sim) -> list:
    """(lat, lon) points of the loaded GPS flight plan from SimVars. Only next waypoint + final
    destination are readable without index stepping: UNVERIFIED live."""
    def rv(n, u="degrees"):
        try:
            v = sim.read_var(n, u)
        except Exception:  # noqa: BLE001
            return None
        return v
    out = []
    nla, nlo = rv("GPS WP NEXT LAT"), rv("GPS WP NEXT LON")
    if nla and nlo:
        out.append((nla, nlo))
    dla, dlo = rv("GPS FLIGHT PLAN WP DEST LAT") or rv("GPS WP NEXT LAT"), rv("GPS FLIGHT PLAN WP DEST LON")
    if dla and dlo and (not out or (dla, dlo) != out[-1]):
        out.append((dla, dlo))
    return out


class CareerLoop:
    def __init__(self, sim, ui, make_pilot: Callable, plan_builder=None, *,
                 fp_factory: Callable = FlightplanStateMachine, stop_file: str = "STOP",
                 max_flights: Optional[int] = None, max_hours: Optional[float] = None,
                 kill_check: Optional[Callable[[], bool]] = None,
                 sleep: Callable[[float], None] = time.sleep, clock: Callable[[], float] = time.monotonic,
                 journal: Optional[str] = None, max_errors: int = 4, server_sync: str = "strict",
                 sync_timeout: float = 90.0, inflight_timeout: float = 300.0, planner_steps: int = 80,
                 board_steps: int = 40, results_timeout: float = 120.0,
                 restart_hook: Optional[Callable[[], bool]] = None, poll: float = 1.0, bus=None,
                 setup_info: Optional[dict] = None):
        """make_pilot(plan) -> object with run() returning a summary (``ok``, ``reason``, ``sim_s``).
        server_sync: 'strict' stop if the balance did not rise | 'warn' | 'off'."""
        self.sim, self.ui = sim, ui
        self.make_pilot = make_pilot
        self.plan_builder = plan_builder or PlanBuilder()
        self.fp_factory = fp_factory
        self.stop_file = Path(stop_file) if stop_file else None
        self.max_flights, self.max_hours = max_flights, max_hours
        self.kill_check = kill_check
        self._sleep, self._clock = sleep, clock
        self.journal = Path(journal) if journal else None
        self.max_errors = max_errors
        self.server_sync = server_sync
        self.sync_timeout, self.inflight_timeout = sync_timeout, inflight_timeout
        self.planner_steps, self.board_steps, self.results_timeout = planner_steps, board_steps, results_timeout
        self.restart_hook = restart_hook
        self.poll = poll
        self.stats = CareerStats()
        self._items: list = []
        self._consec_errors = 0
        self._t0 = 0.0
        self.stop_requested = False
        self.bus = bus
        self.setup_info = setup_info or {}
        self._last_grade = ""
        self._ingame_grade = ""
        self._notes = []
        self._job = ""

    # ---------------------------------------------------------------- dashboard
    def _pub(self, next_action: str = "") -> None:
        if self.bus is None:
            return
        st = self.stats
        wall = (self._clock() - self._t0) if self._t0 else st.wall_s
        self.bus.set_career_stats(credits_session=st.credits,
                                  income_per_hour=round(st.credits / (wall / 3600.0)) if wall > 1 else 0,
                                  flights=st.flights, last_grade=self._last_grade, job=self._job[:120],
                                  next_action=next_action, ingame_grade=self._ingame_grade,
                                  recent_notes=list(self._notes))

    def _poll_commands(self) -> None:
        if self.bus is None:
            return
        for c in self.bus.pop_commands():
            if c["name"] in ("stop", "kill"):
                self.stop_requested = True
                if c["name"] == "kill":
                    raise _Killed()

    # ---------------------------------------------------------------- stop handling
    def should_stop(self) -> str:
        if self.stop_requested:
            return "stop requested"
        if self.stop_file is not None and self.stop_file.exists():
            return f"stop file {self.stop_file} present"
        if self.max_flights is not None and self.stats.flights >= self.max_flights:
            return "max flights reached"
        if self.max_hours is not None and (self._clock() - self._t0) / 3600.0 >= self.max_hours:
            return "max hours reached"
        return ""

    def _check_kill(self) -> None:
        if self.kill_check is not None and self.kill_check():
            raise _Killed()
        mouse = getattr(self.ui, "mouse", None)
        chk = getattr(mouse, "check_kill", None)
        if chk is not None:
            try:
                chk()
            except Exception as e:  # KillSwitch from ui.input
                raise _Killed() from e

    # ---------------------------------------------------------------- main loop
    def run(self) -> CareerStats:
        self._t0 = self._clock()
        if self.bus is not None:
            self.bus.set_setup(**self.setup_info)
            self._pub("starting")
        try:
            while True:
                reason = self.should_stop()
                if reason:
                    self.stats.stop_reason = reason
                    break
                self._check_kill()
                self._poll_commands()
                if self.stop_requested:
                    self.stats.stop_reason = "stop requested"
                    break
                try:
                    res = self.run_one()
                    self._consec_errors = 0
                except _Killed:
                    raise
                except Exception as e:  # noqa: BLE001
                    if type(e).__name__ == "KillSwitch":
                        raise _Killed() from e
                    log.exception("flight failed")
                    res = FlightResult(ok=False, reason=f"{type(e).__name__}: {e}")
                    self._consec_errors += 1
                    self._record(res)
                    if self._consec_errors >= self.max_errors:
                        self.stats.stop_reason = f"{self._consec_errors} consecutive errors: {res.reason}"
                        break
                    self._recover()
                    continue
                self._record(res)
                if res.synced is False and self.server_sync == "strict":
                    self.stats.stop_reason = "server sync not confirmed (reward not visible in the hub)"
                    break
        except _Killed:
            self.stats.stop_reason = "kill switch"
        self.stats.wall_s = self._clock() - self._t0
        self._pub("stopped: " + self.stats.stop_reason)
        return self.stats

    def _record(self, res: FlightResult) -> None:
        st = self.stats
        st.flights += 1
        st.results.append(res)
        if res.ok:
            st.ok += 1
            st.credits += res.reward or 0
        else:
            st.failed += 1
        st.wall_s = self._clock() - self._t0
        rec = {"wall": time.time(), "flight": st.flights, "ok": res.ok, "reason": res.reason,
               "reward": res.reward, "minutes": round(res.minutes, 1), "contract": res.contract[:200],
               "synced": res.synced, "credits_total": st.credits,
               "credits_per_hour": round(st.credits_per_hour)}
        log.info("flight %d: %s", st.flights, rec)
        self._pub("next contract")
        if self.bus is not None:
            self.bus.push_event("info" if res.ok else "warn",
                                f"Flight {st.flights}: {'ok' if res.ok else 'failed'} reward={res.reward} {res.reason}")
        if self.journal is not None:
            self.journal.parent.mkdir(parents=True, exist_ok=True)
            with open(self.journal, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")

    # ---------------------------------------------------------------- one flight
    def run_one(self) -> FlightResult:
        res = FlightResult()
        t_start = self._clock()
        self._pub("reading balance")
        balance_before = self.read_balance()
        self._goto_board()
        card = self.ui.accept_best_contract()
        if card is None:
            raise CareerError("no contract found on the board")
        res.contract = getattr(card, "text", "")
        self._job = res.contract
        self._pub("planner")
        info = self._run_planner()
        self._wait_in_flight()
        plan = self.plan_builder.build(self.sim, info)
        pilot = self.make_pilot(plan)
        self._pub("flying")
        summary = pilot.run()
        td = getattr(summary, "touchdown", None) or {}
        if td.get("sink_fpm") is not None:
            from .. import logbook as _lb
            self._last_grade = _lb.grade_touchdown(td["sink_fpm"], td.get("cross_m"), bool(td.get("bounced")))
        res.ok = bool(getattr(summary, "ok", False))
        res.reason = getattr(summary, "reason", "")
        res.phase = str(getattr(getattr(summary, "phase", ""), "value", getattr(summary, "phase", "")))
        res.minutes = (self._clock() - t_start) / 60.0
        if not res.ok:
            raise CareerError(f"pilot did not finish cleanly: {res.reason}")
        self._ingame_grade = ""
        res.reward = self._collect_results()
        res.synced = self._confirm_sync(balance_before, res.reward)
        self._finish_note(pilot, summary, res)
        return res

    def _finish_note(self, pilot, summary, res) -> None:
        """Rewrite the flight note with career data (credits, hourly rate, in-game grade). Never raises."""
        try:
            from .. import logbook as _lb
            path = getattr(summary, "log_path", None)
            if not path:
                return
            st = self.stats
            hourly = round((st.credits + (res.reward or 0)) / (max(self._clock() - self._t0, 1) / 3600.0)) \
                if self._t0 else None
            extra = {"career": True, "ingame_grade": self._ingame_grade or None}
            extra["credits"] = res.reward if res.reward is not None else "unknown"
            extra["hourly_rate"] = hourly if hourly is not None else "unknown"
            p = _lb.write_flight_note(path, getattr(pilot, "notes_dir", None), extra,
                                      rewrite=getattr(pilot, "note_path", None))
            if p is not None:
                self._notes = _lb.recent_notes(p.parent, 5)
        except Exception:  # noqa: BLE001
            pass

    # ---- phases
    def _goto_board(self) -> None:
        stuck = 0
        for _ in range(self.board_steps):
            self._check_kill()
            act = self.ui.step_toward_contract_board()
            if act == "at_board":
                return
            if act == "stuck":
                stuck += 1
                if stuck % 3 == 0:
                    self.ui.keys.press_key("esc")
            self._sleep(self.poll)
        raise CareerError("could not reach the contract board")

    def _fp_click(self, name: str) -> bool:
        for label in FP_BUTTONS.get(name, [name]):
            hit = find_text(self._items, label, 0.85)
            if hit is not None:
                self.ui.mouse.click(hit.cx, hit.cy)
                return True
        return False

    def _run_planner(self) -> PlanInfo:
        fp = self.fp_factory(self._fp_click)
        for _ in range(self.planner_steps):
            self._check_kill()
            _, self._items = self.ui.look()
            step = fp.step(self._items)
            if step.action == "done":
                return fp.plan
            if step.action == "need_plan":
                raise PlanNeeded("planner incomplete (departure/destination not set by the contract)")
            if step.action == "stuck":
                raise CareerError("flight planner stuck on screen " + step.screen.value)
            self._sleep(self.poll)
        raise CareerError("planner did not finish")

    def _wait_in_flight(self) -> None:
        end = self._clock() + self.inflight_timeout
        while self._clock() < end:
            self._check_kill()
            try:
                st = self.sim.read()
                hint = (st.lat != 0.0 or st.lon != 0.0) and not st.paused
            except Exception:  # noqa: BLE001 - sim reloading between screens
                hint = False
            sid = self.ui.current_screen(in_flight_hint=hint)
            if sid == ScreenId.IN_FLIGHT or (hint and sid == ScreenId.UNKNOWN):
                return
            self.ui.service_watchdog(sid) if hasattr(self.ui, "service_watchdog") else None
            self._sleep(self.poll)
        raise CareerError("flight did not start (timeout)")

    def _collect_results(self) -> Optional[int]:
        sid = self.ui.wait_for_screen(ScreenId.RESULTS, timeout=self.results_timeout, in_flight_hint=False)
        reward = self.ui.read_reward() if sid is not None else None
        if sid is not None and hasattr(self.ui, "read_grade"):
            try:
                self._ingame_grade = self.ui.read_grade() or ""
            except Exception:  # noqa: BLE001
                self._ingame_grade = ""
        for _ in range(self.board_steps):
            self._check_kill()
            act = self.ui.step_toward_contract_board()
            if act in ("at_board", "freelance", "career"):
                break
            self._sleep(self.poll)
        return reward

    # ---- server sync
    def read_balance(self) -> Optional[int]:
        """Best-effort account balance from the current screen. Prefers money on lines with a
        balance-like keyword, else the largest amount. UNVERIFIED heuristic."""
        fn = getattr(self.ui, "read_balance", None)
        if fn is not None:
            return fn()
        try:
            from ..ui.ocr import group_rows
            _, items = self.ui.look()
            rows = [t for _, t in group_rows(items)]
        except Exception:  # noqa: BLE001
            return None
        keyed, anyv = [], []
        for r in rows:
            vals = parse_all_money(r)
            anyv += vals
            if any(k in r.lower() for k in BALANCE_KEYWORDS):
                keyed += vals
        pool = keyed or anyv
        return max(pool) if pool else None

    def _confirm_sync(self, before: Optional[int], reward: Optional[int]) -> Optional[bool]:
        if self.server_sync == "off" or before is None or not reward:
            return None
        end = self._clock() + self.sync_timeout
        while True:
            self._check_kill()
            now = self.read_balance()
            if now is not None and now >= before + 0.9 * reward:
                return True
            if self._clock() >= end:
                log.warning("reward %s not visible in hub (balance %s -> %s)", reward, before, now)
                return False
            self._sleep(max(self.poll, 3.0))

    # ---- recovery
    def _recover(self) -> None:
        """Escape + known buttons; after repeated failures call restart_hook (user supplied)."""
        for attempt in range(3):
            try:
                self._check_kill()
                self.ui.keys.press_key("esc")
                self._sleep(1.0)
                for b in ("return_to_career", "continue", "confirm", "back"):
                    if self.ui.click_button(b):
                        break
                self._sleep(self.poll)
                sid = self.ui.current_screen()
                if sid in (ScreenId.CAREER_HUB, ScreenId.CONTRACT_BOARD, ScreenId.MAIN_MENU):
                    return
            except _Killed:
                raise
            except Exception as e:  # noqa: BLE001
                if type(e).__name__ == "KillSwitch":
                    raise _Killed() from e
                log.warning("recovery attempt failed: %s", e)
        if self.restart_hook is not None:
            log.warning("recovery failed: calling restart hook")
            self.restart_hook()


class _Killed(Exception):
    pass
