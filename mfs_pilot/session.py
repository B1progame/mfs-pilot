"""Passenger mode: wait for the sim, scan the flight the user loaded in the game, wait for START on the
dashboard, fly it completely, report, return to idle.

    session = AutoSession(bus, sim_factory=..., scan_fn=..., pilot_factory=...)
    session.run()          # blocks until stop() / flight done when once=True

No flight selection here: the user picks the job/route in the game itself. The session only reads
what the sim exposes (``scan.scan_loaded_flight``) and shows it on the dashboard.
"""
from __future__ import annotations

import logging
import threading
import time
from typing import Any, Callable, Optional

log = logging.getLogger("mfs_pilot.session")

NO_PLAN_MSG = "No flight plan found, load a flight in the game"


def plan_signature(scan: Any) -> tuple:
    s = getattr(scan, "summary", None) or {}
    return (s.get("origin"), s.get("destination"), s.get("aircraft"))


class AutoSession:
    def __init__(self, bus, *, sim_factory: Callable[[], Any], scan_fn: Callable[[Any], Any],
                 pilot_factory: Callable[[Any, Any], Any], start_now: bool = False, once: bool = False,
                 poll_s: float = 0.4, rescan_found_s: float = 30.0, rescan_missing_s: float = 5.0,
                 retry_s: float = 2.0, sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic,
                 on_sim_ready: Optional[Callable[[Any], None]] = None):
        self.bus = bus
        self.sim_factory, self.scan_fn, self.pilot_factory = sim_factory, scan_fn, pilot_factory
        self.start_now, self.once = start_now, once
        self.poll_s, self.rescan_found_s, self.rescan_missing_s = poll_s, rescan_found_s, rescan_missing_s
        self.retry_s = retry_s
        self._sleep, self._clock = sleep, clock
        self.on_sim_ready = on_sim_ready
        self._stop = threading.Event()
        self.sim: Any = None
        self.scan: Any = None
        self.last_summary = None
        self.flights = 0
        self.last_flown: Optional[tuple] = None
        bus.manual_handler = self._manual

    def _manual(self, name: str) -> None:
        """A button on the dashboard. Runs inside bus.publish(), on the thread that owns the sim."""
        if self.sim is None:
            return
        if name == "flaps_down":
            limit = getattr(getattr(self.scan, "aircraft", None), "v_flap_extend", None)
            ias = float(self.bus.get_snapshot(False)["state"].get("ias_kt") or 0.0)
            if limit and ias > limit:
                self.bus.push_event("warn", f"Flaps not extended: {ias:.0f} kt is above the {limit:.0f} kt limit")
                return
        event = {"flaps_down": "FLAPS_INCR", "flaps_up": "FLAPS_DECR"}[name]
        self.sim.event(event)
        self.bus.push_event("info", f"Manual: {'flaps down one step' if name == 'flaps_down' else 'flaps up one step'}")

    def stop(self) -> None:
        self._stop.set()

    # ---------------------------------------------------------------- helpers
    def _status(self, status: str, message: str, **kw: Any) -> None:
        kw.setdefault("hint", None)
        self.bus.set_session(status=status, message=message, **kw)

    def _wait_sim(self) -> bool:
        self._status("waiting_sim", "Waiting for MSFS. Start the game and load into a flight.")
        n = 0
        while not self._stop.is_set():
            try:
                self.sim = self.sim_factory()
                if self.on_sim_ready:
                    self.on_sim_ready(self.sim)
                return True
            except Exception as e:  # noqa: BLE001 - any failure means "not yet"
                n += 1
                self._status("waiting_sim", "Waiting for MSFS. Start the game and load into a flight.",
                             detail=f"{type(e).__name__}: {e}"[:200], attempts=n)
                self._sleep(self.retry_s)
        return False

    def _do_scan(self) -> None:
        self._status("scanning", "Scanning the loaded flight")
        try:
            self.scan = self.scan_fn(self.sim)
        except Exception as e:  # noqa: BLE001
            log.exception("scan failed")
            self.scan = None
            self.bus.set_scan(found=False, summary={}, problems=[f"Scan failed: {e}"])
            self._status("no_plan", NO_PLAN_MSG)
            return
        found = bool(getattr(self.scan, "found", False) and getattr(self.scan, "plan", None))
        self.bus.set_scan(found=found, summary=getattr(self.scan, "summary", {}) or {},
                          problems=list(getattr(self.scan, "problems", []) or []),
                          fuel_gal=getattr(self.scan, "fuel_gal", 0.0))
        ac = getattr(self.scan, "aircraft", None)
        if ac is not None:
            self.bus.set_setup(aircraft=getattr(ac, "name", ""), profile=getattr(ac, "name", ""))
        if not found:
            self._status("no_plan", NO_PLAN_MSG)
        elif self.last_flown is not None and plan_signature(self.scan) == self.last_flown:
            self._status("complete", "Flight complete. Load the next flight in the game.",
                         result=self.last_summary)
        else:
            s = self.scan.summary
            self._status("ready", f"Ready: {s.get('origin') or '?'} to {s.get('destination') or '?'}. "
                                  "Press START.", result=self.last_summary)

    def _publish_idle_state(self) -> bool:
        """Keep the dashboard live while idle. False when the sim is gone."""
        try:
            st = self.sim.read()
        except Exception:  # noqa: BLE001
            return False
        try:
            self.bus.publish(st, None, {}, {"connection": "connected"})
        except Exception:  # noqa: BLE001
            pass
        return True

    def _poll_commands(self) -> Optional[str]:
        want = None
        for c in self.bus.pop_commands():
            if c["name"] == "start_flight":
                want = "force" if c.get("value") == "force" else (want or "start")
            elif c["name"] == "rescan":
                want = want or "rescan"
        return want

    # ---------------------------------------------------------------- flight
    def _fly(self) -> None:
        scan = self.scan
        self.bus.set_progress({})
        self._status("running", "Flying", result=None)
        self.bus.push_event("info", f"Start: {scan.summary.get('origin')} to {scan.summary.get('destination')}")
        try:
            pilot = self.pilot_factory(self.sim, scan)
            s = pilot.run()
        except Exception as e:  # noqa: BLE001
            log.exception("flight crashed")
            self.last_summary = {"ok": False, "reason": f"{type(e).__name__}: {e}"}
            self._status("error", f"The flight stopped: {e}", result=self.last_summary)
            self.bus.push_event("error", f"Flight error: {e}")
            return
        td = dict(getattr(s, "touchdown", {}) or {})
        grade = None
        if td:
            try:
                from .logbook import grade_touchdown
                grade = grade_touchdown(td.get("sink_fpm", 0.0) or 0.0, td.get("cross_m"))
            except Exception:  # noqa: BLE001
                grade = None
        note = getattr(pilot, "note_path", None)
        self.last_summary = {"ok": bool(s.ok), "reason": s.reason, "grade": grade,
                             "sink_fpm": td.get("sink_fpm"), "ias_kt": td.get("ias_kt"),
                             "go_arounds": s.go_arounds, "sim_min": round(s.sim_s / 60.0, 1),
                             "alerts": len(s.alerts), "note": str(note) if note else None}
        self.flights += 1
        self.last_flown = plan_signature(scan) if s.ok else None   # a failed start is not "flown"
        if s.ok:
            self._status("complete", "Flight complete" + (f", landing grade {grade}" if grade else ""),
                         result=self.last_summary, flights=self.flights)
        else:
            self._status("error", f"Flight ended: {s.reason}", result=self.last_summary, flights=self.flights)

    # ---------------------------------------------------------------- main loop
    def run(self) -> None:
        while not self._stop.is_set():
            if not self._wait_sim():
                return
            self._do_scan()
            next_scan = self._clock() + (self.rescan_found_s if self.scan and self.scan.found
                                         else self.rescan_missing_s)
            while not self._stop.is_set():
                if not self._publish_idle_state():
                    self.bus.push_event("warn", "Lost the connection to MSFS")
                    self.sim = None
                    break
                action = self._poll_commands()
                found = bool(self.scan and getattr(self.scan, "found", False) and self.scan.plan)
                if action == "rescan":
                    self._do_scan()
                    next_scan = self._clock() + self.rescan_found_s
                    continue
                same = found and self.last_flown is not None and plan_signature(self.scan) == self.last_flown
                go = (action in ("start", "force") or (self.start_now and found)) and found
                if go and same and action != "force":
                    self.bus.push_event("warn", "That flight was just flown. Load the next one in the game "
                                                "(or press Start again to fly it anyway).")
                    self.bus.set_session(hint="repeat")
                    go = False
                if go:
                    self.start_now = False
                    self._fly()
                    if self.once:
                        return
                    next_scan = self._clock() + self.rescan_missing_s
                    continue
                if action in ("start", "force") and not found:
                    self.bus.push_event("warn", NO_PLAN_MSG)
                if self._clock() >= next_scan:
                    self._do_scan()
                    next_scan = self._clock() + (self.rescan_found_s if self.scan and self.scan.found
                                                 else self.rescan_missing_s)
                self._sleep(self.poll_s)
