"""AtcAgent that reads ATC options (CommBus, else OCR via AtcMenu) and picks one per phase goal.

Matches ``pilot.AtcAgent``: ``request(goal: str, pilot) -> Optional[str]``. Not wired into pilot.py;
pass an instance as ``Pilot(atc=...)``. UNVERIFIED against the live game.
"""
from __future__ import annotations

import time
from typing import Callable, Iterable, Optional

from ..pilot import AtcAgent as _AtcAgentBase
from ..pilot import MenuAtc
from .policy import AtcGoal, choose_option

GoalSupplier = Callable[[str, object], Iterable]


def default_goal_supplier(phase_goal: str, pilot=None) -> list:
    return list(MenuAtc.GOALS.get(phase_goal, []))


class AtcAgent(_AtcAgentBase):
    def __init__(self, reader: Callable[[], list], choose: Callable[[int], None],
                 goal_supplier: GoalSupplier = default_goal_supplier,
                 open_menu: Optional[Callable[[], None]] = None,
                 close_menu: Optional[Callable[[], None]] = None,
                 text_reader: Optional[Callable[[], str]] = None,
                 dry_run: bool = False, wait: float = 6.0, followup_wait: float = 6.0,
                 poll: float = 0.4, max_acks: int = 2,
                 log: Optional[Callable[[str], None]] = None,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic) -> None:
        """``reader()`` -> list[AtcOption] (CommBusAtcReader with OCR fallback, or AtcMenu.read_options).
        ``choose(n)`` selects menu number n (CommBusAtcReader.choose or AtcMenu.choose)."""
        self.reader, self.choose, self.goal_supplier = reader, choose, goal_supplier
        self.open_menu, self.close_menu, self.text_reader = open_menu, close_menu, text_reader
        self.dry_run, self.wait, self.followup_wait, self.poll, self.max_acks = dry_run, wait, followup_wait, poll, max_acks
        self._log, self._sleep, self._clock = log, sleep, clock
        self.history: list = []

    def _say(self, msg: str) -> None:
        self.history.append(msg)
        if self._log:
            self._log(msg)

    def _read(self, timeout: float, previous: Optional[tuple] = None) -> list:
        end = self._clock() + timeout
        while True:
            try:
                opts = list(self.reader())
            except Exception as e:
                self._say(f"reader error: {e}")
                opts = []
            if opts and (previous is None or tuple((o.index, o.text) for o in opts) != previous):
                return opts
            if self._clock() >= end:
                return []
            self._sleep(self.poll)

    def request(self, goal: str, pilot=None) -> Optional[str]:
        goals = list(self.goal_supplier(goal, pilot))
        if self.open_menu:
            self.open_menu()
        opts = self._read(self.wait)
        if not opts:
            self._say(f"{goal}: no options visible")
            self._close()
            return None
        idx, picked = None, None
        for g in goals:
            idx = choose_option(opts, g, fallback=False)
            if idx is not None:
                picked = g
                break
        if idx is None:
            self._say(f"{goal}: no option matches {[getattr(g, 'value', g) for g in goals]} in {[o.text for o in opts]}")
            self._close()
            return None
        text = next((o.text for o in opts if o.index == idx), "?")
        if self.dry_run:
            self._say(f"{goal}: DRY-RUN would choose {idx} '{text}' ({getattr(picked, 'value', picked)})")
            self._close()
            return None
        self._say(f"{goal}: choose {idx} '{text}'")
        self.choose(idx)
        prev = tuple((o.index, o.text) for o in opts)
        for _ in range(self.max_acks):
            nxt = self._read(self.followup_wait, previous=prev)
            if not nxt:
                break
            ack = choose_option(nxt, AtcGoal.ACK_TAXI if goal == "taxi" else AtcGoal.ACK)
            if ack is None:
                break
            self._say(f"{goal}: ack {ack}")
            self.choose(ack)
            prev = tuple((o.index, o.text) for o in nxt)
        self._close()
        return self.text_reader() if self.text_reader else None

    def _close(self) -> None:
        if self.close_menu:
            self.close_menu()
