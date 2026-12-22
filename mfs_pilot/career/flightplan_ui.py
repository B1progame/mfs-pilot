"""Drive the MSFS 2024 world map / flight planner / pre-flight screens by OCR + clicks.

HONEST STATUS: every anchor and label in the dicts below is an unvalidated GUESS (English + German).
Run with a debug dir, look at what the real screens say, then fix the dicts.

Pieces:
 * PlanInfo + parse_plan(): read the planned route back from the planner screen.
 * FlightplanStateMachine: one step() per screenshot; handles loading, planner, aircraft/livery,
   fuel & payload (ensures fuel is sufficient), Ready to Fly / Fly.
 * route loading into the aircraft FMS/GPS: see FMS_STRATEGIES / load_route_into_fms().
"""
from __future__ import annotations

import json
import re
import time
from pathlib import Path
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Optional

from ..ui.ocr import OcrItem, find_text, group_rows, partial_similarity
from .ui import parse_distance_nm, parse_number


class FpScreen(str, Enum):
    UNKNOWN = "unknown"
    WORLD_MAP = "world_map"
    FLIGHT_PLANNER = "flight_planner"
    AIRCRAFT_SELECT = "aircraft_select"
    LIVERY = "livery"
    FUEL_PAYLOAD = "fuel_payload"
    LOADING = "loading"
    READY_TO_FLY = "ready_to_fly"


FP_ANCHORS: dict = {
    FpScreen.WORLD_MAP: ["world map", "weltkarte", "search airport", "flughafen suchen", "free flight", "freier flug"],
    FpScreen.FLIGHT_PLANNER: ["departure", "destination", "flight plan", "cruise altitude", "ifr", "vfr",
                              "waypoints", "abflug", "ziel", "flugplan", "reiseflughohe", "wegpunkte", "runway"],
    FpScreen.AIRCRAFT_SELECT: ["select aircraft", "aircraft selection", "flugzeug auswahlen", "flugzeugauswahl",
                               "choose aircraft"],
    FpScreen.LIVERY: ["livery", "lackierung", "select livery"],
    FpScreen.FUEL_PAYLOAD: ["fuel and payload", "fuel & payload", "payload", "fuel", "treibstoff",
                            "zuladung", "kraftstoff", "refuel", "tanken"],
    FpScreen.LOADING: ["loading", "please wait", "preparing", "lade", "bitte warten", "wird geladen"],
    FpScreen.READY_TO_FLY: ["ready to fly", "flugbereit", "fly now", "jetzt fliegen"],
}
FP_PRIORITY = [FpScreen.LOADING, FpScreen.READY_TO_FLY, FpScreen.FUEL_PAYLOAD, FpScreen.LIVERY,
               FpScreen.AIRCRAFT_SELECT, FpScreen.FLIGHT_PLANNER, FpScreen.WORLD_MAP]
FP_MIN_HITS = 1

FP_BUTTONS: dict = {
    "fly": ["Fly", "Fly Now", "Ready to Fly", "Start Flight", "Fliegen", "Jetzt fliegen", "Flugbereit"],
    "accept": ["Accept", "Confirm", "Continue", "Next", "OK", "Annehmen", "Bestatigen", "Weiter"],
    "refuel": ["Refuel", "Auto", "Full", "Fill Tanks", "Max Fuel", "Tanken", "Voll", "Automatisch"],
    "load_route": ["Load Flight Plan", "Load Route", "Use Contract Route", "Flugplan laden", "Route laden"],
    "ifr": ["IFR"], "vfr": ["VFR"],
    "ok": ["OK", "Confirm", "Bestatigen"],
}
ROUTE_LOADED_ANCHORS = ["distance", "estimated time", "ete", "total distance", "entfernung", "gesamtstrecke", "flugzeit"]
MIN_FUEL_PCT = 60.0                     # career safety margin when fuel is shown as a percentage
LABEL_KEYS = {"departure": ["departure", "abflug", "from", "von"], "destination": ["destination", "ziel", "to", "nach"]}


@dataclass
class PlanInfo:
    origin: str = ""
    destination: str = ""
    dep_runway: str = ""
    arr_runway: str = ""
    cruise_alt_ft: Optional[int] = None
    rules: str = ""                      # "IFR" / "VFR" / ""
    waypoints: list = field(default_factory=list)   # names in order (resolve coordinates via nav DB)
    distance_nm: Optional[float] = None
    fuel_pct: Optional[float] = None
    loaded: bool = False

    def is_complete(self) -> bool:
        return bool(self.origin and self.destination)


_ICAO = re.compile(r"\b([A-Z]{4})\b")
_RWY = re.compile(r"\b(?:rwy|runway|piste|bahn)\s*(\d{1,2}[LRC]?)\b", re.I)
_ALT = re.compile(r"\b(?:fl\s?(\d{2,3})|(\d{1,2}[.,]?\d{3})\s*(?:ft|feet|fuss)?)\b", re.I)
_WPT = re.compile(r"\b[A-Z]{3,5}\b")


def parse_plan(items: list) -> PlanInfo:
    """Best-effort planner read-out. Layout assumption: a label ('Departure') with its value on the
    same row or the row beneath. Validate on the real screen."""
    rows = [t for _, t in group_rows(items)]
    plan = PlanInfo()
    full = "\n".join(rows)

    def value_after(keys) -> str:
        for i, r in enumerate(rows):
            if any(partial_similarity(k, r) >= 0.95 and r.lower().strip().startswith(k) for k in keys):
                rest = r.split(None, 1)[1] if len(r.split(None, 1)) > 1 else ""
                return rest or (rows[i + 1] if i + 1 < len(rows) else "")
        return ""

    dep, dst = value_after(LABEL_KEYS["departure"]), value_after(LABEL_KEYS["destination"])
    m = _ICAO.search(dep)
    plan.origin = m.group(1) if m else ""
    m = _ICAO.search(dst)
    plan.destination = m.group(1) if m else ""
    rw = _RWY.findall(full)
    if rw:
        plan.dep_runway = rw[0].upper()
        plan.arr_runway = rw[-1].upper() if len(rw) > 1 else ""
    for r in rows:
        if re.search(r"cruise|reiseflug", r, re.I):
            m = _ALT.search(r.split(":")[-1] if ":" in r else r)
            if m:
                plan.cruise_alt_ft = int(m.group(1)) * 100 if m.group(1) else int(re.sub(r"[.,]", "", m.group(2)))
        if re.search(r"waypoint|wegpunkt|route", r, re.I) and ":" in r:
            names = [w for w in re.split(r"[\s,>\-]+", r.split(":", 1)[1]) if _WPT.fullmatch(w)]
            plan.waypoints = names
        if re.search(r"distance|entfernung|strecke", r, re.I):
            d = parse_distance_nm(r)
            if d is not None:
                plan.distance_nm = d
    if re.search(r"\bIFR\b", full):
        plan.rules = "IFR"
    elif re.search(r"\bVFR\b", full):
        plan.rules = "VFR"
    plan.fuel_pct = parse_fuel_pct(items)
    plan.loaded = plan.is_complete() and any(find_text(items, a, 0.85) for a in ROUTE_LOADED_ANCHORS)
    return plan


def parse_fuel_pct(items: list) -> Optional[float]:
    for r in [t for _, t in group_rows(items)] + [i.text for i in items]:
        if re.search(r"fuel|treibstoff|kraftstoff|tank", r, re.I):
            m = re.search(r"(\d{1,3}(?:[.,]\d+)?)\s*%", r)
            if m:
                return parse_number(m.group(1), "decimal")
    return None


def recognise_fp(items: list) -> FpScreen:
    best, best_s = FpScreen.UNKNOWN, 0
    for sid in FP_PRIORITY:
        s = sum(1 for a in FP_ANCHORS[sid] if find_text(items, a, 0.85) is not None)
        if s >= FP_MIN_HITS and s > best_s:
            best, best_s = sid, s
    return best


@dataclass
class FpStep:
    screen: FpScreen
    action: str                  # 'click:<button>' | 'wait' | 'done' | 'stuck' | 'need_plan'
    plan: Optional[PlanInfo] = None
    reason: str = ""             # filled when action == 'failed'


class FlightplanStateMachine:
    """One step() per screenshot. Does the minimum: accept defaults, make sure fuel is OK, press Fly.

    ``click(label_variants)`` must click the first visible label of a button and return True.
    Finish is signalled by action == 'done' once the Fly click has been issued and loading started.
    """

    def __init__(self, click: Callable[[str], bool], min_fuel_pct: float = MIN_FUEL_PCT,
                 want_rules: str = "", stuck_limit: int = 12,
                 route_goal: Optional["RouteGoal"] = None, setter: Optional["RouteSetter"] = None):
        self.route_goal = route_goal
        self.setter = setter
        self.click = click
        self.min_fuel_pct = min_fuel_pct
        self.want_rules = want_rules.upper()
        self.stuck_limit = stuck_limit
        self.plan = PlanInfo()
        self.fly_clicked = False
        self._same = 0
        self._last: Optional[FpScreen] = None
        self._refueled = False

    def step(self, items: list) -> FpStep:
        sid = recognise_fp(items)
        self._same = self._same + 1 if sid == self._last else 0
        self._last = sid
        if self._same > self.stuck_limit:
            return FpStep(sid, "failed", self.plan, f"stuck on {sid.value}")
        if sid == FpScreen.LOADING:
            if self.fly_clicked:
                return FpStep(sid, "done", self.plan)
            return FpStep(sid, "wait", self.plan)
        if sid == FpScreen.FLIGHT_PLANNER:
            p = parse_plan(items)
            self.plan = p
            if self.route_goal is not None and self.setter is not None and not route_matches(p, self.route_goal):
                res = self.setter.ensure_route(self.route_goal)
                self.plan = res.plan or p
                if not res.ok:
                    return FpStep(sid, "failed", self.plan, res.reason)
                return FpStep(sid, "route_set", self.plan)
            if not p.is_complete():
                return FpStep(sid, "need_plan", p)       # caller must set departure/destination
            if self.want_rules and p.rules and p.rules != self.want_rules:
                if self.click(self.want_rules.lower()):
                    return FpStep(sid, f"click:{self.want_rules.lower()}", p)
            return self._advance(sid, p)
        if sid == FpScreen.FUEL_PAYLOAD:
            pct = parse_fuel_pct(items)
            self.plan.fuel_pct = pct
            if pct is not None and pct < self.min_fuel_pct and not self._refueled:
                if self.click("refuel"):
                    self._refueled = True
                    return FpStep(sid, "click:refuel", self.plan)
            return self._advance(sid, self.plan)
        if sid in (FpScreen.AIRCRAFT_SELECT, FpScreen.LIVERY, FpScreen.READY_TO_FLY):
            return self._advance(sid, self.plan)
        if sid == FpScreen.WORLD_MAP:
            return FpStep(sid, "need_plan", self.plan)
        return FpStep(sid, "wait", self.plan)

    def _advance(self, sid: FpScreen, plan) -> FpStep:
        for b in ("fly", "accept"):
            if self.click(b):
                if b == "fly":
                    self.fly_clicked = True
                return FpStep(sid, f"click:{b}", plan)
        return FpStep(sid, "wait", plan)


# ---------------------------------------------------------------------------------------------
# Loading the route into the aircraft's own GPS / FMS
# ---------------------------------------------------------------------------------------------
@dataclass
class FmsStrategy:
    name: str
    title_match: list
    steps: list                  # ordered ('key', name) | ('click', label) | ('wait', sec)
    note: str


FMS_STRATEGIES: list = [
    FmsStrategy("garmin_g1000_g3000", ["g1000", "g3000", "g3x", "cessna 172", "da40", "da62", "tbm", "cirrus",
                                       "sr22", "xcub", "kodiak", "pc-6", "pilatus pc-12", "citation"],
                [("key", "shift+f"), ("click", "FPL"), ("click", "Load Flight Plan"), ("click", "EFB")],
                "Aircraft with Garmin GPS: the EFB flight plan is pushed in through the GPS FPL page "
                "('Load flight plan from EFB'). Softkey names differ per aircraft: validate live."),
    FmsStrategy("airliner_fmc", ["a320", "a321", "a330", "a350", "737", "747", "787", "777", "a310", "a220"],
                [("click", "INIT"), ("click", "Import"), ("click", "EFB"), ("click", "Execute")],
                "Airliner MCDU/FMC: use the 'import route from EFB' / company route function, then "
                "EXEC. Not all MSFS 2024 airliners offer this; otherwise fall back to hand_fly."),
    FmsStrategy("hand_fly", [],
                [], "No FMS import: the pilot flies the PlanInfo waypoints itself (GPS direct-to via "
                    "SimConnect or pure heading/nav)."),
]


def pick_fms_strategy(aircraft_title: str) -> FmsStrategy:
    t = (aircraft_title or "").lower()
    for s in FMS_STRATEGIES:
        if any(k in t for k in s.title_match):
            return s
    return FMS_STRATEGIES[-1]


def load_route_into_fms(aircraft_title: str, click_label: Callable[[str], bool],
                        press_key: Callable[[str], None], sleep: Callable[[float], None] = time.sleep) -> str:
    """Try the aircraft's route-import strategy. Returns 'loaded' (all steps executed, UNVERIFIED: the
    caller should confirm via SimConnect GPS waypoint data) or 'hand_fly' when no strategy fits or
    a click step could not find its label."""
    strat = pick_fms_strategy(aircraft_title)
    if not strat.steps:
        return "hand_fly"
    for kind, arg in strat.steps:
        if kind == "key":
            press_key(arg)
        elif kind == "click":
            if not click_label(arg):
                return "hand_fly"
        elif kind == "wait":
            sleep(float(arg))
        sleep(0.4)
    return "loaded"


# ---------------------------------------------------------------------------------------------
# Setting the route by clicking / typing
# ---------------------------------------------------------------------------------------------
# All labels are unvalidated guesses (EN + DE). Fix after looking at the real planner.
FIELD_LABELS: dict = {
    "departure": ["Departure", "Abflug", "From", "Von"],
    "destination": ["Destination", "Arrival", "Ziel", "Ankunft", "To", "Nach"],
    "dep_runway": ["Departure Runway", "Runway", "Abflugbahn", "Startbahn"],
    "arr_runway": ["Arrival Runway", "Landebahn", "Runway"],
    "cruise": ["Cruise Altitude", "Cruise Alt", "Reiseflughohe", "Flughohe"],
    "add_waypoint": ["Add Waypoint", "Add Waypoints", "Wegpunkt hinzufugen", "Add"],
}
FIELD_CLICK_DX = 0.0     # click offset from the label centre to the value field (px); calibrate live


@dataclass
class RouteGoal:
    origin: str
    destination: str
    dep_runway: str = ""
    arr_runway: str = ""
    cruise_alt_ft: Optional[int] = None
    rules: str = ""                         # "IFR" / "VFR" / ""
    waypoints: list = field(default_factory=list)   # intermediate waypoint idents to add


@dataclass
class RouteResult:
    ok: bool
    reason: str = ""
    plan: Optional[PlanInfo] = None


def route_matches(plan: PlanInfo, goal: RouteGoal) -> bool:
    if plan.origin != goal.origin.upper() or plan.destination != goal.destination.upper():
        return False
    if goal.dep_runway and plan.dep_runway != goal.dep_runway.upper():
        return False
    if goal.arr_runway and plan.arr_runway != goal.arr_runway.upper():
        return False
    if goal.cruise_alt_ft and plan.cruise_alt_ft != goal.cruise_alt_ft:
        return False
    if goal.rules and plan.rules and plan.rules != goal.rules.upper():
        return False
    if any(w.upper() not in plan.waypoints for w in goal.waypoints):
        return False
    return True


class RouteSetter:
    """Sets departure/arrival/runway/altitude/rules/waypoints on the flight planner screen, then
    re-reads it with parse_plan to verify. ``mouse`` needs click(x, y), type_text(str), press_key(str)
    (InputController). Never touches real input unless the controller is live."""

    def __init__(self, grab: Callable, ocr, mouse, retries: int = 3, step_timeout: float = 12.0,
                 debug_dir: Optional[str] = None, sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic, settle: float = 0.6):
        self.grab, self.ocr, self.mouse = grab, ocr, mouse
        self.retries, self.step_timeout = retries, step_timeout
        self.debug_dir = Path(debug_dir) if debug_dir else None
        self._sleep, self._clock, self.settle = sleep, clock, settle
        self._n = 0

    def _look(self, tag: str = ""):
        img = self.grab()
        items = self.ocr.read(img) if img is not None else []
        if self.debug_dir:
            self.debug_dir.mkdir(parents=True, exist_ok=True)
            self._n += 1
            stem = self.debug_dir / f"fp_{self._n:04d}_{tag}"
            try:
                from PIL import Image
                if img is not None:
                    Image.fromarray(img[..., ::-1]).save(str(stem) + ".png")
            except Exception:
                pass
            Path(str(stem) + ".json").write_text(json.dumps(
                [[i.text, list(i.bbox), i.conf] for i in items], ensure_ascii=False), encoding="utf-8")
        return items

    def _label(self, items, key):
        for lab in FIELD_LABELS[key]:
            hit = find_text(items, lab, 0.88)
            if hit is not None:
                return hit
        return None

    def _click_field(self, key: str) -> bool:
        hit = self._label(self._look(f"find_{key}"), key)
        if hit is None:
            return False
        self.mouse.click(hit.cx + FIELD_CLICK_DX, hit.cy)
        self._sleep(0.3)
        return True

    def _pick_result(self, text: str, exclude_labels=()) -> bool:
        """After typing, click the OCR search result containing ``text`` (lowest on screen wins so the
        typed field itself, which is higher up, is not re-clicked)."""
        end = self._clock() + self.step_timeout
        while self._clock() < end:
            items = self._look("results")
            hits = [i for i in items if text.lower() in i.text.lower()
                    and not any(partial_similarity(l, i.text) >= 0.95 for l in exclude_labels)]
            if hits:
                hit = max(hits, key=lambda i: i.cy)
                self.mouse.click(hit.cx, hit.cy)
                self._sleep(self.settle)
                return True
            self._sleep(0.4)
        return False

    def _set_search_field(self, key: str, value: str) -> bool:
        if not self._click_field(key):
            return False
        self.mouse.press_key("a", modifiers=("ctrl",))
        self.mouse.type_text(value)
        if not self._pick_result(value, FIELD_LABELS[key]):
            return False
        if key in ("departure", "destination"):          # verify the field really changed
            p = parse_plan(self._look(f"check_{key}"))
            return (p.origin if key == "departure" else p.destination) == value
        return True

    def _set_typed_field(self, key: str, value: str) -> bool:
        if not self._click_field(key):
            return False
        self.mouse.press_key("a", modifiers=("ctrl",))
        self.mouse.type_text(value)
        self.mouse.press_key("enter")
        self._sleep(self.settle)
        return True

    def _with_retries(self, fn, *args) -> bool:
        for _ in range(self.retries):
            try:
                if fn(*args):
                    return True
            except ValueError:
                return False
            self._sleep(0.5)
        return False

    def ensure_route(self, goal: RouteGoal) -> RouteResult:
        plan = parse_plan(self._look("start"))
        if route_matches(plan, goal):
            return RouteResult(True, "", plan)
        steps = []
        if plan.origin != goal.origin.upper():
            steps.append(("departure", self._set_search_field, "departure", goal.origin.upper()))
        if plan.destination != goal.destination.upper():
            steps.append(("destination", self._set_search_field, "destination", goal.destination.upper()))
        if goal.dep_runway and plan.dep_runway != goal.dep_runway.upper():
            steps.append(("dep_runway", self._set_search_field, "dep_runway", goal.dep_runway.upper()))
        if goal.arr_runway and plan.arr_runway != goal.arr_runway.upper():
            steps.append(("arr_runway", self._set_search_field, "arr_runway", goal.arr_runway.upper()))
        if goal.cruise_alt_ft and plan.cruise_alt_ft != goal.cruise_alt_ft:
            steps.append(("cruise", self._set_typed_field, "cruise", str(int(goal.cruise_alt_ft))))
        for w in goal.waypoints:
            if w.upper() not in plan.waypoints:
                steps.append((f"waypoint {w}", self._add_waypoint, w.upper()))
        for st in steps:
            name, fn, args = st[0], st[1], st[2:]
            if not self._with_retries(fn, *args):
                return RouteResult(False, f"could not set {name}", parse_plan(self._look("fail")))
        if goal.rules and plan.rules != goal.rules.upper():
            items = self._look("rules")
            hit = None
            for lab in FP_BUTTONS[goal.rules.lower()]:
                hit = find_text(items, lab, 0.9)
                if hit:
                    break
            if hit is not None:
                self.mouse.click(hit.cx, hit.cy)
                self._sleep(self.settle)
            # if no rules control exists the field is simply not available: not a failure
        plan = parse_plan(self._look("verify"))
        if not route_matches(plan, goal):
            return RouteResult(False, "verification failed: planner shows "
                               f"{plan.origin or '?'}->{plan.destination or '?'}", plan)
        return RouteResult(True, "", plan)

    def _add_waypoint(self, ident: str) -> bool:
        if not self._click_field("add_waypoint"):
            return False
        self.mouse.type_text(ident)
        return self._pick_result(ident, FIELD_LABELS["add_waypoint"])
