import sys, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import numpy as np
import pytest

from mfs_pilot.atc.menu import AtcMenu, AtcOption, detect_region, parse_options
from mfs_pilot.atc.policy import (AtcGoal, choose_any, choose_option, parse_clearance)
from mfs_pilot.career.ui import (CareerUi, ScreenId, Watchdog, parse_money, parse_number, parse_reward,
                                 rank_contracts, recognise_items, parse_card, parse_minutes)
from mfs_pilot.ui.input import InputController, KillSwitch
from mfs_pilot.ui.ocr import OcrEngine, OcrItem, find_text, similarity, fuzzy_contains


def O(*texts):
    return [AtcOption(i + 1, t) for i, t in enumerate(texts)]


def items(*texts, x=100, dy=40):
    return [OcrItem(t, (x, 20 + i * dy, x + 300, 50 + i * dy), 0.95) for i, t in enumerate(texts)]


# ---------- policy ----------
def test_policy_english_ground():
    opts = O("Request IFR Clearance", "Request Pushback", "Request Taxi", "Request Taxi to Parking", "Cancel")
    assert choose_option(opts, AtcGoal.REQUEST_IFR_CLEARANCE) == 1
    assert choose_option(opts, AtcGoal.REQUEST_PUSHBACK) == 2
    assert choose_option(opts, AtcGoal.REQUEST_TAXI) == 3          # not the parking option
    assert choose_option(opts, AtcGoal.TAXI_TO_PARKING) == 4


def test_policy_german():
    opts = O("Rollfreigabe anfordern", "Zurückschieben anfordern", "ATIS bestätigen", "Bahn verlassen melden")
    assert choose_option(opts, AtcGoal.REQUEST_TAXI) == 1
    assert choose_option(opts, AtcGoal.REQUEST_PUSHBACK) == 2
    assert choose_option(opts, AtcGoal.ACK_ATIS) == 3
    assert choose_option(opts, AtcGoal.EXIT_RUNWAY) == 4


def test_policy_ack_and_fallbacks():
    opts = O("Say again", "Wilco")
    assert choose_option(opts, AtcGoal.ACK) == 2
    assert choose_option(opts, AtcGoal.ACK_TAXI) == 2             # falls back to generic ack
    assert choose_option(O("Request Landing"), AtcGoal.REQUEST_TAXI) is None


def test_policy_fuzzy_ocr_noise():
    assert choose_option(O("Reqeust Takeoff Clearence"), AtcGoal.REQUEST_TAKEOFF) == 1
    assert choose_option(O("Request lLS Approach", "Request Landing"), AtcGoal.REQUEST_ILS) == 1


def test_policy_landing_vs_touch_and_go_and_flight_following():
    opts = O("Request Touch and Go", "Request Full Stop Landing", "Request Flight Following")
    assert choose_option(opts, AtcGoal.REQUEST_LANDING) == 2
    assert choose_option(opts, AtcGoal.REQUEST_FLIGHT_FOLLOWING) == 3


def test_choose_any_priority():
    g, idx = choose_any(O("Request Taxi", "Roger"))
    assert idx == 2 and g in (AtcGoal.ACK, AtcGoal.ACK_TAKEOFF)


# ---------- clearance parser ----------
def test_parse_taxi_clearance():
    c = parse_clearance("Taxi to runway 26L via A, B, hold short of runway 26L")
    assert c.runway == "26L" and c.taxiways == ["A", "B"] and c.hold_short and c.hold_short_target == "26L"


def test_parse_spoken_and_nato():
    c = parse_clearance("Taxi to runway two six left via Alpha, Bravo 2 and hold short")
    assert c.runway == "26L" and c.taxiways == ["A", "B2"]


def test_parse_departure_clearance():
    c = parse_clearance("Cleared to EDDM, climb and maintain 5,000 feet, squawk 4521, contact departure 124.2")
    assert c.altitude_ft == 5000 and c.squawk == "4521" and c.frequency_mhz == pytest.approx(124.2)


def test_parse_fl_and_takeoff_german():
    c = parse_clearance("Startfreigabe erteilt Startbahn 08R, Flugfläche 240, Frequenz 121,9, Transponder 2000")
    assert c.runway == "08R" and c.flight_level == 240 and c.target_altitude_ft == 24000
    assert c.frequency_mhz == pytest.approx(121.9) and c.squawk == "2000" and c.cleared_takeoff


def test_parse_cleared_to_land():
    c = parse_clearance("Runway 26L, wind 270 at 8, cleared to land")
    assert c.runway == "26L" and c.cleared_land and not c.cleared_takeoff


# ---------- fuzzy ----------
def test_fuzzy_helpers():
    assert similarity("Ready to Fly", "ready to fly") == 1.0
    assert fuzzy_contains("Press  READY T0 FLY now", "ready to fly", 0.8)
    hit = find_text(items("Settings", "Freelance Jobs", "Freelance"), "freelance")
    assert hit.text == "Freelance"
    assert find_text(items("Settings"), "career") is None


def test_ocr_engine_injected_and_degrades():
    eng = OcrEngine(backend=lambda img: [("Hello", (0, 0, 10, 10), 0.9), ("junk", (0, 0, 1, 1), 0.1)])
    assert [i.text for i in eng.read(np.zeros((10, 10, 3), np.uint8))] == ["Hello"]
    dead = OcrEngine.__new__(OcrEngine)
    dead._backend, dead._engine, dead._kind, dead.min_conf = None, None, None, 0.3
    assert dead.read(np.zeros((4, 4, 3), np.uint8)) == [] and not dead.available


# ---------- menu ----------
def test_parse_options_and_region():
    its = items("1. Request Taxi", "2. Request Pushback", "3. Cancel", x=50)
    opts = parse_options(its)
    assert [(o.index, o.text) for o in opts] == [(1, "Request Taxi"), (2, "Request Pushback"), (3, "Cancel")]
    r = detect_region(its)
    assert r and r[0] <= 50 and r[3] >= 110


def test_menu_flow_with_fakes():
    keys = InputController(dry_run=True, kill_check=lambda: False)
    frames = [np.zeros((200, 600, 3), np.uint8) + i for i in (0, 1)]
    state = {"i": 0}
    texts = [items("1. Request Taxi", "2. Cancel"), items("1. Roger", "2. Say again")]

    def grab():
        return frames[state["i"]]

    class FakeOcr:
        def read(self, img):
            return texts[int(img[0, 0, 0])]

    chosen = []
    m = AtcMenu(grab, FakeOcr(), keys, open_key="`", simconnect_choose=chosen.append,
                sleep=lambda s: None, settle=0)
    m.open()
    opts = m.read_options()
    assert choose_option(opts, AtcGoal.REQUEST_TAXI) == 1 and m.region is not None
    m.choose(1)
    assert chosen == [1]
    state["i"] = 1
    new = m.wait_for_menu_change(timeout=1)
    assert new and new[0].text == "Roger"
    assert ("key", "`", (), 0.06) in keys.log


def test_menu_digit_key_and_zero():
    keys = InputController(dry_run=True, kill_check=lambda: False)
    m = AtcMenu(lambda: None, None, keys, sleep=lambda s: None, settle=0)
    m.choose(3)
    m.choose(10)
    assert [e[1] for e in keys.log] == ["3", "0"]


def test_kill_switch():
    keys = InputController(dry_run=True, kill_check=lambda: True)
    with pytest.raises(KillSwitch):
        keys.press_key("a")
    assert keys.killed


# ---------- career ----------
def test_number_parsing():
    assert parse_number("45.230") == 45230
    assert parse_number("1,234,000") == 1234000
    assert parse_number("1.234,56") == pytest.approx(1234.56)
    assert parse_number("1,234.56") == pytest.approx(1234.56)
    assert parse_number("12,5", "decimal") == 12.5
    assert parse_number("5,00") == 5.0 or parse_number("5,00") == 5
    assert parse_money("45.230 cr") == 45230
    assert parse_money("Reward: 1,234,000 credits") == 1234000
    assert parse_money("nothing here") is None


def test_time_parsing():
    assert parse_minutes("1h 20m") == 80
    assert parse_minutes("45 min") == 45
    assert parse_minutes("2 Std 5 Min") == 125
    assert parse_minutes("01:30") == 90


def test_screen_recogniser():
    assert recognise_items(items("Career", "Free Flight", "Activities", "Marketplace")) == ScreenId.MAIN_MENU
    assert recognise_items(items("Freelance", "Logbook", "Pilot Profile")) == ScreenId.CAREER_HUB
    assert recognise_items(items("Available Jobs", "Sort by", "Filter")) == ScreenId.CONTRACT_BOARD
    assert recognise_items(items("Briefing", "Payout", "Ready to Fly", "Flight Plan")) == ScreenId.CONTRACT_DETAILS
    assert recognise_items(items("Flight Complete", "Total Earned", "Continue")) == ScreenId.RESULTS
    assert recognise_items(items("Karriere", "Freier Flug", "Weltkarte")) == ScreenId.MAIN_MENU
    assert recognise_items(items("Loading", "Please wait")) == ScreenId.LOADING
    assert recognise_items([]) == ScreenId.UNKNOWN
    assert recognise_items([], in_flight_hint=True) == ScreenId.IN_FLIGHT


def test_contract_ranking():
    cards = [parse_card("EDDM to EDDF 45.230 cr 1h 30m"), parse_card("Short hop 12,000 cr 20 min"),
             parse_card("Far away 80,000 cr 4h 0m"), parse_card("No pay info 30 min")]
    ranked = rank_contracts(cards)
    assert ranked[0].text.startswith("Short hop")          # 36000/h beats 30153/h and 20000/h
    assert ranked[-1].pay is None


def test_contract_ranking_from_ocr_layout():
    its = [OcrItem("Munich - Frankfurt", (50, 100, 300, 130), .9), OcrItem("45.230 cr", (350, 100, 450, 130), .9),
           OcrItem("1h 30m", (350, 135, 450, 160), .9),
           OcrItem("Nice - Lyon", (50, 400, 300, 430), .9), OcrItem("12,000 cr", (350, 400, 450, 430), .9),
           OcrItem("20 min", (350, 435, 450, 460), .9)]
    best = rank_contracts(its)[0]
    assert best.pay == 12000 and best.center[1] > 300


def test_distance_only_card_is_estimated():
    c = parse_card("Job 20.000 cr 120 nm")
    assert c.estimated_time and c.pay_per_hour and c.distance_nm == 120


def test_reward_parsing():
    assert parse_reward(items("Flight Complete", "Total Earned 45.230 cr", "Bonus 500 cr")) == 45230
    assert parse_reward("Reward\n1,234,000 credits") == 1234000
    assert parse_reward(items("Gesamt: 8.500 cr", "Fuel 120 cr")) == 8500
    assert parse_reward(items("nothing")) is None


def test_career_ui_clicks_dry_run():
    mouse = InputController(dry_run=True, kill_check=lambda: False)
    shot = np.zeros((300, 500, 3), np.uint8)

    class FakeOcr:
        def read(self, img):
            return [OcrItem("Career", (10, 10, 110, 40), .9), OcrItem("Free Flight", (10, 50, 110, 80), .9),
                    OcrItem("Activities", (10, 90, 110, 120), .9)]

    ui = CareerUi(lambda: shot, FakeOcr(), mouse, sleep=lambda s: None)
    assert ui.current_screen() == ScreenId.MAIN_MENU
    assert ui.step_toward_contract_board() == "career"
    assert mouse.log[-1][:3] == ("click", 60, 25)
    assert not ui.click_button("accept")


def test_watchdog():
    t = [0.0]
    w = Watchdog(timeout=10, max_escapes=2, clock=lambda: t[0])
    assert w.update(ScreenId.LOADING) == "ok"
    t[0] = 11
    assert w.update(ScreenId.LOADING) == "escape"
    t[0] = 22
    assert w.update(ScreenId.LOADING) == "retry"
    t[0] = 33
    assert w.update(ScreenId.LOADING) == "fail"
    assert w.update(ScreenId.MAIN_MENU) == "ok"


# ---------- flight plan ui ----------
from mfs_pilot.career.flightplan_ui import (FlightplanStateMachine, FpScreen, parse_plan, recognise_fp,
                                            pick_fms_strategy, load_route_into_fms, parse_fuel_pct)


def test_parse_plan():
    its = items("Departure EDDM", "Runway 26L", "Destination EDDF", "Runway 25C", "Cruise Altitude: FL100",
                "Waypoints: ABCD EFG HIJ", "Total Distance 160 nm", "IFR")
    p = parse_plan(its)
    assert p.origin == "EDDM" and p.destination == "EDDF" and p.rules == "IFR"
    assert p.dep_runway == "26L" and p.arr_runway == "25C" and p.cruise_alt_ft == 10000
    assert p.distance_nm == 160 and p.loaded and "EFG" in p.waypoints


def test_recognise_fp():
    assert recognise_fp(items("Livery", "Select Livery")) == FpScreen.LIVERY
    assert recognise_fp(items("Loading", "Please wait")) == FpScreen.LOADING
    assert recognise_fp(items("Ready to Fly")) == FpScreen.READY_TO_FLY


def test_fp_state_machine_fuel_and_fly():
    clicked = []
    sm = FlightplanStateMachine(lambda b: clicked.append(b) or True, min_fuel_pct=60)
    r = sm.step(items("Fuel and Payload", "Fuel 35 %"))
    assert r.action == "click:refuel"
    r = sm.step(items("Fuel and Payload", "Fuel 100 %"))
    assert r.action == "click:fly" and sm.fly_clicked
    assert sm.step(items("Loading", "Please wait")).action == "done"


def test_fp_needs_plan_and_fuel_parse():
    sm = FlightplanStateMachine(lambda b: True)
    assert sm.step(items("Departure", "Destination", "Flight Plan")).action == "need_plan"
    assert parse_fuel_pct(items("Kraftstoff 72,5 %")) == 72.5


def test_fms_strategy():
    assert pick_fms_strategy("Cessna 172 G1000").name == "garmin_g1000_g3000"
    assert pick_fms_strategy("Airbus A320neo").name == "airliner_fmc"
    assert load_route_into_fms("Mystery Plane", lambda s: True, lambda k: None, lambda s: None) == "hand_fly"
    assert load_route_into_fms("Airbus A320", lambda s: True, lambda k: None, lambda s: None) == "loaded"
    assert load_route_into_fms("Airbus A320", lambda s: False, lambda k: None, lambda s: None) == "hand_fly"


# ---------- route setting ----------
from mfs_pilot.career.flightplan_ui import RouteGoal, RouteSetter, route_matches


class FakePlanner:
    """Fake screen: shows a planner whose fields change when 'typed + result clicked'."""
    def __init__(self, origin="EDDM", dest="LOWW", broken=False):
        self.origin, self.dest, self.broken = origin, dest, broken
        self.field, self.typed, self.log = None, "", []
        self.buf = None

    def screen(self):
        rows = [f"Departure {self.origin}", f"Destination {self.dest}", "Total Distance 200 nm"]
        its = [OcrItem(t, (50, 50 + 60 * i, 250, 80 + 60 * i), .9) for i, t in enumerate(rows)]
        if self.typed:
            its.append(OcrItem(f"{self.typed.upper()} Airport result", (50, 400, 300, 430), .9))
        return its

    # mouse API
    def click(self, x, y):
        self.log.append(("click", y))
        if y > 390 and self.typed and not self.broken:
            if self.field == "departure":
                self.origin = self.typed.upper()
            elif self.field == "destination":
                self.dest = self.typed.upper()
            self.typed = ""
        elif y < 120:
            self.field = "departure"
        elif y < 180:
            self.field = "destination"

    def type_text(self, t):
        self.typed = t

    def press_key(self, k, hold=0.06, modifiers=()):
        pass


def _setter(fake):
    class O2:
        def read(self, img):
            return fake.screen()
    return RouteSetter(lambda: np.zeros((10, 10, 3), np.uint8), O2(), fake, sleep=lambda s: None, settle=0)


def test_route_setter_sets_airports_and_verifies():
    fake = FakePlanner()
    res = _setter(fake).ensure_route(RouteGoal("EDDF", "EGLL"))
    assert res.ok, res.reason
    assert (fake.origin, fake.dest) == ("EDDF", "EGLL")
    assert route_matches(res.plan, RouteGoal("EDDF", "EGLL"))


def test_route_setter_already_correct_does_nothing():
    fake = FakePlanner("EDDF", "EGLL")
    res = _setter(fake).ensure_route(RouteGoal("EDDF", "EGLL"))
    assert res.ok and fake.log == []


def test_route_setter_failure_is_clean():
    fake = FakePlanner(broken=True)
    t = [0.0]
    s = _setter(fake)
    s._clock = lambda: (t.__setitem__(0, t[0] + 5) or t[0])
    res = s.ensure_route(RouteGoal("EDDF", "EGLL"))
    assert not res.ok and "departure" in res.reason


def test_state_machine_failed_result_and_route_set():
    fake = FakePlanner(broken=True)
    t = [0.0]
    s = _setter(fake)
    s._clock = lambda: (t.__setitem__(0, t[0] + 5) or t[0])
    sm = FlightplanStateMachine(lambda b: True, route_goal=RouteGoal("EDDF", "EGLL"), setter=s)
    st = sm.step(items("Departure EDDM", "Destination LOWW", "Flight Plan"))
    assert st.action == "failed" and st.reason
    fake2 = FakePlanner()
    sm2 = FlightplanStateMachine(lambda b: True, route_goal=RouteGoal("EDDF", "EGLL"), setter=_setter(fake2))
    assert sm2.step(items("Departure EDDM", "Destination LOWW", "Flight Plan")).action == "route_set"
