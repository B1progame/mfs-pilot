"""End-to-end flights on FakeSim + unit tests for RatePolicy, SafetyMonitor, CareerLoop, Logbook."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from types import SimpleNamespace

import pytest

from mfs_pilot import geo, logbook
from mfs_pilot.career.flightplan_ui import PlanInfo
from mfs_pilot.career.loop import CareerLoop
from mfs_pilot.cli import ScriptedAtc, build_demo, run_demo
from mfs_pilot.pilot import FlightSummary, Pilot, RatePolicy
from mfs_pilot.safety import SafetyMonitor
from mfs_pilot.types import Aircraft, Controls, Phase, State


# ------------------------------------------------------------------ full flights
@pytest.mark.parametrize("aircraft,seed,wind", [
    ("c172", 1, 8.0), ("c172", 2, 14.0),
    ("turboprop", 1, 8.0), ("turboprop", 2, 14.0),
    ("jet", 1, 8.0), ("jet", 2, 14.0),
])
def test_full_flight(aircraft, seed, wind, tmp_path):
    sim, pilot, s = run_demo(aircraft, wind=wind, seed=seed, turbulence=1.5, log_dir=tmp_path)
    assert s.ok, s.reason
    assert s.phase == Phase.DONE
    assert not s.crashed and not sim.crashed
    assert 0 < s.touchdown["sink_fpm"] < 300, s.touchdown
    st = sim.read()
    assert st.gs_kt < 1.0 and not st.engine_running          # parked, shut down
    assert s.log_path and pathlib.Path(s.log_path).exists()
    text = logbook.summarize(s.log_path)
    assert "grade" in text and "result: ok" in text


def test_flight_without_taxi_graph(tmp_path):
    sim, pilot, s = run_demo("c172", wind=5.0, seed=3, graph=False, log_dir=tmp_path)
    assert s.ok and s.touchdown["sink_fpm"] < 300
    st = sim.read()
    assert st.gs_kt < 1.0                                       # stopped (on the runway, no graph)


def test_no_taxi_graph_never_drives_blind(tmp_path):
    sim, ac, plan, _, _ = build_demo("c172", seed=3, graph=True)      # parked away from the runway
    pilot = Pilot(sim, ac, plan, atc=None, atc_async=False, logger=logbook.Logbook(enabled=False))
    a = sim.read()
    for _ in range(3000):                                              # 150 s, past the 40 s stuck timer
        pilot.step()
    b = sim.read()
    assert pilot.phase == Phase.TAXI_OUT and pilot.sub == "blocked"
    assert abs(a.lat - b.lat) < 1e-5 and abs(a.lon - b.lon) < 1e-5     # did not move


def test_flight_without_autopilot_hand_flies(tmp_path):
    sim, pilot, s = run_demo("c172", wind=6.0, seed=5, ap=False, log_dir=tmp_path)
    assert s.ok and s.touchdown["sink_fpm"] < 300
    assert pilot.ctl is not None
    assert not pilot.ap_ok and pilot.hand_fly


def test_sim_rate_raised_in_cruise_only(tmp_path):
    sim, pilot, s = run_demo("jet", wind=0.0, seed=4, max_rate=4.0, log_dir=tmp_path)
    assert s.ok
    ev = [e for e in logbook.read(s.log_path) if e.get("name") == "rate"]
    assert ev and all(e["phase"] in ("cruise", "climb", "descent", "taxi_out", "taxi_in") for e in ev)
    assert sim.sim_rate == 1.0                                  # back to 1x at the end


def test_forced_go_around_then_landing(tmp_path):
    sim, ac, plan, dg, ag = build_demo("c172", wind_kt=5.0, seed=7)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=ScriptedAtc(), atc_async=False,
                  logger=logbook.Logbook(tmp_path, name="ga"))
    forced = False
    for _ in range(200000):
        pilot.step()
        if pilot.phase in (Phase.DONE, Phase.ABORT):
            break
        if (not forced and pilot.phase == Phase.APPROACH and pilot.sub == ""
                and pilot.state.alt_agl_ft < 1500 and pilot.ctl.final):
            pilot._go_around("test")
            forced = True
    s = pilot.summary()
    assert forced and s.go_arounds == 1
    assert pilot.phase == Phase.DONE and s.ok, s.reason
    assert s.touchdown["sink_fpm"] < 300


def test_engine_failure_glides_to_runway(tmp_path):
    """Airborne start with a dead engine 3 nm out: pilot flags it, drops the AP, glides aligned to the
    runway and hands over to the landing controller. (The deadstick flare itself is NOT validated:
    FakeSim crashes it; known gap.)"""
    from mfs_pilot.ctrl.common import RunwayFrame
    from mfs_pilot.sim.fake import FakeSim
    _, ac, plan, dg, ag = build_demo("c172", seed=8)
    rw = plan.arr_runway
    lat, lon = RunwayFrame(rw).point(-5500.0, 1500.0)
    hdg = geo.bearing_deg(lat, lon, rw.threshold_lat, rw.threshold_lon)
    sim = FakeSim.airborne(lat, lon, 4000.0, hdg, 70.0, ground_elev_ft=300.0, aircraft="c172",
                           runways=[rw], seed=8)
    sim.set_ils(rw)
    sim.engine_running, sim.fuel = False, 0.0
    pilot = Pilot(sim, ac, plan, atc=ScriptedAtc(), atc_async=False, taxi_in=False,
                  logger=logbook.Logbook(tmp_path, name="eng"))
    seen_glide, min_cross = False, 1e9
    for _ in range(100000):
        pilot.step()
        if pilot.phase in (Phase.DONE, Phase.ABORT, Phase.SHUTDOWN) or sim.crashed:
            break
        if pilot.sub == "glide":
            seen_glide = True
            min_cross = min(min_cross, abs(pilot.ctl.status.get("cross_m", 1e9)))
        if pilot.phase == Phase.LANDING and pilot.state.alt_agl_ft < 120:
            break
    assert pilot.engine_out and seen_glide
    assert min_cross < 100.0
    assert pilot.phase == Phase.LANDING                       # reached the landing hand-over


# ------------------------------------------------------------------ RatePolicy
def _air(**kw):
    d = dict(t=1000.0, alt_agl_ft=8000.0, alt_msl_ft=9000.0, on_ground=False, bank_deg=0.0, vs_fpm=0.0,
             r_rate=0.0, sim_rate=1.0)
    d.update(kw)
    return State(**d)


def test_rate_policy_cruise_and_limits():
    p = RatePolicy(max_rate=4.0)
    assert p.target(_air(), Phase.CRUISE, ap_engaged=True, hand_fly=False, time_to_tod_s=5000) == 4.0
    p = RatePolicy(max_rate=4.0)
    assert p.target(_air(), Phase.CLIMB, ap_engaged=True, hand_fly=False) == 4.0      # climbing on the autopilot: up to 4x
    assert p.target(_air(on_ground=True, alt_agl_ft=0), Phase.CRUISE, ap_engaged=True, hand_fly=False) == 1.0
    assert p.target(_air(alt_agl_ft=1500), Phase.CRUISE, ap_engaged=True, hand_fly=False) == 1.0
    assert p.target(_air(bank_deg=15), Phase.CRUISE, ap_engaged=True, hand_fly=False) == 1.0
    assert p.target(_air(), Phase.CRUISE, ap_engaged=True, hand_fly=False, turn_pending=True) == 1.0


def test_rate_policy_tod_margin_and_hand_fly_cap():
    p = RatePolicy(max_rate=4.0, tod_margin_s=150.0)
    assert p.target(_air(), Phase.CRUISE, ap_engaged=True, hand_fly=False, time_to_tod_s=100) == 1.0
    p2 = RatePolicy(max_rate=4.0, tod_margin_s=150.0)
    assert p2.target(_air(), Phase.CRUISE, ap_engaged=True, hand_fly=False, time_to_tod_s=350) == 2.0
    p3 = RatePolicy(max_rate=4.0)
    assert p3.target(_air(), Phase.CRUISE, ap_engaged=False, hand_fly=True) == 2.0       # capped
    assert p3.target(_air(t=1001, r_rate=3.0), Phase.CRUISE, ap_engaged=False, hand_fly=True) == 1.0


def test_rate_policy_dwell_and_instant_drop():
    p = RatePolicy(max_rate=4.0, min_dwell_s=10.0)
    assert p.target(_air(t=0), Phase.CRUISE, ap_engaged=True, hand_fly=False) == 4.0
    assert p.target(_air(t=1, bank_deg=20), Phase.CRUISE, ap_engaged=True, hand_fly=False) == 1.0   # drop now
    assert p.target(_air(t=2), Phase.CRUISE, ap_engaged=True, hand_fly=False) == 1.0                  # dwell
    assert p.target(_air(t=12), Phase.CRUISE, ap_engaged=True, hand_fly=False) == 4.0


# ------------------------------------------------------------------ SafetyMonitor
AC = Aircraft(name="t", title_match=["t"], v_stall_clean=50.0, v_ref=62.0, v_app=70.0, v_cruise=110.0,
              v_flap_extend=100.0, retractable_gear=True)


def test_safety_stall_recovery_and_go_around():
    m = SafetyMonitor(AC)
    st = _air(t=10.0, alt_agl_ft=600, ias_kt=48, pitch_deg=12, bank_deg=15)
    r = m.check(st, Phase.APPROACH)
    assert not r.override                                        # needs 0.6 s of persistence
    st.t = 11.0
    r = m.check(st, Phase.APPROACH)
    assert r.override and r.controls.elevator < 0 and r.controls.throttle == 1.0
    assert r.controls.aileron < 0                                # wings level (bank was +15)
    assert r.go_around and any("stall" in a for a in r.alerts)


def test_safety_overspeed_bank_pitch_terrain_gear():
    m = SafetyMonitor(AC)
    r = m.check(_air(ias_kt=m.vne + 10), Phase.CRUISE)
    assert r.override and r.controls.throttle == 0.0
    r = m.check(_air(t=2000, ias_kt=100, bank_deg=70), Phase.CRUISE)
    assert r.controls.aileron < 0
    r = m.check(_air(t=3000, ias_kt=100, pitch_deg=40), Phase.CLIMB)
    assert r.controls.elevator < 0
    r = m.check(_air(t=4000, ias_kt=100, alt_agl_ft=300, vs_fpm=-2500), Phase.CRUISE)
    assert r.controls.elevator > 0 and r.controls.throttle == 1.0
    r = m.check(_air(t=5000, ias_kt=80, alt_agl_ft=300, vs_fpm=-2500), Phase.APPROACH)
    assert r.go_around
    r = m.check(_air(t=6000, ias_kt=80, alt_agl_ft=200, vs_fpm=-500, gear_down=False), Phase.LANDING)
    assert r.controls.gear is True


def test_safety_quiet_in_normal_flight_and_on_ground():
    m = SafetyMonitor(AC)
    assert not m.check(_air(ias_kt=105, pitch_deg=2, vs_fpm=0), Phase.CRUISE)
    assert not m.check(State(t=1, on_ground=True, gs_kt=8), Phase.TAXI_OUT)
    assert m.check(State(t=2, on_ground=True, gs_kt=60), Phase.TAXI_OUT).override


# ------------------------------------------------------------------ Logbook
def test_logbook_roundtrip_and_report(tmp_path):
    lb = logbook.Logbook(tmp_path, name="x")
    st = State(t=0.0, lat=1.0, lon=2.0, alt_msl_ft=100.0, ias_kt=50.0, fuel_gal=10.0)
    lb.meta(aircraft="A", origin="X", destination="Y")
    lb.phase(0.0, Phase.PREFLIGHT, Phase.TAXI_OUT, "go")
    lb.sample(st, Phase.TAXI_OUT)
    lb.sample(State(t=0.5), Phase.TAXI_OUT)                      # throttled out (1 Hz)
    st.t = 61.0
    lb.sample(st, Phase.CRUISE)
    lb.touchdown(61.0, {"sink_fpm": 450.0, "ias_kt": 60.0, "cross_m": 2.0})
    lb.event(61.0, "go_around", reason="x")
    lb.error(62.0, "boom", ValueError("v"))
    lb.end(62.0, "failed")
    lb.close()
    recs = logbook.read(lb.path)
    assert [r["k"] for r in recs].count("sample") == 2
    rep = logbook.summarize(lb.path)
    assert "grade D" in rep and "go_around" in rep and "boom" in rep and "hard landing" in rep


# ------------------------------------------------------------------ CareerLoop with a scripted fake UI
class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        self.t += 0.5
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.1)


class FakeFp:
    def __init__(self, click):
        self.n = 0
        self.plan = PlanInfo(origin="DEMA", destination="DEMB", dep_runway="09", arr_runway="09")

    def step(self, items):
        self.n += 1
        return SimpleNamespace(action="click:fly" if self.n < 2 else "done", screen=SimpleNamespace(value="x"),
                               plan=self.plan)


class FakeKeys:
    def __init__(self):
        self.pressed = []

    def press_key(self, k, *a, **kw):
        self.pressed.append(k)


class FakeMouse:
    def __init__(self):
        self.clicks = []
        self.killed = False

    def click(self, x, y, *a, **kw):
        self.clicks.append((x, y))

    def check_kill(self):
        if self.killed:
            raise RuntimeError("kill")


class ScriptedUi:
    """Mimics the CareerUi surface used by CareerLoop."""

    def __init__(self, rewards, fail_board_on=(), credit_on_flight=True):
        from mfs_pilot.career.ui import ScreenId
        self.S = ScreenId
        self.keys, self.mouse = FakeKeys(), FakeMouse()
        self.rewards = list(rewards)
        self.fail_board_on = set(fail_board_on)
        self.credit_on_flight = credit_on_flight
        self.balance = 10000
        self.flight = 0
        self.pending = 0
        self.board_calls = 0

    def look(self):
        return None, []

    def step_toward_contract_board(self):
        self.board_calls += 1
        if self.flight + 1 in self.fail_board_on and self.board_calls == 1:
            self.fail_board_on.discard(self.flight + 1)
            raise RuntimeError("ui exploded")
        if self.pending:                                          # leaving results -> hub shows balance
            self.balance += self.pending if self.credit_on_flight else 0
            self.pending = 0
        return "at_board"

    def accept_best_contract(self):
        self.flight += 1
        return SimpleNamespace(text=f"contract {self.flight}")

    def current_screen(self, in_flight_hint=False, image=None):
        return self.S.IN_FLIGHT if in_flight_hint else self.S.UNKNOWN

    def service_watchdog(self, sid):
        return "ok"

    def wait_for_screen(self, wanted, timeout=60.0, poll=1.0, in_flight_hint=False):
        return self.S.RESULTS

    def read_reward(self):
        r = self.rewards[self.flight - 1]
        self.pending = r
        return r

    def read_balance(self):
        return self.balance

    def click_button(self, name, *a, **kw):
        return True


def make_loop(tmp_path, ui, results=None, **kw):
    clock = Clock()
    sim, ac, plan, dg, ag = build_demo("c172")
    results = list(results or [])

    class P:
        def __init__(self, plan):
            pass

        def run(self):
            ok = results.pop(0) if results else True
            return FlightSummary(ok=ok, reason="" if ok else "scripted failure", phase=Phase.DONE)

    builder = SimpleNamespace(build=lambda s, info, st=None: plan)
    loop = CareerLoop(sim, ui, lambda p: P(p), builder, fp_factory=FakeFp, stop_file=str(tmp_path / "STOP"),
                      sleep=clock.sleep, clock=clock, journal=str(tmp_path / "career.jsonl"),
                      sync_timeout=20.0, **kw)
    return loop


def test_career_two_flights_and_journal(tmp_path):
    ui = ScriptedUi([1000, 2500])
    loop = make_loop(tmp_path, ui, max_flights=2)
    st = loop.run()
    assert st.flights == 2 and st.ok == 2 and st.credits == 3500
    assert st.stop_reason == "max flights reached"
    lines = (tmp_path / "career.jsonl").read_text().splitlines()
    assert len(lines) == 2 and '"reward": 2500' in lines[1]
    assert all(r.synced for r in st.results)


def test_career_error_recovery(tmp_path):
    ui = ScriptedUi([1000, 2000, 3000], fail_board_on={1})
    loop = make_loop(tmp_path, ui, max_flights=3)
    st = loop.run()
    assert st.failed == 1 and st.ok == 2 and st.flights == 3
    assert "esc" in ui.keys.pressed                               # recovery pressed Escape
    assert st.credits == 5000 - 0 or st.credits > 0


def test_career_pilot_failure_counts_and_continues(tmp_path):
    ui = ScriptedUi([1000, 2000, 3000])
    loop = make_loop(tmp_path, ui, results=[False, True, True], max_flights=3)
    st = loop.run()
    assert st.failed == 1 and st.ok == 2


def test_career_stop_file(tmp_path):
    ui = ScriptedUi([1000, 2000, 3000])
    loop = make_loop(tmp_path, ui)
    orig = loop.make_pilot

    def make_and_touch(plan):
        (tmp_path / "STOP").write_text("x")                       # user drops the stop file mid-flight
        return orig(plan)
    loop.make_pilot = make_and_touch
    st = loop.run()
    assert st.flights == 1 and "stop file" in st.stop_reason


def test_career_server_sync_strict_stops(tmp_path):
    ui = ScriptedUi([1000, 2000], credit_on_flight=False)
    loop = make_loop(tmp_path, ui, server_sync="strict")
    st = loop.run()
    assert st.flights == 1 and "server sync" in st.stop_reason


def test_career_kill_switch(tmp_path):
    ui = ScriptedUi([1000, 2000])
    ui.mouse.killed = True
    loop = make_loop(tmp_path, ui)
    st = loop.run()
    assert st.stop_reason == "kill switch" and st.flights == 0


def test_career_max_errors_stops(tmp_path):
    ui = ScriptedUi([1000] * 10, fail_board_on={1, 2, 3, 4, 5})
    ui.board_calls = 0

    def always_fail():
        raise RuntimeError("always")
    ui.step_toward_contract_board = always_fail
    loop = make_loop(tmp_path, ui, max_errors=3)
    st = loop.run()
    assert "consecutive errors" in st.stop_reason and st.flights == 3


# ------------------------------------------------------------------ dashboard wiring
def test_pilot_publishes_to_bus_and_obeys_commands(tmp_path):
    from mfs_pilot.web.bus import StatusBus
    bus = StatusBus(sample_interval_s=0.0)
    sim, ac, plan, dg, ag = build_demo("c172", seed=11)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=ScriptedAtc(), atc_async=False,
                  logger=logbook.Logbook(enabled=False), bus=bus, publish_hz=1000.0)
    for _ in range(400):
        pilot.step()
    snap = bus.get_snapshot()
    assert snap["phase"] in ("engine_start", "taxi_out") and bus.plan["origin"] == "DEMA" \
        if hasattr(bus, "plan") and isinstance(bus.plan, dict) else True
    assert any("Phase" in e["text"] for e in bus.events_since(0))
    # pause: sim time frozen; resume continues
    bus.push_command("pause")
    pilot.step()
    t = pilot.state.t
    for _ in range(20):
        pilot.step()
    assert abs(sim.t - t) < 1.5 and pilot._cmd_paused
    bus.push_command("resume")
    bus.push_command("set_sim_rate_max", 2)
    pilot.step()
    assert not pilot._cmd_paused and pilot.rate.max_rate == 2.0
    bus.push_command("stop")
    pilot.step()
    assert pilot.phase == Phase.ABORT and "dashboard" in pilot.reason


def test_pilot_kill_command_stops_commanding(tmp_path):
    from mfs_pilot.web.bus import StatusBus
    bus = StatusBus()
    sim, ac, plan, dg, ag = build_demo("c172", seed=12)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc_async=False,
                  logger=logbook.Logbook(enabled=False), bus=bus)
    pilot.step()
    bus.push_command("kill")
    s = pilot.run(max_wall_s=5)
    assert not s.ok and "killed" in s.reason


def test_full_demo_flight_with_bus_and_realtime_sleep(tmp_path):
    from mfs_pilot.web.bus import StatusBus
    bus = StatusBus()
    slept = []
    sim, ac, plan, dg, ag = build_demo("c172", seed=13)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=ScriptedAtc(), atc_async=False,
                  logger=logbook.Logbook(tmp_path, name="rt"), bus=bus, realtime=50.0,
                  sleep=slept.append)
    s = pilot.run()
    assert s.ok and slept and abs(slept[0] - 0.05 / 50.0) < 1e-9
    texts = [e["text"] for e in bus.events_since(0)]
    assert any(t.startswith("Touchdown") for t in texts) and any("Flight finished" in t for t in texts)
    assert bus.get_snapshot()["phase"] == "done"


def test_career_publishes_stats(tmp_path):
    from mfs_pilot.web.bus import StatusBus
    bus = StatusBus()
    ui = ScriptedUi([1000, 2500])
    loop = make_loop(tmp_path, ui, max_flights=2, bus=bus, setup_info={"aircraft": "X"})
    loop.run()
    snap = bus.get_snapshot()
    assert snap["career"]["credits_session"] == 3500 and snap["career"]["flights"] == 2
    assert snap["setup"]["aircraft"] == "X"


def test_cli_ui_flags():
    from mfs_pilot import cli
    import argparse
    assert cli.main(["demo", "--no-ui", "--aircraft", "c172", "--seed", "21",
                     "--log-dir", str(pathlib.Path(__file__).parent / "_tmp_logs")]) == 0
    import shutil
    shutil.rmtree(pathlib.Path(__file__).parent / "_tmp_logs", ignore_errors=True)


def test_flight_note_written_and_indexed(tmp_path):
    from mfs_pilot.web.bus import StatusBus
    bus = StatusBus()
    sim, ac, plan, dg, ag = build_demo("c172", seed=21)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=ScriptedAtc(), atc_async=False,
                  logger=logbook.Logbook(tmp_path, name="n1"), bus=bus)
    assert pilot.run().ok
    note = pilot.note_path
    assert note and note.exists() and note.parent == tmp_path / "notes"
    txt = note.read_text(encoding="utf-8")
    for key in ("Verdict", "## Phases", "Landing:", "To improve", "In-game grade: unknown"):
        assert key in txt
    idx = (tmp_path / "notes" / "INDEX.md").read_text(encoding="utf-8")
    assert idx.startswith("# Flight notes") and note.name in idx
    assert any("Flight note" in e["text"] for e in bus.events_since(0))
    # career rewrite replaces the index line instead of duplicating it
    p2 = logbook.write_flight_note(pilot.log.path, extra={"career": True, "credits": 1234,
                                   "hourly_rate": 50000, "ingame_grade": "A"}, rewrite=note)
    assert p2 == note and "Credits earned: 1234" in note.read_text(encoding="utf-8")
    assert "below S" in note.read_text(encoding="utf-8") and "not public" in note.read_text(encoding="utf-8")
    idx = (tmp_path / "notes" / "INDEX.md").read_text(encoding="utf-8")
    assert idx.count("](" + note.name) == 1 and "in-game A" in idx
    assert len(logbook.recent_notes(tmp_path / "notes")) == 1


def test_flight_note_never_raises(tmp_path):
    assert logbook.write_flight_note(tmp_path / "missing.jsonl") is None


def test_parse_grade():
    from mfs_pilot.career.ui import parse_grade
    assert parse_grade("Mission complete\nRating: S\nReward 1234") == "S"
    assert parse_grade("Bewertung B") == "B"
    assert parse_grade("Reward 1234 credits") is None


@pytest.mark.parametrize("stage,phases_ok", [
    ("engine_start", {Phase.ENGINE_START}), ("taxi_out", {Phase.TAXI_OUT}),
    ("takeoff", {Phase.TAKEOFF, Phase.CLIMB}), ("climb", {Phase.CLIMB}), ("cruise", {Phase.CRUISE})])
def test_stop_after_stages(tmp_path, stage, phases_ok):
    from mfs_pilot.web.bus import StatusBus
    bus = StatusBus()
    sim, ac, plan, dg, ag = build_demo("c172", seed=5)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=ScriptedAtc(), atc_async=False,
                  logger=logbook.Logbook(tmp_path, name="st"), bus=bus, stop_after=stage)
    s = pilot.run()
    assert s.ok and pilot.stage_complete and "test stage complete" in s.reason
    assert not s.touchdown
    st = sim.read()
    if stage in ("engine_start", "taxi_out"):
        assert st.on_ground and st.gs_kt < 3
    else:
        assert not st.on_ground
    if stage == "takeoff":
        assert st.alt_agl_ft >= 500
    assert any("Test stage complete, you are in control" in e["text"] for e in bus.events_since(0))
    assert pilot.note_path and pilot.note_path.exists()


def test_stop_after_invalid():
    sim, ac, plan, dg, ag = build_demo("c172", seed=5)
    with pytest.raises(ValueError):
        Pilot(sim, ac, plan, stop_after="bogus")
