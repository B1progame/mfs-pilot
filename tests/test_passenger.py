"""Passenger mode: live sim rate (manual/auto, below 1x), safety limits with alarms, emergency pause,
progress, and the `auto` session flow with a scripted dashboard command (no real MSFS)."""
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest

from mfs_pilot import cli
from mfs_pilot.logbook import Logbook
from mfs_pilot.pilot import Pilot, RatePolicy
from mfs_pilot.session import AutoSession
from mfs_pilot.types import Phase, State
from mfs_pilot.web.bus import StatusBus


# ---------------------------------------------------------------- helpers
class Rec(Pilot):
    """Pilot that records (phase, sim rate, progress) after every tick."""
    rec = None

    def step(self):
        ph = super().step()
        if self.rec is not None:
            prog = self.bus.get_snapshot(False)["progress"] if self.bus else {}
            self.rec.append((ph, self.sim.sim_rate, prog.get("overall_pct"), self.sim.paused))
        return ph


def make_pilot(tmp_path, bus, aircraft="jet", rate=None, **kw):
    sim, ac, plan, dg, ag = cli.build_demo(aircraft)
    p = Rec(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=cli.ScriptedAtc(), rate_policy=rate or RatePolicy(),
            logger=Logbook(tmp_path, name="pass"), dt=0.05, atc_async=False, bus=bus, realtime=0.0,
            publish_hz=1000.0, write_note=False, **kw)
    p.rec = []
    return sim, p


def st(**kw):
    base = dict(t=100.0, alt_msl_ft=6000.0, alt_agl_ft=5000.0, ias_kt=120.0, gs_kt=130.0, on_ground=False,
                ap_master=True, sim_rate=1.0)
    base.update(kw)
    return State(**base)


# ---------------------------------------------------------------- unit: safety cap
def test_safety_cap_per_phase_and_lead_time():
    p = RatePolicy(tod_margin_s=150.0)
    cap, _ = p.safety_cap(st(), Phase.CRUISE, ap_engaged=True, hand_fly=False)
    assert cap == 16.0
    assert p.safety_cap(st(), Phase.APPROACH, ap_engaged=True, hand_fly=False)[0] == 1.0
    assert p.safety_cap(st(on_ground=True), Phase.TAXI_OUT, ap_engaged=False, hand_fly=True)[0] == 1.0
    # lead time scales with the rate: 600 s of flight to top of descent allows 4x (4 * 150 = 600), not 8x
    cap, why = p.safety_cap(st(), Phase.CRUISE, ap_engaged=True, hand_fly=False, time_to_tod_s=600.0)
    assert cap == 4.0 and "top of descent" in why
    assert p.safety_cap(st(), Phase.CRUISE, ap_engaged=True, hand_fly=False, time_to_tod_s=100.0)[0] == 1.0
    # hazards
    for kw in ({"atc_pending": True}, {"recent_go_around": True}, {"engine_out": True}, {"turn_pending": True}):
        assert p.safety_cap(st(), Phase.CRUISE, ap_engaged=True, hand_fly=False, **kw)[0] == 1.0
    assert p.safety_cap(st(), Phase.CRUISE, ap_engaged=False, hand_fly=True)[0] == p.hand_fly_max
    assert p.safety_cap(st(p_rate=40.0), Phase.CRUISE, ap_engaged=True, hand_fly=False)[0] == 1.0


def test_floor_snap_and_warning():
    p = RatePolicy()
    assert p.floor(3.0) == 2.0 and p.floor(0.1) == 0.25 and p.snap(0.4) == 0.5 and p.snap(7) == 8.0
    assert p.lead_warning(8.0, 1000.0, None)           # 1000 s < 2 * 150 * 8
    assert not p.lead_warning(1.0, 10.0, None)
    assert not p.lead_warning(2.0, 5000.0, None)


# ---------------------------------------------------------------- bus
def test_bus_rate_commands_alarms_and_session():
    bus = StatusBus()
    bus.push_command("set_sim_rate", "0.25")
    bus.push_command("set_sim_rate", 0.5)
    assert bus.get_snapshot()["rate"] == {"mode": "manual", "user_rate": 0.5}
    bus.push_command("rate_mode", "auto")
    assert bus.get_snapshot()["rate"]["mode"] == "auto"
    for bad in (("set_sim_rate", 0.1), ("set_sim_rate", "x"), ("rate_mode", "turbo"), ("set_sim_rate", 500)):
        with pytest.raises(ValueError):
            bus.push_command(*bad)
    assert bus.push_command("start_flight")["value"] is None
    assert bus.push_command("start_flight", "force")["value"] == "force"
    assert bus.raise_alarm("a", "warn", "text one", sound=True) is True
    assert bus.raise_alarm("a", "warn", "text one") is False           # same text: no new alarm
    assert bus.raise_alarm("a", "critical", "text two") is True
    bus.push_command("ack_alarm", "a")
    snap = bus.get_snapshot(False)
    assert snap["alarms"][0]["acked"] and snap["alarm_seq"] == 2
    assert "ack_alarm" not in [c["name"] for c in bus.pop_commands()]  # handled by the bus itself
    bus.clear_alarm("a")
    assert bus.get_snapshot(False)["alarms"] == []
    bus.set_session(status="ready", message="m")
    bus.set_scan(found=True, summary={"origin": "AAAA"}, problems=[])
    bus.set_progress({"overall_pct": 5})
    snap = bus.get_snapshot(False)
    assert snap["session"]["status"] == "ready" and snap["scan"]["summary"]["origin"] == "AAAA"
    assert snap["progress"]["overall_pct"] == 5


# ---------------------------------------------------------------- pilot with FakeSim
def test_manual_rate_respected_then_forced_down_before_approach(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    bus.push_command("set_sim_rate", 8.0)
    sim, p = make_pilot(tmp_path, bus)
    s = p.run()
    assert s.ok, s.reason
    rates = {}
    for ph, r, _, _ in p.rec:
        rates.setdefault(ph, set()).add(round(r, 3))
    assert max(rates[Phase.CRUISE]) >= 2.0                           # user's rate respected in cruise
    assert max(rates.get(Phase.TAXI_OUT, {1.0})) <= 4.0             # straight taxi may run faster
    for ph in (Phase.TAKEOFF, Phase.APPROACH, Phase.LANDING, Phase.ROLLOUT):
        assert max(rates.get(ph, {1.0})) <= 1.0, (ph, rates[ph])     # forced down by the safety rules
    texts = [e["text"] for e in bus.get_snapshot()["events"]]
    assert any("Sim rate lowered" in t for t in texts)
    assert sim.sim_rate == 1.0                                        # back to 1x at the end


def test_below_one_rate_is_kept(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    bus.push_command("set_sim_rate", 0.5)
    sim, p = make_pilot(tmp_path, bus, "c172")
    for _ in range(300):
        p.step()
    assert sim.sim_rate == 0.5
    assert bus.get_snapshot(False)["rate"]["actual"] == 0.5
    bus.push_command("set_sim_rate", 0.25)
    for _ in range(300):
        p.step()
    assert sim.sim_rate == 0.25
    bus.push_command("rate_mode", "auto")
    for _ in range(300):
        p.step()
    assert sim.sim_rate == 1.0                                        # auto goes back to the pilot's choice


def test_emergency_pause_and_resume(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    bus.push_command("set_sim_rate", 4.0)
    sim, p = make_pilot(tmp_path, bus)
    for _ in range(40000):
        p.step()
        if p.phase == Phase.CRUISE and sim.sim_rate >= 2.0:
            break
    assert p.phase == Phase.CRUISE and sim.sim_rate >= 2.0
    p.engine_out = True                                               # engine failure at a high rate
    p.step()
    assert sim.paused and sim.sim_rate == 1.0
    al = {a["key"]: a for a in bus.get_snapshot(False)["alarms"]}
    assert al["engine_failure"]["level"] == "critical" and "paused" in al["engine_failure"]["text"]
    t0 = sim.t
    for _ in range(20):
        p.step()
    assert sim.t == t0 and sim.paused                                 # stays paused until the user resumes
    time.sleep(0.05)
    p.step()                                                          # (publishing is throttled by wall time)
    assert bus.get_snapshot(False)["rate"]["paused_reason"]
    bus.push_command("resume")
    p.step()
    assert not sim.paused
    assert "engine_failure" not in {a["key"] for a in bus.get_snapshot(False)["alarms"]}


def test_user_pause_resume_really_pauses_sim(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    sim, p = make_pilot(tmp_path, bus, "c172")
    for _ in range(50):
        p.step()
    bus.push_command("pause")
    p.step()
    assert sim.paused
    bus.push_command("resume")
    p.step()
    assert not sim.paused


def test_progress_monotonic_and_complete(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    sim, p = make_pilot(tmp_path, bus, "c172")
    s = p.run()
    assert s.ok
    vals = [v for _, _, v, _ in p.rec if v is not None]
    assert vals and all(0.0 <= v <= 100.0 for v in vals)
    assert all(b >= a for a, b in zip(vals, vals[1:]))
    assert vals[-1] == 100.0
    ph = bus.get_snapshot(False)["progress"]["phases"]
    assert all(v == 100.0 for v in ph.values())


# ---------------------------------------------------------------- the auto session
def _scan_ok(plan, ac):
    summ = {"aircraft": ac.name, "origin": plan.origin, "destination": plan.destination,
            "dep_runway": plan.dep_runway.ident, "arr_runway": plan.arr_runway.ident, "distance_nm": 22.0,
            "cruise_alt_ft": plan.cruise_alt_ft, "wind": "calm", "fuel": 30.0, "waypoints": []}
    return SimpleNamespace(found=True, plan=plan, aircraft=ac, weather=None, fuel_gal=30.0, problems=[],
                           summary=summ)


def _wait(fn, timeout=30.0):
    end = time.time() + timeout
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.01)
    return False


def test_auto_flow_with_scripted_start_command(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    sim, ac, plan, dg, ag = cli.build_demo("c172")
    made = []

    def pilot_factory(sim_, scan):
        p = Rec(sim_, scan.aircraft, scan.plan, taxi_graph=dg, arr_graph=ag, atc=cli.ScriptedAtc(),
                rate_policy=RatePolicy(), logger=Logbook(tmp_path, name="auto"), dt=0.05, atc_async=False,
                bus=bus, realtime=0.0, publish_hz=1000.0, write_note=False)
        p.rec = []
        made.append(p)
        return p

    sess = AutoSession(bus, sim_factory=lambda: sim, scan_fn=lambda s: _scan_ok(plan, ac),
                       pilot_factory=pilot_factory, once=True, poll_s=0.01)
    t = threading.Thread(target=sess.run, daemon=True)
    t.start()
    assert _wait(lambda: bus.get_snapshot(False)["session"]["status"] == "ready")
    snap = bus.get_snapshot(False)
    assert snap["scan"]["found"] and snap["scan"]["summary"]["origin"] == "DEMA"
    assert snap["connected"]                              # idle screen is live
    assert not made                                       # nothing flies before START
    bus.push_command("start_flight")                      # what the START button sends
    t.join(60)
    assert not t.is_alive()
    snap = bus.get_snapshot(False)
    assert snap["session"]["status"] == "complete" and snap["session"]["result"]["ok"]
    assert snap["session"]["result"]["grade"]
    assert snap["progress"]["overall_pct"] == 100.0
    vals = [v for _, _, v, _ in made[0].rec if v is not None]
    assert all(b >= a for a, b in zip(vals, vals[1:])) and 0.0 <= vals[0] <= vals[-1] <= 100.0


def test_auto_no_plan_does_not_start(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    sim, ac, plan, dg, ag = cli.build_demo("c172")
    scan = SimpleNamespace(found=False, plan=None, aircraft=ac, weather=None, fuel_gal=0.0,
                           problems=["nothing loaded"], summary={})
    made = []
    sess = AutoSession(bus, sim_factory=lambda: sim, scan_fn=lambda s: scan,
                       pilot_factory=lambda s, sc: made.append(1), poll_s=0.01)
    t = threading.Thread(target=sess.run, daemon=True)
    t.start()
    assert _wait(lambda: bus.get_snapshot(False)["session"]["status"] == "no_plan")
    assert "load a flight in the game" in bus.get_snapshot(False)["session"]["message"].lower()
    bus.push_command("start_flight")
    time.sleep(0.2)
    assert not made and bus.get_snapshot(False)["session"]["status"] == "no_plan"
    sess.stop()
    t.join(5)


def test_auto_waits_for_sim_then_start_now(tmp_path):
    bus = StatusBus(sample_interval_s=0.0)
    sim, ac, plan, dg, ag = cli.build_demo("c172")
    tries = []

    def factory():
        tries.append(1)
        if len(tries) < 3:
            raise RuntimeError("MSFS not running")
        return sim

    def pilot_factory(sim_, scan):
        return Pilot(sim_, scan.aircraft, scan.plan, taxi_graph=dg, arr_graph=ag, atc=cli.ScriptedAtc(),
                     logger=Logbook(tmp_path, name="a2"), dt=0.05, atc_async=False, bus=bus, write_note=False)

    sess = AutoSession(bus, sim_factory=factory, scan_fn=lambda s: _scan_ok(plan, ac), pilot_factory=pilot_factory,
                       start_now=True, once=True, poll_s=0.01, retry_s=0.3)
    t = threading.Thread(target=sess.run, daemon=True)
    t.start()
    assert _wait(lambda: len(tries) >= 2 and bus.get_snapshot(False)["session"]["status"] == "waiting_sim")
    t.join(60)
    assert len(tries) == 3 and bus.get_snapshot(False)["session"]["status"] == "complete"


def test_cli_without_subcommand_runs_auto(monkeypatch):
    seen = {}
    monkeypatch.setattr(cli, "cmd_auto", lambda a: seen.setdefault("a", a) and 0)
    assert cli.main([]) == 0
    assert seen["a"].cmd == "auto" and seen["a"].port == 8791
    seen.clear()
    assert cli.main(["-v", "--start-now", "--no-ui"]) == 0 and seen["a"].start_now
