"""The pilot's mind: a full FakeSim demo flight must always explain itself (now / why / next), log its
decisions, and the snapshot must stay JSON-serialisable and small."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mfs_pilot import cli
from mfs_pilot.logbook import Logbook
from mfs_pilot.mind import Mind
from mfs_pilot.pilot import Pilot
from mfs_pilot.types import Phase, State
from mfs_pilot.web.bus import StatusBus

SNAP_KEYS = {"lang", "ts", "phase", "sub", "now", "why", "next", "focus", "checks", "stabilised", "mode",
             "mode_text", "confidence", "decisions", "decision_seq", "atc", "alerts", "engine", "wind",
             "sim_rate"}


class RecMind(Mind):
    """Records every computed snapshot: per phase (first one), all check ids, all `next` variants."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.per_phase, self.nexts, self.check_ids = {}, {}, set()

    def update(self, st, phase, ctl=None, ctx=None):
        super().update(st, phase, ctl, ctx)
        snap = self.snapshot()
        self.per_phase.setdefault(snap["phase"], snap)
        self.nexts.setdefault(snap["phase"], set()).add(tuple(n["text"] for n in snap["next"]))
        self.check_ids |= {c["id"] for c in snap["checks"]}


def fly(tmp_path, aircraft="c172", ap=True, force_ga=False, seed=3):
    sim, ac, plan, dg, ag = cli.build_demo(aircraft, wind_kt=8.0, seed=seed, **({} if ap else {"ap": False}))
    bus = StatusBus(track_interval_s=0.0)
    p = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=cli.ScriptedAtc(), atc_async=False, bus=bus,
              logger=Logbook(tmp_path, name="mind"), write_note=False, publish_hz=1000.0, mind_hz=1000.0,
              mind=RecMind(min_interval_s=0.0))
    forced = False
    for _ in range(300000):
        p.step()
        if force_ga and not forced and p.phase == Phase.APPROACH and p.sub == "" \
                and p.state.alt_agl_ft < 1500 and getattr(p.ctl, "final", False):
            p._go_around("test")
            forced = True
        if p.phase in (Phase.DONE, Phase.ABORT):
            break
    return p, bus, p.mind.per_phase, p.mind.nexts


def test_every_phase_explains_itself(tmp_path):
    p, bus, per_phase, nexts = fly(tmp_path)
    assert p.phase == Phase.DONE and p.ok, p.reason
    for ph in ("preflight", "engine_start", "taxi_out", "takeoff", "climb", "cruise", "descent", "approach",
               "landing", "rollout", "taxi_in", "shutdown"):
        assert ph in per_phase, ph
        s = per_phase[ph]
        assert s["now"] and s["why"] and s["next"], (ph, s["now"], s["why"], s["next"])
        assert SNAP_KEYS <= set(s)
        for n in s["next"]:
            assert n["text"] and n["trigger"]


def test_next_steps_update_and_decisions_logged(tmp_path):
    p, bus, per_phase, nexts = fly(tmp_path)
    assert len(nexts["cruise"]) > 1 or len(nexts["descent"]) > 1 or len(nexts["approach"]) > 1
    dec = p.mind.decisions()
    texts = " | ".join(d["text"] for d in dec)
    assert "Piste" in texts and "Wetter" in texts          # runway choice + weather go/no-go
    assert any(d["kind"] == "phase" for d in dec)
    assert [d["seq"] for d in dec] == sorted(d["seq"] for d in dec)
    assert len(dec) <= 200


def test_approach_stabilised_criteria_live(tmp_path):
    p, bus, per_phase, nexts = fly(tmp_path)
    ids = p.mind.check_ids
    assert {"stab_speed", "stab_sink", "stab_line", "stab_glide", "stab_flaps"} <= ids
    for c in per_phase["landing"]["checks"]:
        assert c["state"] in ("ok", "warn", "fail", "pending")


def test_go_around_is_a_decision(tmp_path):
    p, bus, per_phase, nexts = fly(tmp_path, force_ga=True, seed=7)
    assert p.go_arounds == 1
    assert any("Durchstarten" in d["text"] for d in p.mind.decisions())


def test_hand_flying_mode(tmp_path):
    p, bus, per_phase, nexts = fly(tmp_path, ap=False)
    assert per_phase["cruise"]["mode"] == "hand"
    assert any("Handflug" == s["mode_text"] for s in per_phase.values())


def test_bus_snapshot_json_and_small(tmp_path):
    p, bus, per_phase, nexts = fly(tmp_path)
    ms = p.mind.snapshot()
    assert len(json.dumps(ms)) < 60_000
    live = bus.get_snapshot(False)
    full = bus.get_snapshot(True)
    for sn in (live, full):
        json.dumps(sn)
    assert len(json.dumps(live)) < 60_000
    m = full["mind"]
    assert m["now"] and m["decisions"] and len(m["decisions"]) <= 200
    assert full["track"] and len(full["track"]) <= 600 and len(full["track"][0]) == 5
    r = full["route"]
    assert r["dep_runway"] and r["arr_runway"] and r["airports"] and "waypoints" in r and "fixes" in r
    assert len(live["mind"]["decisions"]) <= 8 and live["mind"]["decision_seq"] == m["decision_seq"]
    assert bus.decisions_since(0) and bus.track_since(full["track"][-1][0]) == []
    assert m["engine"]["fuel_gal"] >= 0 and "rpm" in m["engine"]


def test_atc_exchange_recorded(tmp_path):
    p, bus, per_phase, nexts = fly(tmp_path)
    atc = p.mind.snapshot()["atc"]
    assert any(a["dir"] == "atc" for a in atc)


def test_english_and_null_safety():
    m = Mind(lang="en")
    m.update(State(), Phase.CRUISE, None, {})
    s = m.snapshot()
    assert s["now"] and json.dumps(s)
    m.update(State(), "nonsense", {}, lambda: {})
    json.dumps(m.snapshot())
