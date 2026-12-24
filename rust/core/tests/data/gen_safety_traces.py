"""Record Python SafetyMonitor and Logbook behaviour for tests/safety_log.rs (run from any folder)."""
import dataclasses, json, random, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3]))
from mfs_pilot import logbook as lb                    # noqa: E402
from mfs_pilot.safety import SafetyMonitor             # noqa: E402
from mfs_pilot.types import Aircraft, Controls, Phase, State  # noqa: E402


def safety_runs():
    rng = random.Random(5)
    runs = []
    for extra, retract in (({}, False), ({"safety": {"stall_hold_s": 0.2, "vne_kt": 150.0, "x": 1}}, True),
                           ({"vne_kt": 130}, True)):
        mon = SafetyMonitor(Aircraft(name="t", title_match=[], retractable_gear=retract, extra=extra))
        steps, t = [], 0.0
        st = State(on_ground=False)
        for i in range(400):
            t += rng.choice((0.1, 0.5, 2.0))
            if i % 8 == 0:        # hold each situation for a few ticks (hysteresis, alert spacing)
                st = State(on_ground=rng.random() < 0.15, alt_agl_ft=rng.choice((3.0, 20.0, 45.0, 80.0, 300.0, 3000.0)),
                           ias_kt=rng.uniform(30, 200), gs_kt=rng.uniform(0, 70), vs_fpm=rng.uniform(-3000, 1000),
                           pitch_deg=rng.uniform(-35, 40), bank_deg=rng.uniform(-70, 70), p_rate=rng.uniform(-10, 10),
                           flaps=rng.choice((0.0, 0.05, 0.5, 1.0)), gear_down=rng.random() < 0.5)
                phase = rng.choice(list(Phase))
                hand = rng.random() < 0.5
            st.t = t
            cmd = rng.choice((None, Controls(), Controls(throttle=0.1), Controls(throttle=0.9)))
            r = mon.check(st, phase, cmd, hand)
            steps.append({"state": {k: getattr(st, k) for k in (
                "t", "on_ground", "alt_agl_ft", "ias_kt", "gs_kt", "vs_fpm", "pitch_deg", "bank_deg", "p_rate",
                "flaps", "gear_down")}, "phase": phase.value, "hand": hand,
                "cmd": None if cmd is None else dataclasses.asdict(cmd),
                "controls": dataclasses.asdict(r.controls), "alerts": r.alerts, "go_around": r.go_around,
                "override": r.override})
        runs.append({"extra": extra, "retract": retract, "vne": mon.vne, "steps": steps})
    return runs


def log_cases():
    def samples(log, phase, n, t, **kw):
        for i in range(n):
            log.sample(State(t=t + i, **kw), phase)
    cases = []
    for name, bad in (("good", False), ("bad", True)):
        d = Path(tempfile.mkdtemp())
        log = lb.Logbook(d, name=name)
        log.meta(aircraft="Cessna 172 (G1000)", origin="LOWI", destination="LOWS")
        log.phase(1.0, Phase.PREFLIGHT, Phase.TAKEOFF, "go")
        samples(log, Phase.TAKEOFF, 3, 2.0, ias_kt=62.4, on_ground=False, alt_msl_ft=1900.1234567, fuel_gal=40.0)
        log.status(3.0, Phase.TAKEOFF, {"cross_m": -3.25, "phase": "roll"})
        log.phase(10.0, Phase.TAKEOFF, Phase.CRUISE)
        samples(log, Phase.CRUISE, 5, 10.0, ias_kt=110.0, alt_msl_ft=5500.0 + (400 if bad else 0),
                fuel_gal=33.3, ap_master=True, sim_rate=4.0)
        samples(log, Phase.CRUISE, 2, 20.0, ias_kt=105.0, alt_msl_ft=5500.0, fuel_gal=33.0, sim_rate=1.0)
        log.status(30.0, Phase.APPROACH, {"gate": "too fast" if bad else "stable", "agl_ft": 498.7})
        if bad:
            log.event(31.0, "go_around", phase="approach", reason="unstable")
            log.event(32.0, "safety", phase="approach", alert="overspeed 150 kt (limit 140)", override=True)
            log.event(33.0, "retry", phase="approach", n=2, wait=1.5, why=None)
            log.error(34.0, "boom")
            log.touchdown(40.0, {"sink_fpm": -420.0, "cross_m": 9.5, "along_m": 800.0, "ias_kt": 61.0,
                                 "bounced": True})
            log.phase(41.0, Phase.LANDING, Phase.ABORT, "stopped")
            log.end(65.0, "failed", reason="stopped")
            extra = {"ingame_grade": "b", "credits": 120, "career": True}
        else:
            log.touchdown(40.0, {"sink_fpm": -95.0, "cross_m": 0.4, "along_m": 320.0, "ias_kt": 61.0,
                                 "bounced": False})
            log.phase(41.0, Phase.LANDING, Phase.DONE)
            log.end(3725.0, "ok", reason="")
            extra = {}
        log.command(41.0, Phase.DONE, State(t=41.0), Controls(throttle=0.12345), {"xtk_m": 1.5})
        log.close()
        text, _, _ = lb.build_flight_note(log.path, extra)
        for _ in range(2):
            lb.write_flight_note(log.path, d / "notes", extra)
        index = (d / "notes" / "INDEX.md").read_text(encoding="utf-8")
        cases.append({"name": name, "records": lb.read(log.path), "extra": extra,
                      "summary": lb.summarize(log.path), "note": text, "index": index})
    return cases


(HERE / "safety_log_traces.json").write_text(
    json.dumps({"safety": safety_runs(), "logs": log_cases()}, separators=(",", ":")), encoding="utf-8")
