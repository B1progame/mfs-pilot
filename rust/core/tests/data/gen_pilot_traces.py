"""Record whole flights of the Python Pilot on the fake sim, for tests/pilot.rs (run from any folder)."""
import json, sys
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3]))
from mfs_pilot import geo, logbook as lb                      # noqa: E402
from mfs_pilot.cli import build_demo                          # noqa: E402
from mfs_pilot.pilot import Pilot, RatePolicy                 # noqa: E402
from mfs_pilot.sim.fake import FakeSim                        # noqa: E402
from mfs_pilot.types import Phase, Plan, Runway, Waypoint     # noqa: E402

EVERY = 100
END = (Phase.DONE, Phase.ABORT)


def runway(icao, lat, lon):
    far = geo.offset(lat, lon, 90.0, 1400.0)
    return Runway(icao, "09", lat, lon, 90.0, 1400.0, 30.0, 500.0, far[0], far[1])


def fly(name, *, ap=None, wind=5.0, seed=5, manual=0.0, go_around=False, divert_at=None, dist_m=30000.0,
        model="c172", cruise=3500.0, divert=False,
        back_m=-15.0, side_m=0.0):
    dep = runway("DEMA", 47.0, 11.0)
    arr = runway("DEMB", *geo.offset(47.0, 11.0, 70.0, dist_m))
    start = geo.offset(*geo.offset(47.0, 11.0, 270.0, back_m), 0.0, side_m)
    sim = FakeSim(start[0], start[1], 90.0, aircraft=model, ap_available=ap, ground_elev_ft=500.0, seed=seed,
                  wind_kt=wind, wind_from_deg=130.0, parking_brake=True, runways=[dep, arr], ils_runway=arr)
    mid = geo.offset(47.0, 11.0, 80.0, dist_m * 0.45)
    plan = Plan("DEMA", "DEMB", dep, arr, cruise, [Waypoint(mid[0], mid[1], name="MID")])
    rate = RatePolicy()
    if manual:
        rate.mode, rate.user_rate = "manual", manual
    log = lb.Logbook(enabled=False)
    alt_rw = runway("DEMC", *geo.offset(47.0, 11.0, 40.0, 20000.0))
    cand = SimpleNamespace(icao="DEMC", runway=alt_rw, dist_nm=10.8, length_m=1400.0, paved=True,
                           headwind_kt=4.0, too_short=False, graph=None)
    airports = SimpleNamespace(candidates=lambda *a, **kw: [cand])
    pilot = Pilot(sim, sim.ac, plan, atc=None, atc_async=False, logger=log, rate_policy=rate,
                  weather_rules={"check": False}, write_note=False, airports=airports)
    extra = {"model": model, "ap": ap, "wind": wind, "seed": seed, "manual": manual, "go_around": go_around,
             "divert": vars(alt_rw) if divert else None, "dep": vars(dep), "arr": vars(arr), "start": start,
             "plan": {"cruise": cruise, "mid": mid}}
    return record(name, pilot, go_around, divert, extra)


def demo():
    """The demo flight of the command line, with taxi graphs at both ends."""
    sim, ac, plan, dg, ag = build_demo("c172", wind_kt=4.0, seed=3)
    extra = {"graph": dg.to_dict(), "arr_graph": ag.to_dict(), "dep": vars(plan.dep_runway),
             "arr": vars(plan.arr_runway), "start": [sim.read().lat, sim.read().lon, sim.read().heading_true],
             "cruise": plan.cruise_alt_ft, "mid": [plan.waypoints[0].lat, plan.waypoints[0].lon],
             "parking": [plan.parking_lat, plan.parking_lon], "paved": sim.paved, "model": "c172",
             "wind_from": 60.0, "wind": 4.0, "seed": 3, "ground": 300.0, "ap": None, "manual": 0.0,
             "go_around": False, "divert": None}
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=None, atc_async=False,
                  logger=lb.Logbook(enabled=False), weather_rules={"check": False}, write_note=False)
    return record("demo_with_taxi", pilot, False, False, extra)


def record(name, pilot, go_around, divert, extra):
    log = pilot.log
    frames, forced, asked, tick = [], False, False, 0
    for tick in range(200000):
        pilot.step()
        if tick % EVERY == 0:
            st = pilot.state
            frames.append([tick, pilot.phase.value, pilot.sub, st.lat, st.lon, st.alt_msl_ft, st.ias_kt,
                           st.heading_true, st.sim_rate])
        if go_around and not forced and pilot.phase == Phase.APPROACH and pilot.sub == "" \
                and pilot.state.alt_agl_ft < 900:
            pilot._go_around("test")
            forced = True
        if divert and not asked and pilot.phase == Phase.CRUISE:
            asked = pilot.request_divert()
        if pilot.phase in END:
            break
    s = pilot.summary()
    events = [[e["k"], e["t"], e.get("name") or e.get("to") or "touchdown", e.get("phase", "")]
              for e in log.events if e["k"] in ("event", "phase", "touchdown")]
    print(name, tick, s.phase.value, s.ok, s.reason, s.go_arounds, s.touchdown.get("sink_fpm"))
    return {**extra, "name": name, "ticks": tick, "frames": frames, "events": events,
            "ok": s.ok, "reason": s.reason, "phase": s.phase.value, "go_arounds": s.go_arounds}


runs = [fly("autopilot"), fly("hand_flown", ap=False, seed=7),
        fly("manual_rate_go_around", manual=4.0, go_around=True, seed=3), fly("divert", divert=True, seed=11),
        fly("taxi_line_up", seed=13, back_m=90.0, side_m=25.0), demo()]
(HERE / "pilot_traces.json").write_text(json.dumps({"every": EVERY, "runs": runs}, separators=(",", ":")),
                                        encoding="utf-8")
