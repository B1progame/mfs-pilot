"""Command line: ``mfs-pilot demo | live | career | profile | calibrate | selftest``."""
from __future__ import annotations

import argparse
import json
import logging
import os
import sys
import time
from pathlib import Path
from typing import Optional

from . import geo
from .logbook import Logbook, summarize
from .nav.taxi_graph import TaxiGraph, from_local
from .types import Aircraft, Plan, Runway, Waypoint

ROOT = Path(__file__).resolve().parent.parent
log = logging.getLogger("mfs_pilot.cli")


# ====================================================================================== demo world
def make_demo_airport(icao: str, lat0: float, lon0: float, rw_len: float = 2600.0):
    """Small test airport in a local east/north frame: runway 09/27 along +east from (0,0),
    apron + parking south of it, hold-short node, parallel taxiway, three exits.
    Returns (TaxiGraph, Runway09, Runway27)."""
    g = TaxiGraph(icao, lat0, lon0)

    def ll(e, n):
        return from_local(lat0, lon0, e, n)
    pts = {0: (-150, -150), 1: (-150, -40), 2: (-25, -40), 3: (0, 0), 4: (500, 0), 5: (900, 0),
           6: (1300, 0), 7: (1700, 0), 8: (2100, 0), 9: (rw_len, 0), 10: (600, -150),
           11: (1300, -150), 12: (1700, -150), 13: (2100, -150)}
    for i, (e, n) in pts.items():
        g.add_node(*ll(e, n), node_id=i, ptype=2 if i == 2 else 1)
    g.add_edge(0, 1, "A")
    g.add_edge(1, 2, "A")
    g.add_edge(2, 3, "A")
    for a, b in ((3, 4), (4, 5), (5, 6), (6, 7), (7, 8), (8, 9)):
        g.add_edge(a, b, "RW09", 45.0, "runway")
    g.add_edge(0, 10, "B")
    g.add_edge(10, 11, "B")
    g.add_edge(11, 12, "B")
    g.add_edge(12, 13, "B")
    g.add_edge(6, 11, "C1")
    g.add_edge(7, 12, "C2")
    g.add_edge(8, 13, "C3")
    g.add_node(*ll(-230, -150), node_id=20, kind="parking", label="GATE_A 1")
    g.add_edge(20, 0, "", 10.0, "parking")
    g.add_node(*ll(600, -190), node_id=21, kind="parking", label="GATE_B 2")
    g.add_edge(21, 10, "", 10.0, "parking")
    g.add_runway("09", *ll(0, 0), 90.0, rw_len, 45.0, alt_m=0.0)
    g.add_runway("27", *ll(rw_len, 0), 270.0, rw_len, 45.0, alt_m=0.0)
    g.finalize()
    from .career.loop import runway_from_graph
    r09, r27 = runway_from_graph(g, "09", icao), runway_from_graph(g, "27", icao)
    return g, r09, r27


def pave_graph(sim, g: TaxiGraph) -> None:
    """Register taxiway rectangles as paved surface in FakeSim."""
    for e in g.edges:
        if e.kind in ("runway", "parking"):
            continue
        a, b = g.nodes[e.a], g.nodes[e.b]
        brg = geo.bearing_deg(a.lat, a.lon, b.lat, b.lon)
        sim.add_paved_rect(a.lat, a.lon, brg, geo.distance_m(a.lat, a.lon, b.lat, b.lon) + 5.0, 30.0)


DEMO = {   # aircraft preset -> (route nm, cruise ft, mid-leg offset nm)
    "c172": (22.0, 3500.0, 3.0),
    "c172_noap": (22.0, 3500.0, 3.0),
    "turboprop": (45.0, 8000.0, 5.0),
    "jet": (75.0, 10000.0, 6.0),
}


def build_demo(aircraft: str = "c172", wind_kt: float = 0.0, wind_from: float = 60.0, seed: int = 0,
               turbulence_kt: float = 0.0, graph: bool = True, noise: float = 0.0, ap: Optional[bool] = None):
    """-> (sim, Aircraft, Plan, dep_graph, arr_graph)."""
    from .sim.fake import FakeSim
    nm, cruise, off = DEMO[aircraft]
    lat0, lon0 = 47.0, 8.0
    dep_g, dep09, _ = make_demo_airport("DEMA", lat0, lon0)
    dlat, dlon = geo.offset(lat0, lon0, 85.0, nm * 1852.0)
    arr_g, arr09, _ = make_demo_airport("DEMB", dlat, dlon)
    for rw in (dep09, arr09):
        rw.elevation_ft = 300.0
    p1 = dep_g.nodes[20]
    start = (p1.lat, p1.lon, 90.0)
    if not graph:       # without taxiway data the pilot waits, so start on the runway (like ALT+N in MSFS)
        start = (dep09.threshold_lat, dep09.threshold_lon, dep09.heading_true)
    sim = FakeSim(*start, aircraft=aircraft, ground_elev_ft=300.0, seed=seed,
                  wind_kt=wind_kt, wind_from_deg=wind_from, turbulence_kt=turbulence_kt, noise=noise,
                  runways=[dep09, arr09], ap_available=ap)
    sim.set_ils(arr09)
    pave_graph(sim, dep_g)
    pave_graph(sim, arr_g)
    ac = sim.ac
    mid = geo.offset(*geo.offset(lat0, lon0, 85.0, nm * 1852.0 * 0.5), 355.0, off * 1852.0)
    plan = Plan(origin="DEMA", destination="DEMB", dep_runway=dep09, arr_runway=arr09,
                cruise_alt_ft=cruise, waypoints=[Waypoint(mid[0], mid[1], name="MID")],
                parking_lat=arr_g.nodes[21].lat, parking_lon=arr_g.nodes[21].lon)
    return sim, ac, plan, (dep_g if graph else None), (arr_g if graph else None)


class ScriptedAtc:
    """Demo ATC: returns canned clearance texts (exercises atc.policy.parse_clearance)."""

    def __init__(self):
        self.calls = []

    def request(self, goal, pilot):
        self.calls.append(goal)
        rw = pilot.dep_rw.ident
        if goal == "taxi":
            return f"Taxi to runway {rw} via Alpha, hold short of runway {rw}"
        if goal == "takeoff":
            return f"runway {rw} cleared for takeoff"
        return None


# ====================================================================================== plan files
def plan_from_json(path: str, sim=None, builder=None) -> Plan:
    from .career.flightplan_ui import PlanInfo
    from .career.loop import PlanBuilder
    data = json.loads(Path(path).read_text(encoding="utf-8"))

    def rw(d, icao):
        if isinstance(d, dict):
            return Runway(icao=icao, ident=d["ident"], threshold_lat=d["threshold_lat"],
                          threshold_lon=d["threshold_lon"], heading_true=d["heading_true"],
                          length_m=d["length_m"], width_m=d.get("width_m", 30.0),
                          elevation_ft=d.get("elevation_ft", 0.0), far_lat=d.get("far_lat", 0.0),
                          far_lon=d.get("far_lon", 0.0), ils_freq_mhz=d.get("ils_freq_mhz"))
        return None
    dep, arr = rw(data.get("dep_runway"), data.get("origin", "")), rw(data.get("arr_runway"), data.get("destination", ""))
    if dep and arr:
        wps = [Waypoint(w["lat"], w["lon"], w.get("alt_ft"), w.get("name", "")) for w in data.get("waypoints", [])]
        pk = data.get("parking", {})
        return Plan(origin=data.get("origin", ""), destination=data.get("destination", ""), dep_runway=dep,
                    arr_runway=arr, cruise_alt_ft=float(data.get("cruise_alt_ft", 5000)), waypoints=wps,
                    parking_lat=pk.get("lat", 0.0), parking_lon=pk.get("lon", 0.0))
    info = PlanInfo(origin=data.get("origin", ""), destination=data.get("destination", ""),
                    dep_runway=str(data.get("dep_runway", "") or ""), arr_runway=str(data.get("arr_runway", "") or ""),
                    cruise_alt_ft=data.get("cruise_alt_ft"))
    return (builder or PlanBuilder()).build(sim, info)


# ====================================================================================== commands
def _print_summary(s, sim_extra="") -> None:
    print(f"result: {'OK' if s.ok else 'FAILED'}  reason: {s.reason}  final phase: {s.phase.value}")
    print(f"sim time: {s.sim_s / 60:.1f} min   go-arounds: {s.go_arounds}   alerts: {len(s.alerts)}")
    if s.touchdown:
        td = s.touchdown
        print("touchdown: sink %.0f fpm, ias %.0f kt, cross %.1f m, along %.0f m" % (
            td.get("sink_fpm", 0) or 0, td.get("ias_kt", 0) or 0, td.get("cross_m", 0) or 0, td.get("along_m", 0) or 0))
    if s.log_path:
        print("log:", s.log_path)


def start_ui(a, demo: bool = False):
    """-> (bus, handle) or (None, None) when the UI is disabled/unavailable."""
    if not getattr(a, "ui", True):
        return None, None
    from .web.bus import StatusBus
    from .web.server import start_server
    bus = StatusBus()
    try:
        from .web.remote import RemoteBridge
        remote = RemoteBridge(bus, keys_allowed=not demo)        # off unless switched on in the app
        h = start_server(bus, getattr(a, "port", 8791), open_browser=getattr(a, "open", False), demo=demo,
                         remote=remote)
        remote.start()
    except OSError as e:
        print(f"dashboard not started ({e}); use --port or --no-ui")
        return None, None
    print("Dashboard:", h.url)
    return bus, h


def run_demo(aircraft="c172", wind=0.0, wind_dir=60.0, seed=0, graph=True, atc=True, max_rate=1.0,
             log_dir=None, turbulence=0.0, dt=0.05, ap=None, verbose=False, bus=None, realtime=0.0):
    from .pilot import Pilot, RatePolicy
    sim, ac, plan, dg, ag = build_demo(aircraft, wind, wind_dir, seed, turbulence, graph, ap=ap)
    lb = Logbook(log_dir or ROOT / "runs", name=f"demo_{aircraft}_{seed}")
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=ScriptedAtc() if atc else None,
                  rate_policy=RatePolicy(max_rate=max_rate), logger=lb, dt=dt, atc_async=False, bus=bus,
                  realtime=realtime)
    s = pilot.run()
    return sim, pilot, s


def cmd_demo(a) -> int:
    t0 = time.time()
    bus, h = start_ui(a)
    if bus is not None and a.realtime == 0.0:
        a.realtime = 20.0           # watchable by default when the dashboard is on
    sim, pilot, s = run_demo(a.aircraft, a.wind, a.wind_dir, a.seed, not a.no_graph, not a.no_atc,
                             a.max_rate, a.log_dir, a.turbulence, ap=(False if a.no_ap else None),
                             bus=bus, realtime=a.realtime)
    if h is not None:
        time.sleep(3.0)
        h.stop()
    _print_summary(s)
    print(f"wall time {time.time() - t0:.1f}s")
    if s.log_path:
        print()
        print(summarize(s.log_path))
    return 0 if s.ok else 1


def _connect(aircraft_profile: Optional[str] = None):
    from .sim.msfs import MsfsSim
    sim = MsfsSim()
    sim.connect()
    ac = sim.derive_profile() if not aircraft_profile else None
    if aircraft_profile:
        from . import profile as P
        ac = P.load(aircraft_profile)
        sim.set_profile(ac)
    return sim, ac


def _graph_loader(root: Optional[str] = None):
    from .nav import facility
    root = root or str(ROOT / "profiles" / "airports")
    reader = None
    try:
        if facility.find_sdk_dll():
            reader = facility.FacilityReader()
    except Exception:  # noqa: BLE001
        reader = None

    def load(icao):
        return facility.get_graph(icao, root, reader)
    load.reader = reader
    return load


def _atc_agent(a, ui_objs=None):
    if not getattr(a, "atc", False):
        return None
    from .atc.menu import AtcMenu
    from .pilot import MenuAtc
    from .ui.input import InputController
    from .ui.ocr import default_engine
    from .ui.window import MsfsCapture, focus_window, is_foreground
    cap = MsfsCapture()

    def grab():
        win = cap.refresh()                            # only read the screen while it really shows MSFS
        from .ui.window import is_covered
        return cap.grab() if win is not None and is_foreground(win) and not is_covered(win) else None

    def focus() -> bool:
        win = cap.refresh()
        for _ in range(5):                             # the user is often looking at the app: fetch MSFS first
            if win is None or is_foreground(win):
                break
            focus_window(win)
            time.sleep(0.4)
        if win is None or not is_foreground(win):      # never type ATC digits into another program
            raise RuntimeError("MSFS is not in front, ATC key not sent")
        return True
    inp = ui_objs or InputController(window=cap.refresh, dry_run=False, focus=focus)
    menu = AtcMenu(grab, default_engine(), keys=inp, open_key=a.atc_key,
                   calibration_path=str(ROOT / "runs" / "atc_region.json"))
    read = menu.wait_for_menu

    def logged(*args, **kw):                            # what the radio saw, for fixing it later
        if menu.unavailable:
            return read(*args, **kw)
        opts = read(*args, **kw)
        try:
            (ROOT / "runs").mkdir(exist_ok=True)
            with open(ROOT / "runs" / "atc.log", "a", encoding="utf-8") as f:
                f.write(time.strftime("%H:%M:%S ") + repr(opts) + "\n")
                if not opts:                            # menu not read: note what was on the screen
                    img = menu.grab()
                    seen = [] if img is None else [i.text for i in menu.ocr.read(img)]
                    f.write("         screen: " + repr(seen)[:1500] + "\n")
                    if menu.unavailable:
                        f.write("         ATC window did not open twice: pausing it for 10 min. In MSFS bind "
                                f"the key '{a.atc_key}' to the ATC window (Controls > Keyboard).\n")
        except Exception:                       # diagnostics must never stop the radio
            pass
        return opts
    menu.wait_for_menu = logged
    reader = None
    if os.environ.get("MFS_PILOT_COHERENT", "1") != "0":   # UNVERIFIED read-only clearance text (port 19999)
        from .ui.coherent import text_reader
        reader = text_reader(ROOT / "runs" / "coherent_dump.json")
    return MenuAtc(menu, text_reader=reader)


def _calibration_checklist(ac) -> list:
    cal = ac.extra.get("calibration", {}) if isinstance(ac.extra, dict) else {}
    return [{"item": "profile verified", "done": bool(ac.extra.get("verified", not ac.extra.get("derived", False)))},
            {"item": "control polarity checked", "done": bool(cal.get("control_polarity_checked"))},
            {"item": "ATC menu region", "done": (ROOT / "runs" / "atc_region.json").exists()}]


def _summary_from_plan(plan, ac, fuel: float = 0.0) -> dict:
    return {"source": "plan file", "aircraft": getattr(ac, "name", None), "origin": plan.origin,
            "destination": plan.destination,
            "waypoints": [{"name": w.name, "lat": w.lat, "lon": w.lon, "alt": w.alt_ft} for w in plan.waypoints],
            "cruise_alt_ft": plan.cruise_alt_ft, "dep_runway": plan.dep_runway.ident,
            "arr_runway": plan.arr_runway.ident, "fuel": round(fuel, 1), "found": True}


def make_scan_fn(a, builder=None, reader=None):
    """-> scan(sim) -> ScanResult-like. ``--plan`` overrides the scan of the loaded flight."""
    from types import SimpleNamespace

    def scan(sim):
        if getattr(a, "plan", None):
            plan = plan_from_json(a.plan, sim, builder)
            ac = sim.derive_profile() if not getattr(a, "profile", None) else None
            try:
                fuel = sim.read().fuel_gal
            except Exception:  # noqa: BLE001
                fuel = 0.0
            return SimpleNamespace(found=True, plan=plan, aircraft=ac, weather=None, fuel_gal=fuel,
                                   problems=[], summary=_summary_from_plan(plan, ac, fuel))
        try:
            from .scan import scan_loaded_flight
        except ImportError:
            return SimpleNamespace(found=False, plan=None, aircraft=None, weather=None, fuel_gal=0.0,
                                   problems=["scan module not available"], summary={})
        return scan_loaded_flight(sim, facility_reader=reader, airports_dir=getattr(a, "airports", None))
    return scan


def cmd_auto(a) -> int:
    """Passenger mode: dashboard + wait for MSFS + scan the loaded flight + START on the page."""
    from .career.loop import PlanBuilder
    from .pilot import Pilot, RatePolicy
    from .session import AutoSession
    a.ui = True
    bus, h = start_ui(a)
    if bus is None:
        return 1
    loader = _graph_loader(getattr(a, "airports", None))
    builder = PlanBuilder(graph_loader=loader)

    def sim_factory():
        from .sim.msfs import MsfsSim
        sim = MsfsSim()
        sim.connect(timeout=4.0)
        if a.profile:
            from . import profile as P
            sim.set_profile(P.load(a.profile))
        return sim

    def on_sim_ready(sim):
        bus.set_setup(connection={"state": "connected", "detail": "Connected to MSFS"})
        try:
            bus.set_setup(capabilities=sim.capabilities(), aircraft=sim.detect_aircraft_title())
        except Exception:  # noqa: BLE001
            pass

    from .ui.ocr import default_engine
    a.atc = not getattr(a, "no_atc", False) and default_engine().available   # radio on when we can read the menu

    from .ui.mission import MissionWatcher
    prompts = MissionWatcher().start() if default_engine().available else None

    def pilot_factory(sim, scan):
        ac = scan.aircraft or sim.derive_profile()
        sim.set_profile(ac)
        plan = scan.plan
        from .ui.intercom import press_enter
        return Pilot(sim, ac, plan, taxi_graph=builder.graph(plan.origin) if plan.origin else None,
                     # with the panel reader, only ask it to look now: a blind Enter could answer twice
                     intercom=prompts.poke if prompts else press_enter, prompts=prompts, weather_rules={"warn_only": True},   # warn, never cancel
                     arr_graph=builder.graph(plan.destination) if plan.destination else None,
                     atc=_atc_agent(a), rate_policy=RatePolicy(max_rate=a.max_rate, cruise_min_rate=4.0, tod_margin_s=30.0, tod_lead_s=10.0, min_dwell_s=30.0,
                                             hand_fly_max=1.0),   # live: hand flying swings above 1x
                     logger=Logbook(ROOT / "runs", name="auto"), takeover="off", bus=bus,
                     caps=sim.capabilities())

    session = AutoSession(bus, sim_factory=sim_factory, scan_fn=make_scan_fn(a, builder, loader.reader),
                          pilot_factory=pilot_factory, start_now=a.start_now, once=a.once,
                          on_sim_ready=on_sim_ready)
    print("Passenger mode. Open", h.url, "- start MSFS, load your flight, then press START on the page.")
    try:
        session.run()
    except KeyboardInterrupt:
        session.stop()
    finally:
        h.stop()
    return 0


def cmd_live(a) -> int:
    from .career.loop import PlanBuilder
    from .pilot import Pilot, RatePolicy
    sim, ac = _connect(a.profile)
    print("aircraft profile:", ac.name, "| caps:", sim.capabilities())
    loader = _graph_loader(a.airports)
    builder = PlanBuilder(graph_loader=loader)
    plan = plan_from_json(a.plan, sim, builder) if a.plan else builder.build(sim, __import__(
        "mfs_pilot.career.flightplan_ui", fromlist=["PlanInfo"]).PlanInfo())
    dep_g, arr_g = builder.graph(plan.origin) if plan.origin else None, builder.graph(plan.destination) if plan.destination else None
    lb = Logbook(ROOT / "runs", name="live")
    print("plan:", plan.origin, plan.dep_runway.ident, "->", plan.destination, plan.arr_runway.ident,
          "cruise", plan.cruise_alt_ft)
    print("KEEP A HAND ON THE SIM. Kill switch: F12 (ATC/UI inputs). Starting in 5 s ...")
    time.sleep(5)
    bus, h = start_ui(a)
    if bus is not None:
        bus.set_setup(connection="connected", aircraft=ac.name, profile=ac.name,
                      capabilities=sim.capabilities(),
                      calibration=_calibration_checklist(ac))
    pilot = Pilot(sim, ac, plan, taxi_graph=dep_g, arr_graph=arr_g, atc=_atc_agent(a),
                  rate_policy=RatePolicy(max_rate=a.max_rate), logger=lb, takeover=a.takeover, bus=bus,
                  stop_after=getattr(a, "stop_after", None))
    s = pilot.run()
    if h is not None:
        h.stop()
    _print_summary(s)
    return 0 if s.ok else 1


def cmd_career(a) -> int:
    from .career.flightplan_ui import FlightplanStateMachine
    from .career.loop import CareerLoop, PlanBuilder
    from .career.ui import CareerUi
    from .pilot import Pilot, RatePolicy
    from .ui.input import InputController
    from .ui.ocr import default_engine
    from .ui.window import MsfsCapture, focus_window
    sim, ac = _connect(a.profile)
    cap = MsfsCapture()
    inp = InputController(window=cap.refresh, dry_run=a.dry_run,
                          focus=lambda: bool(cap.refresh() and focus_window(cap.refresh())))
    ui = CareerUi(cap.grab, default_engine(), inp, debug_dir=a.debug_dir)
    builder = PlanBuilder(graph_loader=_graph_loader(a.airports))
    atc = _atc_agent(a, inp)
    bus, h = start_ui(a)

    def make_pilot(plan):
        cur = sim.derive_profile() if not a.profile else ac       # aircraft may differ per contract
        return Pilot(sim, cur, plan, taxi_graph=builder.graph(plan.origin) if plan.origin else None,
                     arr_graph=builder.graph(plan.destination) if plan.destination else None, atc=atc,
                     rate_policy=RatePolicy(max_rate=a.max_rate), logger=Logbook(ROOT / "runs", name="career"),
                     takeover="off", bus=bus)
    loop = CareerLoop(sim, ui, make_pilot, builder, fp_factory=lambda click: FlightplanStateMachine(click),
                      stop_file=a.stop_file, max_flights=a.max_flights, max_hours=a.max_hours,
                      journal=str(ROOT / "runs" / "career_log.jsonl"), server_sync=a.server_sync, bus=bus,
                      setup_info=dict(connection="connected", aircraft=ac.name, profile=ac.name,
                                      capabilities=sim.capabilities(), calibration=_calibration_checklist(ac)))
    print("Career loop: create the file %r to stop after the current flight; F12 = kill switch." % a.stop_file)
    stats = loop.run()
    if h is not None:
        h.stop()
    print(f"flights {stats.flights} ok {stats.ok} failed {stats.failed} credits {stats.credits} "
          f"({stats.credits_per_hour:.0f}/h) stop: {stats.stop_reason}")
    return 0


def cmd_profile(a) -> int:
    from . import profile as P
    if a.offline:
        from .sim.fake import PRESETS
        print(json.dumps(P.to_dict(PRESETS[a.offline]["aircraft"]), indent=2))
        return 0
    from .sim.probe import probe_connection
    res = probe_connection(15.0)
    print("\n".join(res.lines()))
    if not res.ok:
        return 1
    sim, ac = _connect(a.profile)
    print("title:", sim.detect_aircraft_title())
    print("capabilities:", json.dumps(sim.capabilities(), indent=2))
    print(json.dumps(P.to_dict(ac), indent=2))
    return 0


def cmd_calibrate(a) -> int:
    """Ground-only control polarity check + ATC menu region calibration.

    Sends small commands and reads the surface position SimVars; YOU confirm visually in external
    view whether the surface moved the expected way. Needs --on-ground-confirmed (aircraft parked,
    brake on, nobody in front). Writes ``elevator_sign`` etc. into profiles/auto/<slug>.json."""
    from . import profile as P
    from .types import Controls
    if a.atc_region:
        from .atc.menu import AtcMenu
        from .ui.ocr import default_engine
        from .ui.window import MsfsCapture
        cap = MsfsCapture()
        input("Open the ATC menu in MSFS (so numbered options are visible), then press Enter here ... ")
        time.sleep(1.0)
        m = AtcMenu(cap.grab, default_engine(), calibration_path=str(ROOT / "runs" / "atc_region.json"))
        print("detected ATC menu region:", m.calibrate())
        return 0
    if not a.on_ground_confirmed:
        print("Refusing: pass --on-ground-confirmed to confirm the aircraft is parked on the ground with "
              "the parking brake set and the area in front is clear. (Controls will be moved a little.)")
        return 2
    sim, ac = _connect(a.profile)
    st = sim.read()
    if not st.on_ground or st.gs_kt > 2.0:
        print("Refusing: aircraft is not stationary on the ground.")
        return 2
    sim.apply(Controls(parking_brake=True))
    axes = [("elevator", "ELEVATOR POSITION", "elevator", "TRAILING EDGE UP (nose-up)"),
            ("aileron", "AILERON POSITION", "aileron", "RIGHT aileron UP / LEFT aileron DOWN (roll right)"),
            ("rudder", "RUDDER POSITION", "rudder", "rudder deflected to the RIGHT (yaw right)")]
    signs = {}
    for name, var, field, expect in axes:
        base = sim.read_var(var, "percent over 100")
        sim.apply(Controls(**{field: 0.6}))
        time.sleep(1.5)
        pos = sim.read_var(var, "percent over 100")
        sim.apply(Controls(**{field: 0.0}))
        time.sleep(0.8)
        print(f"{name}: command +0.6 -> {var} {base} -> {pos}")
        ans = input(f"  In external view: did the {name} show {expect}? [y/n/skip] ").strip().lower()
        if ans == "y":
            signs[name + "_sign"] = ac.__dict__[name + "_sign"]
        elif ans == "n":
            signs[name + "_sign"] = -ac.__dict__[name + "_sign"]
    for k, v in signs.items():
        setattr(ac, k, v)
    ac.extra.setdefault("calibration", {})["control_polarity_checked"] = True
    path = P.save(ac, ROOT / "profiles" / "auto" / (P.slugify(sim.detect_aircraft_title()) + ".json"))
    print("signs:", signs, "-> saved", path)
    print("NOTE: steering polarity is checked in the first taxi (watch the nose wheel). "
          "Delete the file to undo.")
    return 0


def cmd_ui_demo(a) -> int:
    bus, h = start_ui(a, demo=True)
    if bus is None:
        return 1
    print("Synthetic flight feeding the dashboard. Ctrl+C to stop.")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        h.stop()
    return 0


def cmd_selftest(a) -> int:
    from . import profile as P
    from .atc.policy import parse_clearance
    from .pilot import RatePolicy
    from .safety import SafetyMonitor
    from .types import Phase, State
    checks = []

    def check(name, fn):
        try:
            ok = bool(fn())
            checks.append((name, ok, ""))
        except Exception as e:  # noqa: BLE001
            checks.append((name, False, f"{type(e).__name__}: {e}"))
    check("profiles load", lambda: len(P.load_all(ROOT / "profiles")) >= 3)
    check("clearance parser", lambda: parse_clearance("Taxi to runway 26L via Alpha, B, hold short of runway 26L").runway == "26L")
    check("rate policy cruise 4x", lambda: RatePolicy().target(State(t=100, alt_agl_ft=8000, alt_msl_ft=9000,
                                                                      on_ground=False), Phase.CRUISE, ap_engaged=True,
                                                               hand_fly=False, time_to_tod_s=2000) == 4.0)
    def stall():
        m = SafetyMonitor(P.generic())
        m.check(State(t=10, alt_agl_ft=500, ias_kt=40, on_ground=False), Phase.CLIMB)
        return m.check(State(t=11, alt_agl_ft=500, ias_kt=40, on_ground=False), Phase.CLIMB).override
    check("safety stall override", stall)

    def quick():
        sim, p, s = run_demo("c172", log_dir=ROOT / "runs", seed=1)
        return s.ok
    check("c172 demo flight on FakeSim", quick)
    for n, ok, err in checks:
        print(("PASS " if ok else "FAIL ") + n + (f"  ({err})" if err else ""))
    return 0 if all(ok for _, ok, _ in checks) else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="mfs-pilot", description="Hands-off MSFS 2024 autopilot")
    ap.add_argument("-v", "--verbose", action="store_true")
    sub = ap.add_subparsers(dest="cmd")

    def ui_args(p):
        p.add_argument("--ui", action=argparse.BooleanOptionalAction, default=True,
                       help="web dashboard (default on; --no-ui to disable)")
        p.add_argument("--port", type=int, default=8791, help="dashboard port")
        p.add_argument("--open", action="store_true", help="open the browser")

    au = sub.add_parser("auto", help="passenger mode (default): dashboard, scan the loaded flight, START on the page")
    au.add_argument("--profile", default=None, help="profile JSON (default: auto detect/derive)")
    au.add_argument("--airports", default=None, help="dir with cached airport graphs (ICAO.json)")
    au.add_argument("--max-rate", type=float, default=4.0, help="highest sim rate the pilot picks in auto mode")
    au.add_argument("--atc", action="store_true", help="use the ATC menu (OCR + keys)")
    au.add_argument("--atc-key", default="scrolllock", help="key that opens the ATC menu")
    au.add_argument("--plan", default=None, help="fly this plan JSON instead of scanning the loaded flight")
    au.add_argument("--start-now", action="store_true", help="start as soon as a flight is detected")
    au.add_argument("--once", action="store_true", help="exit after one flight")
    ui_args(au)
    au.set_defaults(fn=cmd_auto)
    d = sub.add_parser("demo", help="fly a complete flight on the built-in FakeSim")
    d.add_argument("--aircraft", default="c172", choices=sorted(DEMO))
    d.add_argument("--wind", type=float, default=0.0, help="wind speed kt")
    d.add_argument("--wind-dir", type=float, default=60.0, help="wind FROM direction (runway is 090)")
    d.add_argument("--turbulence", type=float, default=0.0)
    d.add_argument("--seed", type=int, default=0)
    d.add_argument("--max-rate", type=float, default=1.0)
    d.add_argument("--no-graph", action="store_true", help="no taxi graph: straight-line taxi fallback")
    d.add_argument("--no-atc", action="store_true")
    d.add_argument("--no-ap", action="store_true", help="aircraft without autopilot (hand-flies)")
    d.add_argument("--log-dir", default=None)
    d.add_argument("--realtime", type=float, default=0.0,
                   help="speed factor vs real time (1 = real time, 20 = 20x); 0 = max speed "
                        "(20 when the dashboard is on)")
    ui_args(d)
    d.set_defaults(fn=cmd_demo)

    def common(p):
        p.add_argument("--profile", default=None, help="profile JSON (default: auto detect/derive)")
        p.add_argument("--airports", default=None, help="dir with cached airport graphs (ICAO.json)")
        p.add_argument("--max-rate", type=float, default=1.0, help="max sim rate in straight AP cruise")
        p.add_argument("--atc", action="store_true", help="use the ATC menu (OCR + keys)")
        p.add_argument("--atc-key", default="scrolllock", help="key that opens the ATC menu")

    l = sub.add_parser("live", help="fly one flight in MSFS from the current position")
    common(l)
    l.add_argument("--plan", default=None, help="plan JSON (see examples/)")
    l.add_argument("--takeover", default="off", choices=["off", "yield", "pause"])
    l.add_argument("--stop-after", default=None, choices=["engine_start", "taxi_out", "takeoff", "climb", "cruise"],
                   help="test mode: hold safely / hand over after this stage")
    ui_args(l)
    l.set_defaults(fn=cmd_live)

    c = sub.add_parser("career", help="farm career contracts forever")
    common(c)
    c.add_argument("--max-flights", type=int, default=None)
    c.add_argument("--max-hours", type=float, default=None)
    c.add_argument("--stop-file", default="STOP")
    c.add_argument("--debug-dir", default=None, help="save OCR screenshots + decisions here")
    c.add_argument("--dry-run", action="store_true", help="do not send real keys/clicks")
    c.add_argument("--stop-after", default=None, choices=["engine_start", "taxi_out", "takeoff", "climb", "cruise"],
                   help="accepted for symmetry with live; ignored by career")
    c.add_argument("--server-sync", default="strict", choices=["strict", "warn", "off"])
    ui_args(c)
    c.set_defaults(fn=cmd_career)

    u = sub.add_parser("ui-demo", help="dashboard fed with a synthetic flight")
    ui_args(u)
    u.set_defaults(fn=cmd_ui_demo)

    p = sub.add_parser("profile", help="print the (derived) profile of the running aircraft")
    p.add_argument("--profile", default=None)
    p.add_argument("--offline", default=None, help="print a FakeSim preset (c172|turboprop|jet) instead")
    p.set_defaults(fn=cmd_profile)

    k = sub.add_parser("calibrate", help="ground control polarity check / ATC menu region")
    k.add_argument("--profile", default=None)
    k.add_argument("--on-ground-confirmed", action="store_true")
    k.add_argument("--atc-region", action="store_true")
    k.set_defaults(fn=cmd_calibrate)

    s = sub.add_parser("selftest", help="offline sanity checks")
    s.set_defaults(fn=cmd_selftest)

    raw = list(argv) if argv is not None else sys.argv[1:]
    if not any(x in sub.choices for x in raw) and not any(x in ("-h", "--help") for x in raw):
        pre = [x for x in raw if x in ("-v", "--verbose")]       # no subcommand: passenger mode
        raw = pre + ["auto"] + [x for x in raw if x not in pre]
    a = ap.parse_args(raw)
    logging.basicConfig(level=logging.INFO if a.verbose else logging.WARNING,
                        format="%(asctime)s %(name)s %(message)s")
    return int(a.fn(a))


if __name__ == "__main__":
    sys.exit(main())
