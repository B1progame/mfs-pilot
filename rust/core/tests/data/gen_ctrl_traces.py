"""Records golden traces of the Python controllers flying the fake sim, for rust/core/tests/ctrl.rs.

Run from mfs-pilot: python -B rust/core/tests/data/gen_ctrl_traces.py . rust/core/tests/data/ctrl_traces.json"""
import json, sys
from dataclasses import asdict

root = sys.argv[1]
sys.path.insert(0, root)
from mfs_pilot import geo
from mfs_pilot.types import Runway, Waypoint
from mfs_pilot.sim.fake import FakeSim
from mfs_pilot.ctrl.taxi import TaxiController
from mfs_pilot.ctrl.takeoff import Takeoff
from mfs_pilot.ctrl.enroute import Enroute
from mfs_pilot.ctrl.approach import Approach, GoAround, plan_arrival
from mfs_pilot.ctrl.landing import Landing

RW = Runway("TEST", "09", 47.0, 11.0, 90.0, 1400.0, 30.0, 500.0)
EVERY = 10
UNUSED = {"heading_mag", "rpm", "fuel_gal", "paused", "ap_nav", "ap_apr", "ap_alt_target_ft", "ap_hdg_target",
          "gps_wp_bearing", "gps_wp_dist_m", "gps_xtk_m", "nav_dme_m", "surface_is_runway", "com1_mhz", "transponder"}


class Rec:
    def __init__(self, sim, ignore_events=False):
        self.sim, self.calls, self.ignore = sim, [], ignore_events
        self.step = 0

    def event(self, name, value=None):
        self.calls.append([self.step, name])
        if not self.ignore:
            self.sim.event(name, value)

    def set_ap_targets(self, heading=None, altitude_ft=None, vs_fpm=None, speed_kt=None):
        self.calls.append([self.step, "targets", heading, altitude_ft, vs_fpm])
        if not self.ignore:
            self.sim.set_ap_targets(heading=heading, altitude_ft=altitude_ft, vs_fpm=vs_fpm)

    def capabilities(self):
        return self.sim.capabilities()


def run(sim, rec, step, done, dt, limit, status, before=None):
    frames, prev = [], {}
    for i in range(limit):
        rec.step = i
        if before:
            before(i)
        st = sim.read()
        for k, v in vars(st).items():          # round first, so both languages see the same input
            if isinstance(v, float):
                setattr(st, k, round(v, 8 if k in ("lat", "lon") else 4))
        st.raw = {k: v for k, v in st.raw.items() if k == "trim"}
        d = {k: v for k, v in asdict(st).items() if k not in UNUSED}
        frame = {"s": {k: v for k, v in d.items() if prev.get(k, object()) != v}}
        prev = d
        c = step(st, dt)
        end = done() or i == limit - 1
        if i % EVERY == 0 or end:
            frame["c"] = {k: v for k, v in asdict(c).items() if v is not None}
            frame["st"] = dict(status())
        frames.append(frame)
        sim.apply(c)
        sim.tick(dt)
        if done():
            break
    return frames


out = {}


def save(name, sim, rec, dt, frames, **extra):
    out[name] = dict(aircraft=asdict(sim.ac), runway=asdict(RW), dt=dt, frames=frames, calls=rec.calls, **extra)
    print(name, len(frames), json.dumps(frames[-1].get("st"))[:300])


# takeoff
sim = FakeSim.at_runway(RW, engine_running=True, wind_kt=6, wind_from_deg=130, seed=1)
rec = Rec(sim)
t = Takeoff(sim.ac, RW, sim=rec)
save("takeoff", sim, rec, 0.1, run(sim, rec, t.step, lambda: t.done, 0.1, 900, lambda: t.status))

# taxi: two corners, a hold-short, a controlled stop
sim = FakeSim.at_runway(RW, engine_running=True)
rec = Rec(sim)
a = (47.0, 11.0)
b = geo.offset(*a, 90.0, 60.0)
c = geo.offset(*b, 180.0, 50.0)
d = geo.offset(*c, 90.0, 40.0)
route = [list(p) for p in (a, b, c, d)]
tx = TaxiController(sim.ac)
tx.set_route(route, hold_short=[2])
actions = {100: "stop", 160: "resume", 900: "release"}


def act(i):
    k = actions.get(i)
    if k:
        getattr(tx, {"stop": "stop_hold", "resume": "resume", "release": "release_hold"}[k])()


save("taxi", sim, rec, 0.1, run(sim, rec, tx.update, lambda: tx.done, 0.1, 1600, lambda: asdict(tx.status()), act),
     route=route, hold_short=[2], actions=actions)


# enroute
def wps(alt0, far=1.0):
    p = (47.0, 11.0)
    q = geo.offset(*p, 90.0, 5000.0 * far)
    r = geo.offset(*q, 140.0, 6000.0 * far)
    return [Waypoint(*q), Waypoint(*r, alt0)]


for name, mode, ignore, alt, cruise, far, limit, dt in (
        ("enroute_hand", "hand", False, 2500.0, 3300.0, 1.6, 1400, 0.4),
        ("enroute_ap", "auto", False, 2500.0, 3300.0, 1.6, 1400, 0.4),
        ("enroute_ap_fail", "auto", True, 3000.0, 3000.0, 1.6, 300, 0.4)):
    sim = FakeSim.airborne(47.0, 11.0, alt, 90.0, 100.0, wind_kt=10, wind_from_deg=20, seed=2)
    rec = Rec(sim, ignore)
    w = wps(2500.0, far)
    e = Enroute(sim.ac, w, cruise, sim=rec, mode=mode)
    save(name, sim, rec, dt, run(sim, rec, e.step, lambda: e.done, dt, limit, lambda: e.status),
         waypoints=[asdict(x) for x in w], cruise=cruise, mode=mode)


# approach -> landing
def arrive(nm, **kw):
    lat, lon = geo.offset(47.0, 11.0, 270.0, nm * 1852.0)
    lat, lon = geo.offset(lat, lon, 0.0, 400.0)
    sim = FakeSim.airborne(lat, lon, 2300.0, 90.0, 90.0, ground_elev_ft=500.0, **kw)
    sim.add_runway(RW)
    sim.ils_runway = RW
    return sim


sim = arrive(5.0, wind_kt=7, wind_from_deg=50, seed=3)
rec = Rec(sim)
ap = Approach(sim.ac, RW, sim=rec)
save("approach", sim, rec, 0.1, run(sim, rec, ap.step, lambda: ap.done, 0.1, 3000, lambda: ap.status))
ld = Landing(sim.ac, RW, sim=rec)
rec.calls = []
save("landing", sim, rec, 0.1, run(sim, rec, ld.step, lambda: ld.done, 0.1, 2500, lambda: ld.status))

sim = arrive(2.0, seed=4)
rec = Rec(sim)
ga = GoAround(sim.ac, RW, sim=rec, target_agl_ft=2200.0)
save("goaround", sim, rec, 0.1, run(sim, rec, ga.step, lambda: ga.done, 0.1, 900, lambda: ga.status))

sim = arrive(1.0, seed=5)
sim.hgt -= 250.0
sim.engine_running = False
rec = Rec(sim)
ld = Landing(sim.ac, RW, sim=rec, deadstick=True)
save("deadstick", sim, rec, 0.1, run(sim, rec, ld.step, lambda: ld.done, 0.1, 1500, lambda: ld.status))

w = plan_arrival(sim.ac, RW, 47.05, 11.05)
out["plan_arrival"] = [asdict(x) for x in w]
with open(sys.argv[2], "w", encoding="utf-8", newline="\n") as f:
    json.dump(out, f, separators=(",", ":"))
