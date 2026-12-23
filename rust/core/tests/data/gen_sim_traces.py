"""Records golden traces of the Python fake sim and MSFS adapter, for rust/core/tests/sim.rs.

Run from mfs-pilot: python -B rust/core/tests/data/gen_sim_traces.py . rust/core/tests/data/sim_traces.json
No simulator is contacted: the adapter runs against a scripted backend."""
import json, sys
from dataclasses import asdict

root = sys.argv[1]
sys.path.insert(0, root)
from mfs_pilot.types import Controls, Runway, Waypoint
from mfs_pilot.sim.fake import FakeSim

RW = Runway("TEST", "09", 47.0, 11.0, 90.0, 1400.0, 30.0, 500.0)


def fly(sim, script, steps, every, dt=0.1):
    """script: {step: [[method, args...], ...]}; records the state every `every` steps."""
    frames = []
    for i in range(steps):
        for call in script.get(i, []):
            name, *args = call
            if name == "apply":
                sim.apply(Controls(**args[0]))
            elif name == "waypoints":
                sim.set_waypoints([Waypoint(a, b) for a, b in args[0]])
            else:
                getattr(sim, name)(*args)
        sim.tick(dt)
        if i % every == 0 or i == steps - 1:
            frames.append(asdict(sim.read()))
    return {"steps": steps, "every": every, "dt": dt, "script": script, "frames": frames}


out = {"fake": {}}
F = out["fake"]

# engine start, taxi turn, takeoff with wind, turbulence and sensor noise
F["ground"] = fly(
    FakeSim.at_runway(RW, seed=3, wind_kt=8.0, wind_from_deg=140.0, turbulence_kt=2.0, noise=1.0, mag_var_deg=3.0),
    {0: [["event", "ENGINE_AUTO_START"], ["event", "TOGGLE_MASTER_BATTERY"], ["event", "BEACON_LIGHTS_SET", 1],
         ["event", "STROBES_ON"], ["set_var", "LIGHT TAXI", 1.0], ["event", "FLAPS_INCR"]],
     60: [["event", "PARKING_BRAKES"], ["apply", {"throttle": 0.35, "steering": 0.3, "brake_left": 0.1}]],
     150: [["apply", {"throttle": 0.0, "brake_left": 1.0, "brake_right": 1.0, "steering": 0.0}]],
     220: [["apply", {"throttle": 1.0, "brake_left": 0.0, "brake_right": 0.0, "rudder": 0.05}]],
     480: [["apply", {"elevator": 0.4}]],
     600: [["apply", {"elevator": 0.1, "aileron": 0.2}], ["set_sim_rate", 4.0]],
     640: [["event", "PAUSE_SET", 1]], 660: [["event", "PAUSE_TOGGLE"], ["set_sim_rate", 1.0]]},
    800, 10)

# autopilot: heading, altitude, vertical speed, GPS NAV, approach on the ILS
sim = FakeSim.airborne(47.0, 10.75, 3000.0, 80.0, 100.0, ground_elev_ft=500.0, seed=5, turbulence_kt=1.0)
sim.set_ils(RW)
F["autopilot"] = fly(sim, {
    0: [["event", "AP_MASTER"], ["event", "AP_HDG_HOLD_ON"], ["event", "AP_ALT_HOLD"],
        ["set_ap_targets", 110.0, 3300.0]],
    300: [["set_ap_targets", None, 2500.0], ["event", "AP_VS_VAR_SET_ENGLISH", -500], ["event", "AP_VS_HOLD"]],
    500: [["waypoints", [[47.0, 10.82], [47.0, 10.9]]], ["event", "AP_NAV1_HOLD"], ["event", "AP_ALT_HOLD_ON"]],
    900: [["event", "AP_APR_HOLD_ON"]],
}, 2400, 30)

# jet: autothrottle, gear, flaps
F["jet"] = fly(
    FakeSim.airborne(10.0, 20.0, 8000.0, 200.0, 220.0, aircraft="jet"),
    {0: [["event", "AP_MASTER"], ["event", "AP_AIRSPEED_ON"], ["set_ap_targets", None, None, None, 180.0],
         ["event", "AP_ALT_HOLD_ON"]],
     400: [["event", "GEAR_TOGGLE"], ["apply", {"flaps": 0.5}], ["set_ap_targets", None, None, None, 140.0]],
     600: [["event", "AP_OFF"], ["apply", {"gear": False, "throttle": 0.2, "trim": 0.1}]]},
    900, 25)

# stall (uses the random wing drop) and crash, turboprop
F["stall"] = fly(
    FakeSim.airborne(0.0, 0.0, 2500.0, 10.0, 130.0, aircraft="turboprop", seed=11),
    {0: [["apply", {"throttle": 0.0, "elevator": 1.0}]], 700: [["apply", {"elevator": -0.3}]]},
    1500, 20)

s = FakeSim()
s.event("AP_MASTER")
out["weather"] = FakeSim(wind_kt=7.0, wind_from_deg=250.0).read_weather_vars()
out["caps"] = {k: FakeSim(aircraft=k).capabilities() for k in ("c172", "c172_noap", "turboprop", "jet")}

# ---------------------------------------------------------------- MSFS adapter, scripted backend
import random
from mfs_pilot import profile as P
from mfs_pilot.sim import msfs


class Script:
    def __init__(self, invalid=()):
        self.log, self.sample, self.fresh, self.title, self.vars = [], None, True, "", {}
        self.invalid = set(invalid)

    def open(self): pass
    def close(self): pass
    def alive(self): return True
    def define(self, vars_): return [i not in self.invalid for i in range(len(vars_))]

    def latest(self, after_seq, timeout):
        if self.sample is None or (after_seq >= 0 and not self.fresh):
            return None
        return self.sample

    def send_event(self, name, value):
        self.log.append(["event", name, value])
        if name in ("SIM_RATE_INCR", "SIM_RATE_DECR"):
            i = msfs._KEYS.index("sim_rate")
            self.sample[1][i] *= 2.0 if name.endswith("INCR") else 0.5
        return True

    def set_var(self, name, unit, value):
        self.log.append(["var", name, unit, value])
        return True

    def read_string(self, name): return self.title if name == "TITLE" else ""
    def read_var(self, name, unit): return self.vars.get(name)


def sample(rnd, t):
    v = []
    for key, _, unit in msfs.VARS:
        if unit == "bool":
            x = float(rnd.random() < 0.5)
        elif key in ("flaps", "throttle", "mixture"):
            x = rnd.uniform(-0.2, 1.2)
        else:
            x = rnd.uniform(-200.0, 400.0)
        v.append(x)
    v[msfs._KEYS.index("abs_time")] = t
    v[msfs._KEYS.index("sim_rate")] = 1.0
    v[msfs._KEYS.index("crash_flag")] = v[msfs._KEYS.index("crash_seq")] = 0.0
    return v


def adapter(retractable, extra, invalid):
    rnd, now = random.Random(1), [100.0]
    b = Script(invalid)
    ac = P.generic()
    ac.retractable_gear, ac.extra = retractable, extra
    sim = msfs.MsfsSim(b, ac, clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
    b.sample = (1, sample(rnd, 10.0))
    sim.connect()
    ops, seq, t = [], 1, 10.0
    for n in range(80):
        now[0] += 0.25
        op = {"now": now[0]}
        fresh = n not in (20, 21)
        if fresh:
            seq += 1
            if not 30 <= n < 36:          # sim time frozen: pause detection
                t += 1.5 if n == 50 else 0.1
            b.sample = (seq, sample(rnd, t))
            if n == 10:
                b.sample[1][3] = None
                b.sample[1][4] = float("nan")
        b.fresh = fresh
        op.update(seq=b.sample[0], fresh=fresh,
                  values=[None if x is None or x != x else x for x in b.sample[1]])
        st = asdict(sim.read())
        st["raw"] = {k: None if x is None or x != x else x for k, x in st["raw"].items()}
        op["state"] = st
        b.log = []
        if n % 2 == 0:
            keep = n % 8 == 0            # unchanged values: only the periodic re-send
            vals = c if keep and n else {
                k: rnd.uniform(-1.5, 1.5) for k in
                ("elevator", "aileron", "rudder", "steering", "throttle", "brake_left", "brake_right",
                 "flaps", "trim", "mixture", "prop") if rnd.random() < 0.6}
            if not (keep and n):
                if rnd.random() < 0.5:
                    vals["gear"] = rnd.random() < 0.5
                if rnd.random() < 0.5:
                    vals["parking_brake"] = rnd.random() < 0.5
            c = vals
            op["controls"] = c
            op["sent"] = sim.apply(Controls(**c))
        if n % 7 == 3:
            targets = [rnd.uniform(-10, 370), rnd.uniform(0, 30000), rnd.uniform(-1500, 1500),
                       rnd.uniform(60, 250) if n % 2 else None]
            op["targets"] = targets
            sim.set_ap_targets(*targets)
        if n % 25 == 24:
            op["rate"] = [8.0, 1.0, 3.0][n // 25]
            sim.set_sim_rate(op["rate"])
        op["log"] = b.log
        ops.append(op)
    return {"retractable": retractable, "extra": extra, "invalid": sorted(invalid),
            "first": sample(random.Random(1), 10.0), "ops": ops}


def probe(title, **vars_):
    b = Script()
    b.title, b.vars = title, {k.replace("_", " "): v for k, v in vars_.items()}
    return msfs.MsfsSim(b).capabilities()


out["msfs"] = {
    "vars": [list(v) for v in msfs.VARS],
    "runs": [adapter(False, {}, []),
             adapter(True, {"pitch_sign": 1, "xtk_sign": -1, "gs_err_sign": -1, "trim_sign": -1,
                            "loc_fullscale_deg": 3.0}, [3, 40])],
    "caps": [probe("Plane A"),
             probe("Plane B", NUMBER_OF_ENGINES=2.0, AUTOPILOT_AVAILABLE=0.0,
                   AUTOPILOT_THROTTLE_ARM=1.0, IS_GEAR_RETRACTABLE=1.0)],
}

with open(sys.argv[2], "w") as f:
    json.dump(out, f, separators=(",", ":"))
