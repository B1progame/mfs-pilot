"""MsfsSim / profile tests: no simulator needed (fake low-level client injected)."""
import json
from pathlib import Path

import pytest

from mfs_pilot import profile as prof
from mfs_pilot.sim import msfs
from mfs_pilot.sim.msfs import MsfsSim, SimDisconnected, VARS
from mfs_pilot.types import Aircraft, Controls

PROFILES = Path(__file__).resolve().parent.parent / "profiles"
KEYS = [v[0] for v in VARS]


class FakeBackend:
    def __init__(self, title="Cessna 172 Skyhawk G1000 NXi", fail_opens=0):
        self.events = []        # (name, value)
        self.vars = []          # (name, unit, value)
        self.inputs = []
        self.static = {}
        self.title = title
        self.fail_opens = fail_opens
        self.opens = 0
        self.is_alive = True
        self.seq = 0
        self.values = {k: 0.0 for k in KEYS}
        self.values.update(abs_time=100.0, sim_rate=1.0, on_ground=1.0, gear=1.0)
        self.advance = True

    def open(self):
        self.opens += 1
        if self.opens <= self.fail_opens:
            raise ConnectionError("no sim")

    def close(self): pass
    def alive(self): return self.is_alive
    def define(self, vars_): return [True] * len(vars_)

    def latest(self, after_seq, timeout):
        if self.advance:
            self.seq += 1
            self.values["abs_time"] += 0.05
        if self.seq > after_seq:
            return self.seq, [self.values[k] for k in KEYS]
        return None

    def send_event(self, name, value):
        self.events.append((name, value)); return True

    def set_var(self, name, unit, value):
        self.vars.append((name, unit, value)); return True

    def read_string(self, name): return self.title if name == "TITLE" else ""
    def read_var(self, name, unit): return self.static.get(name)
    def set_input_event(self, name, value): self.inputs.append((name, value)); return True
    def list_input_events(self): return ["B"]


class Clock:
    def __init__(self): self.t = 0.0
    def __call__(self): return self.t
    def sleep(self, d): self.t += d


def make(profile=None, **kw):
    clk = Clock()
    be = kw.pop("backend", None) or FakeBackend()
    sim = MsfsSim(be, profile or prof.load(PROFILES / "cessna_172.json"),
                  clock=clk, sleep=clk.sleep, **kw)
    sim.connect()
    return sim, be, clk


def last(be, name):
    return [v for n, v in be.events if n == name][-1]


# ---------------------------------------------------------------- signs & scaling
def test_elevator_back_is_negative_axis():
    sim, be, _ = make()
    sim.apply(Controls(elevator=1.0))
    assert last(be, "AXIS_ELEVATOR_SET") == (-16383) & 0xFFFFFFFF
    sim.apply(Controls(elevator=-0.5))
    assert last(be, "AXIS_ELEVATOR_SET") == (round(0.5 * 16383)) & 0xFFFFFFFF


def test_profile_sign_flip():
    ac = prof.load(PROFILES / "cessna_172.json")
    ac.elevator_sign = -1
    ac.aileron_sign = -1
    sim, be, _ = make(ac)
    sim.apply(Controls(elevator=1.0, aileron=1.0))
    assert last(be, "AXIS_ELEVATOR_SET") == 16383
    assert last(be, "AXIS_AILERONS_SET") == 16383


def test_aileron_rudder_steering_right_positive():
    sim, be, _ = make()
    sim.apply(Controls(aileron=1.0, rudder=0.5, steering=-1.0))
    assert last(be, "AXIS_AILERONS_SET") == (-16383) & 0xFFFFFFFF
    # MSFS 2024 turns LEFT on positive rudder/steering values (measured live), so the adapter mirrors
    assert last(be, "AXIS_RUDDER_SET") == (-round(0.5 * 16383)) & 0xFFFFFFFF
    assert last(be, "STEERING_SET") == 16383


def test_throttle_flaps_mixture_ranges_and_clamp():
    sim, be, _ = make()
    sim.apply(Controls(throttle=1.5, flaps=0.5, mixture=1.0, prop=0.0))
    assert last(be, "THROTTLE_SET") == 16383
    assert last(be, "FLAPS_SET") == round(0.5 * 16383)
    assert last(be, "MIXTURE_SET") == 16383
    assert last(be, "PROP_PITCH_SET") == 0


def test_brakes_full_axis_range():
    sim, be, _ = make()
    sim.apply(Controls(brake_left=0.0, brake_right=1.0))
    assert last(be, "AXIS_LEFT_BRAKE_SET") == (-16383) & 0xFFFFFFFF
    assert last(be, "AXIS_RIGHT_BRAKE_SET") == 16383


def test_gear_ignored_for_fixed_gear():
    sim, be, _ = make()
    sim.apply(Controls(gear=False))
    assert not any(n == "GEAR_SET" for n, _ in be.events)
    ac = prof.load(PROFILES / "a320.json")
    sim2, be2, _ = make(ac)
    sim2.apply(Controls(gear=False))
    assert last(be2, "GEAR_SET") == 0


# ---------------------------------------------------------------- changed-only
def test_changed_only_and_resend():
    sim, be, clk = make(resend_interval=1.0)
    assert sim.apply(Controls(elevator=0.2, throttle=0.5)) == 2
    assert sim.apply(Controls(elevator=0.2, throttle=0.5)) == 0
    assert sim.apply(Controls(elevator=0.3)) == 1
    assert sim.apply(Controls()) == 0
    clk.t += 1.5
    assert sim.apply(Controls(elevator=0.3)) == 1      # periodic re-send of axes
    n = len(be.events)
    sim.apply(Controls(flaps=0.5)); sim.apply(Controls(flaps=0.5))
    clk.t += 5
    sim.apply(Controls(flaps=0.5))
    assert len(be.events) == n + 1                       # flaps never re-sent


def test_parking_brake_toggle_with_readback():
    sim, be, clk = make()
    be.values["parking"] = 0.0
    sim.read()
    sim.apply(Controls(parking_brake=True))
    assert [n for n, _ in be.events].count("PARKING_BRAKES") == 1
    sim.apply(Controls(parking_brake=True))              # debounce
    assert [n for n, _ in be.events].count("PARKING_BRAKES") == 1
    be.values["parking"] = 1.0
    clk.t += 2
    sim.read()
    sim.apply(Controls(parking_brake=True))              # already set -> nothing
    assert [n for n, _ in be.events].count("PARKING_BRAKES") == 1


# ---------------------------------------------------------------- state conversion
def test_read_state_conversions():
    sim, be, _ = make()
    be.values.update(pitch=-5.0, bank=10.0, flaps=0.5, throttle=0.75, combustion=1.0,
                     hdg_true=370.0, magvar=-10.0, ap_hdg_tgt=100.0, cdi=63.5, loc_valid=1.0,
                     crash_flag=0.0, sim_rate=2.0, lat=47.0, ias=90.0)
    st = sim.read()
    assert st.pitch_deg == pytest.approx(5.0)       # sim + = nose down -> ours nose up
    assert st.bank_deg == pytest.approx(-10.0)      # sim + = left -> ours + = right
    assert st.flaps == 0.5 and st.throttle == 0.75
    assert st.engine_running and st.gear_down       # fixed gear always down
    assert st.heading_true == pytest.approx(10.0)
    assert st.ap_hdg_target == pytest.approx(90.0)  # bug magnetic 100 + magvar -10
    assert st.nav_loc_err_deg == pytest.approx(-1.25, abs=0.01)
    assert st.sim_rate == 2.0 and st.lat == 47.0 and st.ias_kt == 90.0
    assert not st.crashed and not st.paused


def test_crash_and_missing_vars():
    sim, be, _ = make()
    be.values["crash_flag"] = 3.0
    assert sim.read().crashed
    sim._valid[KEYS.index("ias")] = False
    be.values["ias"] = 99.0
    assert sim.read().ias_kt == 0.0                  # unavailable var degrades to 0


def test_rates_from_attitude_derivative():
    sim, be, _ = make()
    sim.read()
    for _ in range(10):
        be.values["bank"] -= 0.5                     # sim bank - = right; 0.5 deg per 0.05 s
        st = sim.read()
    assert st.p_rate > 5.0                           # rolling right ~ +10 deg/s


def test_pause_detection():
    sim, be, clk = make()
    sim.read()
    be.values["abs_time"] = be.values["abs_time"]
    be.advance = False
    be.seq += 1                                      # new sample but frozen sim time
    sim.read()
    clk.t += 1.0
    be.seq += 1
    st = sim.read()
    assert st.paused


def test_disconnect_raises():
    sim, be, _ = make()
    be.is_alive = False
    with pytest.raises(SimDisconnected):
        sim.read()


def test_connect_retries_with_backoff():
    clk = Clock()
    be = FakeBackend(fail_opens=3)
    sim = MsfsSim(be, clock=clk, sleep=clk.sleep)
    sim.connect()
    assert be.opens == 4 and clk.t >= 0.5 + 0.8 + 1.28 - 1e-6


def test_connect_timeout():
    clk = Clock()
    sim = MsfsSim(FakeBackend(fail_opens=10**6), clock=clk, sleep=clk.sleep, connect_timeout=10)
    with pytest.raises(SimDisconnected):
        sim.connect()


# ---------------------------------------------------------------- events, AP, rate, tick
def test_event_value_wrapping_and_set_var():
    sim, be, _ = make()
    sim.event("AP_VS_VAR_SET_ENGLISH", -700)
    assert be.events[-1] == ("AP_VS_VAR_SET_ENGLISH", (-700) & 0xFFFFFFFF)
    sim.event("AP_MASTER")
    assert be.events[-1] == ("AP_MASTER", 0)
    sim.set_var("AUTOPILOT ALTITUDE LOCK VAR:1", 5000, "feet")
    assert be.vars[-1] == ("AUTOPILOT ALTITUDE LOCK VAR:1", "feet", 5000.0)


def test_set_ap_targets():
    sim, be, _ = make()
    be.values["magvar"] = 5.0
    sim.read()
    sim.set_ap_targets(heading=100, altitude_ft=4500.4, vs_fpm=-500, speed_kt=95)
    ev = dict(be.events)
    assert ev["HEADING_BUG_SET"] == 95                          # true 100 - var 5
    assert ev["AP_ALT_VAR_SET_ENGLISH"] == 4500
    assert ev["AP_VS_VAR_SET_ENGLISH"] == (-500) & 0xFFFFFFFF
    assert ev["AP_SPD_VAR_SET"] == 95
    names = [v[0] for v in be.vars]
    assert "AUTOPILOT ALTITUDE LOCK VAR:1" in names and "AUTOPILOT VERTICAL HOLD VAR:1" in names


def test_set_sim_rate_steps_until_readback():
    sim, be, _ = make()

    orig = be.send_event

    def send(name, value):
        orig(name, value)
        r = be.values["sim_rate"]
        ladder = list(msfs.SIM_RATES)
        i = ladder.index(r)
        if name == "SIM_RATE_INCR":
            be.values["sim_rate"] = ladder[min(i + 1, len(ladder) - 1)]
        elif name == "SIM_RATE_DECR":
            be.values["sim_rate"] = ladder[max(i - 1, 0)]
        return True
    be.send_event = send
    sim.set_sim_rate(4)
    assert be.values["sim_rate"] == 4.0
    assert [n for n, _ in be.events].count("SIM_RATE_INCR") == 2
    sim.set_sim_rate(1)
    assert be.values["sim_rate"] == 1.0


def test_tick_fixed_cadence():
    sim, _, clk = make()
    clk.t += 0.02
    sim.tick(0.1)
    t0 = clk.t
    for _ in range(5):
        clk.t += 0.02                  # pretend 20 ms of work
        sim.tick(0.1)
    assert clk.t - t0 == pytest.approx(0.5, abs=1e-6)


def test_input_event_and_aircraft_title():
    sim, be, _ = make()
    assert sim.input_event("X", 1) and be.inputs == [("X", 1.0)]
    assert sim.list_input_events() == ["B"]
    assert "172" in sim.detect_aircraft_title()


def test_capabilities():
    sim, be, _ = make()
    be.static.update({"NUMBER OF ENGINES": 1.0, "AUTOPILOT AVAILABLE": 1.0, "IS GEAR RETRACTABLE": 0.0})
    caps = sim.capabilities()
    assert caps["ap_available"] and caps["gps_nav"] and not caps["multi_engine"]
    assert not caps["retractable_gear"] and not caps["autothrottle"]
    be.static["AUTOPILOT AVAILABLE"] = 0.0
    be.title = "Old Bird"
    caps = sim.capabilities()
    assert not caps["ap_available"] and not caps["gps_nav"]


# ---------------------------------------------------------------- profiles
def test_all_shipped_profiles_load():
    files = sorted(PROFILES.glob("*.json"))
    assert len(files) >= 5
    for f in files:
        prof.load(f)


def test_cessna_values():
    ac = prof.load(PROFILES / "cessna_172.json")
    assert (ac.vr, ac.v_climb, ac.v_cruise, ac.v_app, ac.v_ref) == (55, 74, 110, 65, 62)
    assert ac.start_sequence and ac.shutdown_sequence
    assert any(s.get("event") == "ENGINE_AUTO_START" for s in ac.start_sequence)


@pytest.mark.parametrize("title,expect", [
    ("Cessna 172 Skyhawk G1000 NXi Asobo", "Cessna 172"),
    ("CESSNA 172S SKYHAWK", "Cessna 172"),
    ("Airbus A320neo FBW", "Airbus A320"),
    ("Some Random Plane", "generic"),
    ("", "generic"),
])
def test_load_for_title(title, expect):
    assert prof.load_for_title(title, PROFILES).name.startswith(expect)


def test_longest_match_wins(tmp_path):
    prof.save(Aircraft(name="short", title_match=["Cessna"]), tmp_path / "a.json")
    prof.save(Aircraft(name="long", title_match=["Cessna 172 G1000"]), tmp_path / "b.json")
    assert prof.load_for_title("Cessna 172 G1000 NXi", tmp_path).name == "long"
    assert prof.load_for_title("Cessna 208", tmp_path).name == "short"


def test_validate_and_roundtrip(tmp_path):
    ac = prof.load(PROFILES / "cessna_172.json")
    p = prof.save(ac, tmp_path / "x.json")
    assert prof.load(p) == ac
    bad = json.loads(p.read_text())
    bad["elevator_sign"] = 2
    with pytest.raises(prof.ProfileError):
        prof.from_dict(bad)
    bad["elevator_sign"] = 1
    bad["typo_key"] = 1
    with pytest.raises(prof.ProfileError):
        prof.from_dict(bad)
    bad.pop("typo_key")
    bad["v_ref"] = 40
    with pytest.raises(prof.ProfileError):
        prof.from_dict(bad)


# ---------------------------------------------------------------- derived profiles
def test_derive_profile_from_sim_and_cache(tmp_path):
    sim, be, _ = make()
    be.title = "Pilatus PC-12 Special"
    be.static.update({"ENGINE TYPE": 5.0, "DESIGN SPEED VS0": 64.0, "DESIGN SPEED VS1": 80.0,
                      "DESIGN SPEED VC": 240.0, "NUMBER OF ENGINES": 1.0,
                      "IS GEAR RETRACTABLE": 1.0, "FLAPS NUM HANDLE POSITIONS": 4.0})
    ac = prof.derive_profile(sim, tmp_path)
    assert ac.retractable_gear and ac.extra["kind"] == "turboprop"
    assert ac.v_stall_clean == 80 and ac.v_ref == pytest.approx(1.3 * 64, abs=0.1)
    assert ac.v_cruise == 240
    cached = list((tmp_path / "auto").glob("*.json"))
    assert len(cached) == 1 and "pilatus" in cached[0].name
    be.static.clear()                                   # now the cache must be used
    assert prof.derive_profile(sim, tmp_path) == ac


def test_derive_hand_written_wins():
    sim, be, _ = make()
    ac = prof.derive_profile(sim, PROFILES)
    assert ac.name.startswith("Cessna 172")


def test_build_derived_fallbacks_are_valid():
    for kind in ("piston", "turboprop", "jet", "weird"):
        ac = prof.build_derived("X", kind)              # all unknown -> pure fallbacks
        prof.validate(ac)
        assert ac.v_stall_clean < ac.v_ref <= ac.v_app and ac.vr < ac.v_climb
    ac = prof.build_derived("Y", "piston", vs0=500, vs1=30, vto=9999)   # garbage in
    prof.validate(ac)


def test_connect_fails_fast_on_dll_error_with_reason():
    from mfs_pilot.sim.msfs import SimConnectError

    class Bad(FakeBackend):
        def open(self):
            raise SimConnectError("dll", "WinError 193")
    sim = MsfsSim(Bad(), sleep=lambda s: None)
    with pytest.raises(SimDisconnected) as ei:
        sim.connect()
    assert ei.value.code == "dll" and "193" in str(ei.value)


def test_connect_timeout_argument_and_reason():
    from mfs_pilot.sim.msfs import SimConnectError
    t = [0.0]

    class Silent(FakeBackend):
        def open(self):
            raise SimConnectError("no_open_reply", "MSFS silent")
    sim = MsfsSim(Silent(), clock=lambda: t[0], sleep=lambda s: t.__setitem__(0, t[0] + s), connect_timeout=999)
    with pytest.raises(SimDisconnected) as ei:
        sim.connect(timeout=5)
    assert ei.value.code == "no_open_reply" and "attempt" in str(ei.value) and t[0] < 30


def test_dll_candidates_prefer_env_then_bundled(tmp_path, monkeypatch):
    f = tmp_path / "SimConnect.dll"
    f.write_bytes(b"x")
    monkeypatch.setenv("MSFS2024_SIMCONNECT_DLL", str(f))
    c = msfs.simconnect_dll_candidates()
    assert c[0] == str(f) and c[-1] is None
