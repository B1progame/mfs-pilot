"""The KGJT->KLAR flight: iced pitot (airspeed stuck at 95 kt), throttle idle, stall, wild hand flying
at 4x; sim rate stuck at 1x; taxiing without clearance."""
from mfs_pilot import geo
from mfs_pilot.airdata import AirspeedCheck
from mfs_pilot.ctrl.enroute import Enroute
from mfs_pilot.pilot import RatePolicy
from mfs_pilot.sim.fake import FakeSim
from mfs_pilot.types import Phase, State, Waypoint
from mfs_pilot.ui.mission import MissionWatcher, taxi_hold

STUCK = 134.99284                             # above the speed target, as in the flight: throttle idle


def _level(check, mode="auto", seconds=300.0, upset=False):
    sim = FakeSim.airborne(41.0, -105.0, 11000.0, 0.0, 120.0, ground_elev_ft=5000.0, aircraft="c172",
                           wind_kt=8, wind_from_deg=270, seed=3)
    lat, lon = geo.offset(41.0, -105.0, 0.0, 30 * 1852.0)
    ctl = Enroute(sim.ac, [Waypoint(lat, lon, 11000.0)], 11000.0, sim=sim, mode=mode, dest_elev_ft=5000.0)
    if upset:
        sim.theta, sim.phi = -0.35, 0.8
    out, t = [], 0.0
    while t < seconds and not ctl.done:
        sim.tick(0.1)
        st = sim.read()
        real = st.ias_kt
        if t > 5.0 and not upset:
            st.ias_kt = STUCK                       # the pitot tube ices up
        if check is not None:
            check.update(st)
        sim.apply(ctl.step(st, 0.1))
        out.append((t, real, st))
        t += 0.1
    return out


def test_frozen_airspeed_stalls_without_the_check_and_not_with_it():
    assert min(r for _, r, _ in _level(None)) < 60.0        # the real flight
    check = AirspeedCheck()
    run = _level(check)
    assert check.bad
    assert min(r for _, r, _ in run) > 60.0
    assert max(abs(s.bank_deg) for _, _, s in run) < 35.0
    assert min(s.pitch_deg for _, _, s in run) > -12.0


def test_hand_flying_recovers_from_an_upset():
    run = _level(None, mode="hand", seconds=60.0, upset=True)
    tail = [s for t, _, s in run if t > 30.0]
    assert max(abs(s.bank_deg) for s in tail) < 25.0
    assert all(-8.0 < s.pitch_deg < 14.0 for s in tail)


def test_a_live_airspeed_is_left_alone():
    check = AirspeedCheck()
    for i in range(600):
        st = State(t=i * 0.5, on_ground=False, ias_kt=100.0 + 0.01 * (i % 7), gs_kt=100.0 + i * 0.1,
                   alt_msl_ft=8000.0)
        assert not check.update(st)


LIVE = dict(max_rate=16.0, cruise_min_rate=4.0, tod_margin_s=30.0, tod_lead_s=10.0, min_dwell_s=0.0)


def _air(**kw):
    base = dict(t=100.0, on_ground=False, alt_agl_ft=600.0, alt_msl_ft=6000.0, ias_kt=95.0, gs_kt=100.0)
    base.update(kw)
    return State(**base)


def test_at_least_4x_from_500_ft_until_shortly_before_the_final_fix():
    p = RatePolicy(**LIVE)
    bumpy = _air(bank_deg=28.0, p_rate=35.0, vs_fpm=-1400.0, r_rate=5.0)
    for phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT):
        cap, _ = p.safety_cap(bumpy, phase, ap_engaged=True, hand_fly=False, turn_pending=True,
                              time_to_tod_s=-50.0, time_to_final_s=200.0)
        assert cap >= 4.0, phase
        assert p.target(bumpy, phase, ap_engaged=True, hand_fly=False, turn_pending=True,
                        time_to_tod_s=-50.0) >= 4.0, phase


def test_real_dangers_are_1x_with_their_reason():
    p = RatePolicy(**LIVE)
    for st, ap, why in ((_air(), False, "hand-flown"), (_air(bank_deg=40.0), True, "unusual attitude"),
                        (_air(pitch_deg=-20.0), True, "unusual attitude"),
                        (_air(alt_agl_ft=400.0), True, "terrain close")):
        assert p.safety_cap(st, Phase.DESCENT, ap_engaged=ap, hand_fly=not ap) == (1.0, why)
    assert p.safety_cap(_air(), Phase.CRUISE, ap_engaged=True, hand_fly=False, engine_out=True)[0] == 1.0


def test_mission_panel_holds_the_taxi():
    assert taxi_hold("Mission Steps X Taxi Press to welcomepassengers via intercom Waitforclearance Stop before")
    assert taxi_hold("MissionSteps Taxi Press toannouncetaxiviaradio Hold ALT N to skip to takeoff | ")
    assert not taxi_hold("Mission Steps Taxi Press to welcome passengers via intercom Stop before holdshort | ")
    assert not taxi_hold("Mission Steps Takeoff Press to announce takeoff via radio | ")
    screen = ["Taxi Waitforclearance | "]
    w = MissionWatcher(read=lambda: screen[0], enter=lambda: None, note=lambda _t: None)
    w.check(0.0)
    screen[0] = None                    # game covered: keep what we knew
    w.check(1.0)
    assert w.taxi_hold
    screen[0] = "Takeoff | "
    w.check(2.0)
    assert not w.taxi_hold


def test_pilot_logs_the_real_reason_and_stands_still_without_clearance():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import Pilot
    sim, ac, plan, dg, ag = build_demo("c172", seed=1)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, rate_policy=RatePolicy(**LIVE))
    events = []
    pilot._event = lambda name, **kw: events.append((name, kw))
    pilot.phase, pilot.state = Phase.DESCENT, _air()
    sim.set_sim_rate(4.0)
    pilot._manage_rate(_air(sim_rate=4.0))              # no autopilot engaged
    assert sim.sim_rate == 1.0 and events[-1][1]["why"] == "hand-flown"

    pilot.prompts = type("P", (), {"taxi_hold": True, "pending": False, "alarmed": False})()
    assert pilot._wait_clearance(1.0)
    assert not pilot._wait_clearance(100.0)             # never for ever
    assert events[-1][0] == "taxi_clearance_timeout"
    pilot.prompts.taxi_hold = False
    assert not pilot._wait_clearance(1.0)
