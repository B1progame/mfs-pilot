from mfs_pilot.cli import build_demo
from mfs_pilot.pilot import Pilot, RatePolicy
from mfs_pilot.types import Phase


def _state():
    st = build_demo("c172", seed=1)[0].read()
    st.on_ground, st.alt_agl_ft, st.bank_deg, st.p_rate, st.q_rate, st.r_rate = True, 4.0, 0.0, 0.0, 0.0, 0.0
    return st


def test_straight_taxi_may_run_up_to_4x_everything_else_on_the_ground_1x():
    p, st = RatePolicy(), _state()
    kw = dict(ap_engaged=False, hand_fly=True)
    assert p.safety_cap(st, Phase.TAXI_OUT, taxi_fast=True, **kw)[0] == 4.0
    assert p.safety_cap(st, Phase.TAXI_OUT, **kw)[0] == 1.0
    assert p.safety_cap(st, Phase.TAKEOFF, taxi_fast=True, **kw)[0] == 1.0


def test_descent_on_autopilot_may_run_4x():
    p, st = RatePolicy(max_rate=16.0, min_dwell_s=0.0), _state()
    st.on_ground, st.alt_agl_ft, st.vs_fpm = False, 4000.0, -1200.0
    assert p.target(st, Phase.DESCENT, ap_engaged=True, hand_fly=False) == 4.0
    assert p.target(st, Phase.DESCENT, ap_engaged=False, hand_fly=True) == 1.0
    assert p.safety_cap(st, Phase.DESCENT, ap_engaged=True, hand_fly=False, time_to_final_s=40.0)[0] == 1.0


def test_frozen_telemetry_stops_the_commands():
    sim, ac, plan, dg, ag = build_demo("c172", seed=1)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag)
    st = _state()
    st.gs_kt = 5.9
    frozen = [pilot._frozen(st, 1.0) for _ in range(20)]
    assert not any(frozen[:12]) and all(frozen[14:])
    st.lat += 0.0001
    assert not pilot._frozen(st, 1.0)
