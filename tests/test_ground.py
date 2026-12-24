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


def test_taxi_steering_does_not_swing_up_when_the_game_answers_late():
    import collections
    import math

    from mfs_pilot.ctrl.taxi import TaxiController
    from mfs_pilot.geo import offset

    sim, ac, *_ = build_demo("c172", seed=1)
    st = sim.read()
    taxi = TaxiController(ac)
    taxi.set_route([(47.0, 11.0)] + [offset(47.0, 11.0, 0.0, d) for d in (50, 150, 300, 500)])
    lat, lon, hdg, rate, worst = 47.0, 11.0, 15.0, 0.0, 0.0
    queue = collections.deque([0.0] * 25)                    # 0.5 s until the nose wheel reacts
    for n in range(200):
        st.lat, st.lon, st.heading_true, st.gs_kt, st.on_ground = lat, lon, hdg % 360, 5.5, True
        steer = taxi.update(st, 0.28).steering or 0.0
        for _ in range(14):
            queue.append(steer)
            rate += (35.0 * queue.popleft() - rate) * 0.02 / 0.4
            hdg += rate * 0.02
            lat, lon = offset(lat, lon, hdg % 360, 5.5 * 0.514444 * 0.02)
        if n > 40:
            worst = max(worst, abs((hdg + 180) % 360 - 180))
    assert worst < 12.0, math.floor(worst)


def test_taxi_goes_to_the_hold_point_at_the_runway_end_not_to_an_intersection():
    from mfs_pilot.nav.taxi_graph import TaxiGraph
    from mfs_pilot.geo import offset

    g = TaxiGraph("19AZ")
    at = lambda north, west: offset(*offset(34.6, -111.86, 0.0, north), 270.0, west)
    for i, (n, w, ptype) in enumerate([(600, 37, 1), (290, 31, 5), (30, 35, 1), (26, 9, 5)]):
        g.add_node(*at(n, w), node_id=i, ptype=ptype)
    for a, b in [(0, 1), (1, 2), (2, 3)]:
        g.add_edge(a, b, "B")
    g.add_runway("35", 34.6, -111.86, 0.0, 990.0, 19.0)
    g.finalize()
    assert g.route_to_runway(0, "35")[-1] == 3


def test_short_before_the_top_of_descent_the_cruise_may_still_run_fast():
    p, st = RatePolicy(max_rate=16.0, tod_margin_s=30.0, tod_lead_s=10.0, min_dwell_s=0.0), _state()
    st.on_ground, st.alt_agl_ft = False, 6000.0
    kw = dict(ap_engaged=True, hand_fly=False)
    assert p.safety_cap(st, Phase.CRUISE, time_to_tod_s=138.0, **kw)[0] == 8.0
    assert p.safety_cap(st, Phase.CRUISE, time_to_tod_s=200.0, **kw)[0] == 16.0
    assert p.safety_cap(st, Phase.CRUISE, time_to_final_s=138.0, **kw)[0] == 4.0


def test_at_least_4x_on_the_autopilot_until_the_approach():
    p, st = RatePolicy(max_rate=16.0, cruise_min_rate=4.0, tod_margin_s=30.0, tod_lead_s=10.0, min_dwell_s=0.0), _state()
    st.on_ground, st.alt_agl_ft, st.bank_deg = False, 2000.0, 20.0        # low and turning
    kw = dict(ap_engaged=True, hand_fly=False)
    for phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT):
        assert p.target(st, phase, **kw) == 4.0
        assert p.safety_cap(st, phase, time_to_tod_s=5.0, **kw)[0] >= 4.0
    assert p.safety_cap(st, Phase.DESCENT, time_to_final_s=20.0, **kw)[0] == 1.0
    assert p.safety_cap(st, Phase.DESCENT, engine_out=True, **kw)[0] == 1.0


def test_unlocked_ignores_the_advisory_limit_in_cruise_only():
    from mfs_pilot.web.bus import StatusBus

    bus = StatusBus(sample_interval_s=0.0)
    bus.push_command("rate_mode", "unlocked")
    sim, ac, plan, dg, ag = build_demo("c172", seed=1)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag)
    st = _state()
    pilot.rate.mode, pilot.rate.user_rate = "unlocked", 8.0
    st.on_ground, st.alt_agl_ft, st.sim_rate = False, 2000.0, 1.0
    pilot.phase = Phase.CRUISE
    sim.set_sim_rate(1.0)
    pilot._rate_set_t = -99.0
    pilot._manage_rate(st)
    assert sim.sim_rate == 8.0
    pilot.phase = Phase.APPROACH
    st.sim_rate, pilot._rate_set_t = 8.0, -99.0
    pilot._manage_rate(st)
    assert sim.sim_rate == 1.0
