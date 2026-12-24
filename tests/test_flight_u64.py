"""Problems from a real flight U64 -> KGNB (C172): hold short, assigned altitude, cruise sim rate."""
import math
import os

from mfs_pilot import geo, logbook
from mfs_pilot.cli import build_demo
from mfs_pilot.ctrl.common import RunwayFrame
from mfs_pilot.ctrl.enroute import Enroute
from mfs_pilot.nav.taxi_graph import TaxiGraph
from mfs_pilot.pilot import Pilot, RatePolicy
from mfs_pilot.types import Phase, Runway, State
from mfs_pilot.ui.mission import MissionWatcher, assigned_altitude

FIXTURE = os.path.join(os.path.dirname(__file__), "fixtures", "U64.json")
PARKING = (37.93281, -109.34263)


def u64_pilot():
    g = TaxiGraph.load(FIXTURE)
    sim, ac, plan, dg, _ = build_demo("c172", seed=1, graph=True)
    pilot = Pilot(sim, ac, plan, taxi_graph=g, atc=None, atc_async=False, logger=logbook.Logbook(enabled=False))
    rw = g.runways["34"]
    pilot.dep_rw = Runway(icao="U64", ident="34", threshold_lat=rw["lat"], threshold_lon=rw["lon"],
                          heading_true=rw["heading"], length_m=rw["length_m"], width_m=rw["width_m"])
    pilot.clearance.runway = "34"
    return pilot, g, RunwayFrame(pilot.dep_rw)


def test_u64_stops_before_entering_the_departure_runway():
    pilot, g, fr = u64_pilot()
    queue = pilot._plan_taxi_out(State(lat=PARKING[0], lon=PARKING[1], heading_true=80.0, on_ground=True))
    assert [n for n, _ in queue] == ["hold", "lineup"]          # one stop only, none at the far threshold
    hold, lineup = queue[0][1], queue[1][1]
    half = pilot.dep_rw.width_m / 2.0
    assert all(abs(fr.locate(*p)[1]) > half + 20.0 for p in hold)
    along, cross = fr.locate(*hold[-1])
    assert 55.0 <= abs(cross) <= 75.0 and along > 800.0         # the hold node near parking
    assert sum(geo.distance_m(*a, *b) for a, b in zip(hold, hold[1:])) < 120.0
    # back-taxi: stays on the pavement, turns round inside its width, ends facing the takeoff direction
    on = [fr.locate(*p) for p in lineup]
    first = next(i for i, (_, c) in enumerate(on) if abs(c) <= half)
    assert all(abs(c) <= half for _, c in on[first:])
    a, b = lineup[-2], lineup[-1]
    assert abs(geo.wrap180(geo.bearing_deg(*a, *b) - pilot.dep_rw.heading_true)) < 8.0
    assert -40.0 <= on[-1][0] <= 400.0 and min(al for al, _ in on[first:]) > -30.0


def test_runway_crossing_without_hold_node_stops_at_safe_distance():
    g = TaxiGraph("TEST")
    g.add_runway("09", 47.0, 11.0, 90.0, 1000.0, 25.0)
    mid = geo.offset(47.0, 11.0, 90.0, 500.0)
    pts = [geo.offset(*mid, 0.0, 150.0), geo.offset(*mid, 180.0, 150.0)]      # straight across, no nodes near
    stops = g.runway_stops(pts)
    assert len(stops) == 1
    d, point, at_node, ident = stops[0]
    assert ident == "09" and not at_node and abs(d - 90.0) < 3.0
    assert abs(geo.distance_m(*point, *mid) - 60.0) < 3.0


def test_altitude_text_without_spaces_and_german():
    assert assigned_altitude("Climb Reach12000ft Fly to BDROC") == 12000.0
    assert assigned_altitude("Climbto8000ft") == 8000.0
    assert assigned_altitude("Climband maintain8,0o0ft") == 8000.0
    assert assigned_altitude("Descend to 6,500 feet") == 6500.0
    assert assigned_altitude("Steigen Sie auf 12000 Fuß") == 12000.0
    assert assigned_altitude("1 miles north of U64, 7400 ft.") is None


def test_newest_altitude_wins_over_stale_text():
    reads = ["Climb to 8000ft | ", "Reach12000ft | Climb and maintain 8,000 ft",
             "Climb to 8000ft | ", "Reach12000ft | "]
    w = MissionWatcher(read=lambda: reads.pop(0), enter=lambda: None)
    got = []
    for t in range(4):
        w.check(float(t))
        got.append(w.altitude_ft)
    assert got[:2] == [8000.0, 12000.0] and got[2:] == [12000.0, 12000.0]


def test_new_altitude_survives_the_next_control_step():
    sim, ac, plan, _, _ = build_demo("c172", seed=1)
    ctl = Enroute(ac, plan.waypoints, 8000.0, sim=sim, end_alt_ft=plan.arr_runway.elevation_ft + 3000.0)
    st = State(t=10.0, lat=plan.waypoints[0].lat - 1.0, lon=plan.waypoints[0].lon, alt_msl_ft=8000.0,
               alt_agl_ft=3000.0, ias_kt=100.0, gs_kt=100.0, ap_master=True)
    ctl.step(st, 0.2)
    ctl.set_cruise_alt(12000.0)
    ctl.step(st, 0.2)
    assert ctl.cruise_alt == 12000.0
    ctl.floor_ft = 12500.0                                       # terrain stays on top
    ctl.step(st, 0.2)
    assert ctl.cruise_alt == 12500.0


def test_pilot_follows_later_altitude_in_cruise():
    pilot, _, _ = u64_pilot()

    class Panel:
        altitude_ft = 8000.0
    pilot.prompts, pilot.phase = Panel(), Phase.CRUISE
    pilot.ctl = Enroute(pilot.ac, pilot.plan.waypoints, 9000.0)
    pilot._follow_assigned_altitude()
    Panel.altitude_ft = 12000.0
    pilot._follow_assigned_altitude()
    assert pilot.ctl.cruise_alt == pilot.plan.cruise_alt_ft == 12000.0


def rate(phase=Phase.CRUISE, ap=True, agl=1312.0, vs=0.0, close=False):
    pol = RatePolicy()
    st = State(t=100.0, alt_agl_ft=agl, alt_msl_ft=8200.0, vs_fpm=vs, on_ground=False)
    cap, _ = pol.safety_cap(st, phase, ap_engaged=ap, hand_fly=not ap, terrain_close=close)
    return min(cap, pol.target(st, phase, ap_engaged=ap, hand_fly=not ap, terrain_close=close))


def test_level_cruise_over_high_ground_runs_at_4x():
    assert rate() == 4.0
    assert rate(agl=600.0) == 1.0
    assert rate(close=True) == 1.0
    assert rate(vs=-800.0) == 1.0
    assert rate(phase=Phase.CLIMB) == 1.0
    assert rate(phase=Phase.APPROACH) == 1.0
    assert rate(ap=False) == 1.0


def test_u64_back_taxi_and_turn_can_be_driven():
    from mfs_pilot.ctrl.taxi import TaxiController
    pilot, g, fr = u64_pilot()
    queue = pilot._plan_taxi_out(State(lat=PARKING[0], lon=PARKING[1], heading_true=80.0, on_ground=True))
    for name, wps in queue:
        ctl = TaxiController(pilot.ac)
        ctl.set_route(wps)
        sim = Bike(*wps[0], geo.bearing_deg(*wps[0], *wps[2]))
        t = worst = 0.0
        while not ctl.done and t < 900.0:
            st = sim.state(t)
            sim.step(ctl.update(st, 0.1), 0.1)
            worst = max(worst, abs(ctl.status().xtk_m))
            t += 0.1
        assert ctl.done and worst < 4.0, (name, t, worst)
    assert pilot._lined_up(sim.state(t))


class Bike:
    """Ground vehicle for the controller: steered nose wheel, throttle against friction, brakes."""

    def __init__(self, lat, lon, heading):
        self.lat, self.lon, self.h, self.v = lat, lon, heading, 0.0

    def step(self, c, dt):
        a = 2.5 * (c.throttle or 0.0) - 0.15 - 3.0 * (c.brake_left or 0.0)
        self.v = max(0.0, self.v + a * dt)
        turn = self.v / 1.7 * math.tan(math.radians(60.0 * (c.steering or 0.0)))
        self.h = (self.h + math.degrees(turn) * dt) % 360.0
        self.lat, self.lon = geo.offset(self.lat, self.lon, self.h, self.v * dt)

    def state(self, t):
        return State(t=t, lat=self.lat, lon=self.lon, heading_true=self.h, gs_kt=self.v / geo.KT_TO_MS, on_ground=True)
