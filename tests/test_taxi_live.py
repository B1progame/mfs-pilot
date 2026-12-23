"""Regressions from the first live taxi (2026-12-22, EDQC)."""
import struct

from mfs_pilot.ctrl.taxi import TaxiController
from mfs_pilot.nav import facility as F
from mfs_pilot.sim.fake import FakeSim
from mfs_pilot.types import Aircraft


def test_path_behind_does_not_slam_the_nose_wheel():
    ac = Aircraft(name="c172", title_match=["c172"], v_taxi_kt=8.0)
    tc = TaxiController(ac)
    tc.set_route([(47.0, 8.0), (46.995, 8.0)])          # due south
    sim = FakeSim("c172")
    st = sim.read()
    st.lat, st.lon, st.gs_kt = 47.0, 8.0, 3.0
    cmds = []
    for i in range(40):
        st.heading_true = 0.0 + (4.0 if i % 2 else -4.0)   # nose north, error flips around 180
        cmds.append(tc.update(st, 0.1).steering)
    assert all(c >= 0 for c in cmds[10:]) or all(c <= 0 for c in cmds[10:])


def test_msfs2024_short_records_decode():
    ap = struct.pack("<8s3d5i", b"ED", 50.26, 10.99, 444.5, 92, 5, 106, 4, 2)
    rw = struct.pack("<3d3f4i4b", 50.26, 10.99, 444.5, 120.0, 630.8, 18.6, 12, 0, 30, 0, 0, 0, 1, 1)
    a = F.decode_facility_record(F.T_AIRPORT, ap)
    r = F.decode_facility_record(F.T_RUNWAY, rw)
    assert (len(ap), a["n_taxi_paths"], a["n_runways"]) == (52, 106, 2)
    assert (len(rw), r["primary_number"], r["secondary_number"]) == (56, 12, 30)


def test_flt_runway_wins_over_stale_plan():
    from mfs_pilot.scan import parse_flt_runways
    text = "departure_id=EDQC, N50 15', E10 59', +1469\r\ndestination_id=LIQM, N46 15', E10 36', +100\r\n" \
           "departure_runway=12, 0\r\narrival_runway=25, 0\r\n"
    assert parse_flt_runways(text) == {"EDQC": "12", "LIQM": "25"}


def test_msfs_rudder_and_steering_are_mirrored():
    from mfs_pilot.sim.msfs import MsfsSim
    from mfs_pilot.types import Controls
    sent = []
    sim = MsfsSim.__new__(MsfsSim)
    sim.profile = Aircraft(name="c172", title_match=["c172"])
    sim._sent, sim.resend_interval, sim._clock, sim._last_state = {}, 0.0, lambda: 0.0, None
    sim._send = lambda ev, val: sent.append((ev, val)) or True
    sim.apply(Controls(rudder=1.0, steering=0.5))
    vals = dict(sent)
    assert vals["AXIS_RUDDER_SET"] < 0 and vals["STEERING_SET"] < 0


def test_short_arrival_strip_only_warns():
    from mfs_pilot import geo, logbook
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import Pilot
    from mfs_pilot.types import Phase
    from mfs_pilot.web.bus import StatusBus
    sim, ac, plan, dg, ag = build_demo("c172", seed=3)
    plan.arr_runway.length_m = 170.0
    lat, lon = geo.offset(plan.dep_runway.threshold_lat, plan.dep_runway.threshold_lon, 85.0, 40 * 1852.0)
    plan.arr_runway.threshold_lat, plan.arr_runway.threshold_lon = lat, lon
    plan.waypoints = []
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, atc=None, atc_async=False, bus=StatusBus(),
                  logger=logbook.Logbook(enabled=False), weather_rules={"warn_only": True})
    for _ in range(200000):
        pilot.step()
        if pilot.phase in (Phase.DONE, Phase.ABORT, Phase.LANDING) or sim.crashed:
            break
    assert pilot.phase != Phase.ABORT, pilot.reason
    assert pilot.phase in (Phase.LANDING, Phase.DONE)      # it goes for the landing, however it ends
    assert plan.cruise_alt_ft >= plan.arr_runway.elevation_ft + 4000.0 or plan.arr_runway.elevation_ft <= 3000.0


def test_full_stop_at_holding_line_before_lineup():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import Pilot
    from mfs_pilot.types import Phase
    from mfs_pilot import logbook
    sim, ac, plan, dg, ag = build_demo("c172", seed=1, graph=True)
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, atc=None, atc_async=False,
                  logger=logbook.Logbook(enabled=False))
    stopped = 0.0
    for _ in range(40000):
        pilot.step()
        if pilot.sub == "holdshort" and sim.read().gs_kt < 0.5:
            stopped += pilot.dt
        if pilot.phase == Phase.TAKEOFF:
            break
    assert pilot.phase == Phase.TAKEOFF and stopped >= 5.0


def test_mission_panel_prompts_press_enter_and_atc_close_never_uses_escape():
    from mfs_pilot.atc.menu import AtcMenu
    from mfs_pilot.ui.mission import MissionWatcher
    pressed = []
    texts = ["Takeoff Press to announce takeoff via radio", "Climb Reach 8000ft",
             "Hold ALT + N to skip to takeoff", "Taxi Press to welcome passengers via intercom"]
    w = MissionWatcher(read=lambda: texts.pop(0), enter=lambda: pressed.append(1))
    seen = []
    for now in (10.0, 20.0, 30.0, 40.0):
        w.check(now)
        seen.append(w.pending)
    assert seen == [True, False, False, True] and len(pressed) == 2

    class Keys:
        sent = []

        def press_key(self, k):
            self.sent.append(k)

    AtcMenu(lambda: None, None, keys=Keys(), open_key="scrolllock").close()
    assert Keys.sent == ["scrolllock"]


def test_fast_climb_raises_vertical_speed():
    from mfs_pilot.ctrl.common import clamp
    from mfs_pilot.cli import build_demo
    from mfs_pilot.ctrl.enroute import Enroute
    from mfs_pilot.types import Waypoint
    sim, ac, plan, dg, ag = build_demo("c172", seed=1)
    st = sim.read()
    st.ias_kt, st.alt_msl_ft, st.on_ground, st.ap_master, st.ap_hdg = 117.0, 3000.0, False, True, True
    e = Enroute(ac, [Waypoint(st.lat + 1.0, st.lon, alt_ft=8000.0)], 8000.0, sim=sim, mode="ap")
    e.step(st, 0.1)
    first = e.status["vs_cmd"]
    for _ in range(100):
        e.step(st, 0.1)
    assert e.status["vs_cmd"] > first + 200.0


def test_ap_like_g1000_reaches_and_holds_altitude():
    """Engaging VS copies the current vertical speed; ALT hold keeps the altitude of that moment."""
    from mfs_pilot.cli import build_demo
    from mfs_pilot.ctrl.enroute import Enroute
    from mfs_pilot.types import Waypoint
    sim, ac, plan, dg, ag = build_demo("c172", seed=1)
    st = sim.read()
    st.alt_msl_ft, st.alt_agl_ft, st.ias_kt, st.vs_fpm, st.on_ground = 7600.0, 6000.0, 95.0, -290.0, False
    st.ap_master = st.ap_hdg = True
    st.ap_alt = st.ap_vs = False
    st.ap_vs_target_fpm = 0.0

    class G1000:
        held = None

        def event(self, name, value=None):
            if name == "AP_VS_ON":
                st.ap_vs, st.ap_alt, st.ap_vs_target_fpm = True, False, st.vs_fpm
            if name == "AP_ALT_HOLD_ON":
                st.ap_alt, st.ap_vs, self.held = True, False, st.alt_msl_ft

        def set_ap_targets(self, heading=None, altitude_ft=None, vs_fpm=None):
            if vs_fpm is not None:
                st.ap_vs_target_fpm = vs_fpm

    ap = G1000()
    e = Enroute(ac, [Waypoint(st.lat + 2.0, st.lon, alt_ft=8000.0)], 8000.0, sim=ap, mode="ap")
    for i in range(6000):                                   # 10 minutes
        st.t = i * 0.1
        e.step(st, 0.1)
        goal = st.ap_vs_target_fpm if st.ap_vs else (4.0 * (ap.held - st.alt_msl_ft) if st.ap_alt else -290.0)
        st.vs_fpm += (goal - st.vs_fpm) * 0.05
        st.alt_msl_ft += st.vs_fpm * 0.1 / 60.0
    assert e.mode == "ap", e.ap_fail_reason
    assert st.ap_alt and abs(st.alt_msl_ft - 8000.0) < 80.0


def test_cruise_rate_stays_at_least_2x_with_autopilot():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import RatePolicy
    from mfs_pilot.types import Phase
    sim = build_demo("c172", seed=1)[0]
    st = sim.read()
    st.on_ground, st.alt_agl_ft, st.q_rate, st.bank_deg = False, 6000.0, 25.0, 20.0
    pol = RatePolicy(max_rate=16.0, cruise_min_rate=2.0)
    assert pol.safety_cap(st, Phase.CRUISE, ap_engaged=True, hand_fly=False)[0] == 2.0
    assert pol.safety_cap(st, Phase.CRUISE, ap_engaged=False, hand_fly=True)[0] == 1.0
    assert pol.target(st, Phase.CRUISE, ap_engaged=True, hand_fly=False) == 2.0
    st.q_rate = st.bank_deg = st.r_rate = st.p_rate = 0.0
    st.t += 100.0
    assert pol.target(st, Phase.CRUISE, ap_engaged=True, hand_fly=False) == 16.0


def test_take_over_in_flight_skips_waypoints_behind():
    from mfs_pilot import geo, logbook
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import Pilot
    from mfs_pilot.types import Waypoint
    sim, ac, plan, dg, ag = build_demo("c172", seed=1)
    dest = (plan.arr_runway.threshold_lat, plan.arr_runway.threshold_lon)
    far = geo.offset(*dest, 270.0, 30 * 1852.0)
    near = geo.offset(*dest, 270.0, 10 * 1852.0)
    plan.waypoints = [Waypoint(*far, name="BEHIND"), Waypoint(*near, name="AHEAD")]
    st = sim.read()
    st.lat, st.lon = geo.offset(*dest, 270.0, 20 * 1852.0)
    pilot = Pilot(sim, ac, plan, atc=None, logger=logbook.Logbook(enabled=False))
    assert [w.name for w in pilot._waypoints_ahead(st)] == ["AHEAD"]


def test_released_axis_is_centred_once():
    from mfs_pilot import logbook
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import Pilot
    from mfs_pilot.types import Controls
    sim, ac, plan = build_demo("c172", seed=1)[:3]
    pilot = Pilot(sim, ac, plan, atc=None, logger=logbook.Logbook(enabled=False))
    seq = [Controls(aileron=-0.8), Controls(), Controls()]
    for c in seq:
        pilot._centre_released_axes(c)
    assert [c.aileron for c in seq] == [-0.8, 0.0, None]


def test_assigned_altitude_from_atc_text():
    from mfs_pilot.ui.mission import MissionWatcher, assigned_altitude
    assert assigned_altitude("you are 500 ft below your assigned altitude. Climb and maintain 8,000 ft QNH 1012") == 8000.0
    assert assigned_altitude("Climb Reach 8000ft Fly to GALDO") == 8000.0
    assert assigned_altitude("Current temperature of 28 F, climbing 450 fpm") is None
    w = MissionWatcher(read=lambda: "Climb to 8000ft", enter=lambda: None)
    w.check(10.0)
    assert w.altitude_ft == 8000.0 and not w.pending


def test_autopilot_dropped_when_it_flies_away_or_gets_slow():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.ctrl.enroute import Enroute
    from mfs_pilot.types import Waypoint
    for ias, vs in ((110.0, -850.0), (50.0, 0.0)):
        sim, ac = build_demo("c172", seed=1)[:2]
        st = sim.read()
        st.alt_msl_ft, st.alt_agl_ft, st.ias_kt, st.vs_fpm, st.on_ground = 5700.0, 5000.0, ias, vs, False
        st.ap_master = st.ap_hdg = st.ap_vs = True
        st.ap_vs_target_fpm = 500.0
        e = Enroute(ac, [Waypoint(st.lat + 2.0, st.lon, alt_ft=8000.0)], 8000.0, sim=sim, mode="ap")
        for i in range(100):
            st.t = i * 0.1
            e.step(st, 0.1)
        assert e.mode == "hand", (ias, vs)


def test_expedite_climb_call_is_understood():
    from mfs_pilot.ui.mission import assigned_altitude
    assert assigned_altitude("Cessna GDS, please expedite your climb 8,000 ft.") == 8000.0


def test_climb_with_autopilot_keeps_time_compression_in_small_turns():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import RatePolicy
    from mfs_pilot.types import Phase
    st = build_demo("c172", seed=1)[0].read()
    st.on_ground, st.alt_agl_ft, st.p_rate, st.q_rate = False, 5000.0, 0.0, 0.0
    p = RatePolicy(cruise_min_rate=2.0)
    st.bank_deg, st.r_rate = 8.0, 1.8
    assert p.safety_cap(st, Phase.CLIMB, ap_engaged=True, hand_fly=False)[0] == 4.0
    st.bank_deg = 22.0
    assert p.safety_cap(st, Phase.CLIMB, ap_engaged=True, hand_fly=False)[0] == 2.0
    assert p.safety_cap(st, Phase.CLIMB, ap_engaged=False, hand_fly=True)[0] == 1.0


def test_wind_wobble_does_not_slow_the_sim_with_autopilot():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import RatePolicy
    from mfs_pilot.types import Phase
    st = build_demo("c172", seed=1)[0].read()
    st.on_ground, st.alt_agl_ft, st.vs_fpm = False, 6000.0, 300.0
    st.bank_deg, st.r_rate, st.p_rate, st.q_rate = 9.0, 2.0, 18.0, 11.0
    p = RatePolicy(max_rate=4.0, cruise_min_rate=2.0)
    assert p.safety_cap(st, Phase.CRUISE, ap_engaged=True, hand_fly=False)[0] == 16.0
    assert p.target(st, Phase.CRUISE, ap_engaged=True, hand_fly=False) == 4.0
    assert p.safety_cap(st, Phase.CRUISE, ap_engaged=False, hand_fly=True)[0] == 1.0


def test_unanswered_prompt_also_tries_numpad_enter():
    from mfs_pilot.ui.mission import MissionWatcher
    keys = []
    w = MissionWatcher(read=lambda: "Press to acknowledge handoff and contact new center via radio",
                       enter=lambda: keys.append("enter"), other=lambda: keys.append("numpad"))
    for t in (10.0, 20.0, 30.0):
        w.check(t)
    assert keys == ["enter", "numpad", "enter"]


def test_fast_forward_holds_until_shortly_before_descent():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.pilot import RatePolicy
    from mfs_pilot.types import Phase
    st = build_demo("c172", seed=1)[0].read()
    st.on_ground, st.alt_agl_ft, st.vs_fpm = False, 6000.0, 0.0
    st.bank_deg = st.r_rate = st.p_rate = st.q_rate = 0.0
    p = RatePolicy(tod_margin_s=30.0)
    assert p.safety_cap(st, Phase.CRUISE, ap_engaged=True, hand_fly=False, time_to_tod_s=16 * 60.0)[0] == 16.0
    assert p.safety_cap(st, Phase.CRUISE, ap_engaged=True, hand_fly=False, time_to_tod_s=90.0)[0] == 2.0


def test_cruise_altitude_means_the_altimeter():
    from mfs_pilot.cli import build_demo
    from mfs_pilot.ctrl.enroute import Enroute
    from mfs_pilot.types import Waypoint
    sim, ac = build_demo("c172", seed=1)[:2]
    st = sim.read()
    st.alt_msl_ft, st.alt_ind_ft, st.alt_agl_ft, st.ias_kt, st.on_ground = 8800.0, 9240.0, 5000.0, 110.0, False
    e = Enroute(ac, [Waypoint(st.lat + 2.0, st.lon, alt_ft=8800.0)], 8800.0, sim=sim, mode="hand")
    e.phase = "cruise"
    e.step(st, 0.1)
    assert e.status["alt_err_ft"] < -400.0      # 440 ft too high for ATC, although the true altitude matches
