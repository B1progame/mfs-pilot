import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mfs_pilot import geo
from mfs_pilot.sim.fake import FakeSim, PRESETS
from mfs_pilot.types import Controls, Runway

RWY = Runway("TEST", "09", 47.0, 8.0, 90.0, 2000.0, 30.0, 1000.0)


def run(sim, secs, dt=0.1, fn=None):
    for _ in range(int(secs / dt)):
        if fn:
            fn(sim.read())
        sim.tick(dt)
    return sim.read()


def test_parked_stays_put():
    sim = FakeSim.at_runway(RWY)
    s0 = sim.read()
    s = run(sim, 30)
    assert s.on_ground and not s.crashed
    assert geo.distance_m(s0.lat, s0.lon, s.lat, s.lon) < 0.5
    assert s.gs_kt < 0.1 and abs(s.vs_fpm) < 5 and s.alt_agl_ft < 0.4
    assert s.surface_is_runway


def test_parked_with_idle_engine_and_wind_stays_put():
    sim = FakeSim.at_runway(RWY, engine_running=True, wind_kt=15, wind_from_deg=60)
    sim.apply(Controls(parking_brake=False))
    s = run(sim, 20)
    assert s.gs_kt < 0.1


def _takeoff(sim, elev=0.4):
    sim.apply(Controls(throttle=1.0, brake_left=0, brake_right=0, parking_brake=False))
    state = {"rot": False}

    def ctl(s):
        hdg_err = geo.wrap180(RWY.heading_true - s.heading_true)
        sim.apply(Controls(rudder=max(-1, min(1, hdg_err * 0.1)),
                           elevator=(elev if s.alt_agl_ft < 8 else 0.12) if s.ias_kt >= 55 else 0.0))
    return ctl


def test_takeoff_and_climb():
    sim = FakeSim.at_runway(RWY, engine_running=True)
    ctl = _takeoff(sim)
    s = run(sim, 25, fn=ctl)
    assert not s.crashed
    assert not s.on_ground, "should have lifted off within 25 s"
    assert s.alt_agl_ft > 20
    s = run(sim, 40, fn=ctl)
    assert s.alt_agl_ft > 250 and s.ias_kt > 55


def test_hands_off_cruise_stable():
    sim = FakeSim.airborne(47.0, 8.0, 4000, 90, 100)
    s0 = sim.read()
    assert abs(s0.vs_fpm) < 5
    lo = hi = s0.alt_msl_ft
    pmax = 0.0

    def watch(s):
        nonlocal lo, hi, pmax
        lo, hi = min(lo, s.alt_msl_ft), max(hi, s.alt_msl_ft)
        pmax = max(pmax, abs(s.pitch_deg), abs(s.bank_deg))
        assert 60 < s.ias_kt < 150 and not s.crashed
    s = run(sim, 30, fn=watch)
    assert pmax < 25
    assert hi - lo < 250
    assert abs(s.bank_deg) < 10 and s.alt_agl_ft > 3000


def test_ap_hdg_alt_hold():
    sim = FakeSim.airborne(47.0, 8.0, 4000, 0, 100)
    sim.apply(Controls(throttle=1.0))
    sim.set_ap_targets(heading=90, altitude_ft=4400)
    for e in ("AP_MASTER", "AP_HDG_HOLD_ON", "AP_ALT_HOLD_ON"):
        sim.event(e)
    s = run(sim, 120)
    assert s.ap_master and s.ap_hdg and s.ap_alt
    assert abs(geo.wrap180(s.heading_true - 90)) < 2.0
    assert abs(s.alt_msl_ft - 4400) < 30
    assert abs(s.vs_fpm) < 100 and abs(s.bank_deg) < 3


def test_ap_vs_hold_and_nav():
    sim = FakeSim.airborne(47.0, 8.0, 3000, 0, 100)
    sim.apply(Controls(throttle=1.0))
    sim.set_ap_targets(vs_fpm=400)
    for e in ("AP_MASTER", "AP_VS_ON"):
        sim.event(e)
    s = run(sim, 30)
    assert 300 < s.vs_fpm < 500
    # NAV to a waypoint to the east, starting off course to the north
    sim = FakeSim.airborne(47.0, 8.0, 3000, 0, 100)
    wp = geo.offset(47.0, 8.0, 90, 12000)
    sim.set_waypoints([(47.0, 8.0), wp, geo.offset(wp[0], wp[1], 90, 12000)])
    sim.set_waypoints([wp], start=(47.0, 8.0))
    sim.event("AP_MASTER")
    sim.event("AP_NAV1_HOLD_ON")
    sim.event("AP_ALT_HOLD_ON")
    s = run(sim, 150)
    assert abs(s.gps_xtk_m) < 150
    assert s.gps_wp_dist_m < 12000


def test_hard_landing_crashes():
    sim = FakeSim.airborne(47.0, 8.0, 1000 + 2, 90, 60, ground_elev_ft=1000.0)
    sim.vz = -4.5   # about -900 fpm
    s = run(sim, 3)
    assert s.crashed and s.on_ground


def test_gentle_touchdown_ok():
    sim = FakeSim.at_runway(RWY, along_m=500, engine_running=True)
    sim.hgt = 0.3
    sim.u = 33.0
    sim.vz = -0.8
    sim.cmd["throttle"] = 0.0
    sim.theta = math.radians(3)
    sim.cmd["parking"] = False
    s = run(sim, 5)
    assert not s.crashed and s.on_ground


def test_steep_bank_touchdown_crashes():
    sim = FakeSim.airborne(47.0, 8.0, 1000 + 3, 90, 70, ground_elev_ft=1000.0)
    sim.phi = math.radians(40)
    sim.vz = -0.5
    s = run(sim, 3)
    assert s.crashed


def test_sim_rate():
    sim = FakeSim.airborne(47.0, 8.0, 4000, 90, 100)
    sim.tick(0.1)
    assert sim.read().t == pytest.approx(0.1, abs=1e-6)
    sim.set_sim_rate(4)
    t0 = sim.read().t
    sim.tick(0.1)
    s = sim.read()
    assert s.sim_rate == 4
    assert s.t - t0 == pytest.approx(0.4, abs=1e-6)


def test_ils_signs():
    # 5 km before threshold on the extended centreline, 3 degrees up
    back = geo.offset(RWY.threshold_lat, RWY.threshold_lon, RWY.heading_true + 180, 5000)
    alt = 1000 + 5000 * math.tan(math.radians(3)) / 0.3048
    sim = FakeSim.airborne(back[0], back[1], alt, 90, 80, ground_elev_ft=1000, ils_runway=RWY)
    s = sim.read()
    assert s.nav_loc_valid and abs(s.nav_loc_err_deg) < 0.3
    assert s.nav_gs_valid and abs(s.nav_gs_err_deg) < 0.5
    assert 6900 < s.nav_dme_m < 7100
    # offset to the right of centreline (heading 90: right = south)
    right = geo.offset(back[0], back[1], 180, 300)
    s = FakeSim.airborne(right[0], right[1], alt + 400, 90, 80, ground_elev_ft=1000,
                         ils_runway=RWY).read()
    assert s.nav_loc_err_deg > 1.0
    assert s.nav_gs_err_deg > 1.0
    left = geo.offset(back[0], back[1], 0, 300)
    s = FakeSim.airborne(left[0], left[1], alt - 300, 90, 80, ground_elev_ft=1000,
                         ils_runway=RWY).read()
    assert s.nav_loc_err_deg < -1.0
    assert s.nav_gs_err_deg < -1.0


def test_engine_start_events():
    sim = FakeSim.at_runway(RWY)
    sim.event("MASTER_BATTERY_ON")
    assert sim.read().raw["flags"]["MASTER_BATTERY"]
    sim.event("ENGINE_AUTO_START")
    run(sim, 2)
    assert not sim.read().engine_running
    s = run(sim, 4)
    assert s.engine_running and s.rpm > 500


def test_taxi_steering():
    sim = FakeSim.at_runway(RWY, engine_running=True)
    sim.apply(Controls(parking_brake=False, throttle=0.25))
    s = run(sim, 15, fn=lambda s: sim.apply(Controls(throttle=0.25 if s.gs_kt < 8 else 0.1)))
    assert 3 < s.gs_kt < 15
    h0 = s.heading_true
    sim.apply(Controls(steering=0.5))
    s = run(sim, 4)
    assert geo.wrap180(s.heading_true - h0) > 10
    sim.apply(Controls(steering=0.0, throttle=0.0, brake_left=1, brake_right=1))
    s = run(sim, 8)
    assert s.gs_kt < 0.2


def test_grass_flag():
    sim = FakeSim(47.1, 8.0, 90)
    sim.add_runway(RWY)
    assert not sim.read().surface_is_runway


@pytest.mark.parametrize("name", ["turboprop", "jet"])
def test_presets_fly(name):
    ac = PRESETS[name]["aircraft"]
    sim = FakeSim.airborne(47.0, 8.0, 8000, 90, ac.v_climb + 30, aircraft=name)
    caps = sim.capabilities()
    assert caps["retractable_gear"] and caps["autothrottle"] and caps["apr"]
    lo = hi = 8000
    for _ in range(300):
        sim.tick(0.1)
        s = sim.read()
        lo, hi = min(lo, s.alt_msl_ft), max(hi, s.alt_msl_ft)
        assert not s.crashed
    assert hi - lo < 500 and abs(s.bank_deg) < 10


@pytest.mark.parametrize("name", ["turboprop", "jet"])
def test_presets_takeoff(name):
    ac = PRESETS[name]["aircraft"]
    sim = FakeSim.at_runway(Runway("T", "09", 47.0, 8.0, 90.0, 4000.0, 45.0, 0.0), aircraft=name,
                            engine_running=True)
    sim.apply(Controls(throttle=1.0, parking_brake=False))

    def ctl(s):
        sim.apply(Controls(rudder=max(-1, min(1, geo.wrap180(90 - s.heading_true) * 0.1)),
                           elevator=0.45 if s.ias_kt >= ac.vr else 0.0))
    s = run(sim, 60, fn=ctl)
    assert not s.crashed and not s.on_ground and s.alt_agl_ft > 100


def test_ap_unavailable_and_capabilities():
    sim = FakeSim.airborne(47.0, 8.0, 4000, 0, 100, aircraft="c172_noap")
    caps = sim.capabilities()
    assert not caps["ap_available"] and not caps["gps_nav"] and not caps["autothrottle"]
    sim.event("AP_MASTER")
    assert not sim.read().ap_master
    assert FakeSim().capabilities() == {"ap_available": True, "gps_nav": True, "apr": True,
                                        "autothrottle": False, "retractable_gear": False,
                                        "engines": 1}
    assert not FakeSim(ap_available=False).capabilities()["ap_available"]


def test_gear_retract_and_autothrottle():
    sim = FakeSim.airborne(47.0, 8.0, 3000, 90, 160, aircraft="turboprop", gear_down=True)
    sim.apply(Controls(gear=False))
    s = run(sim, 8)
    assert not s.gear_down
    sim.set_ap_targets(speed_kt=200)
    sim.event("AP_MASTER")
    sim.event("AP_PANEL_SPEED_HOLD")
    s = run(sim, 120)
    assert abs(s.ias_kt - 200) < 10


def test_deterministic_with_noise_and_turbulence():
    def go():
        sim = FakeSim.airborne(47.0, 8.0, 4000, 90, 100, seed=3, turbulence_kt=5, noise=1.0,
                               wind_kt=10, wind_from_deg=200)
        run(sim, 20)
        s = sim.read()
        return s.alt_msl_ft, s.heading_true
    assert go() == go()
