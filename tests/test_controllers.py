"""Closed-loop tests of the flight controllers against FakeSim (all three aircraft presets)."""
from __future__ import annotations

import math

import pytest

from mfs_pilot import geo
from mfs_pilot.ctrl.approach import Approach, GoAround, default_final_fix_nm, glide_alt_ft, plan_arrival
from mfs_pilot.ctrl.common import NM, RunwayFrame
from mfs_pilot.ctrl.enroute import Enroute
from mfs_pilot.ctrl.landing import Landing
from mfs_pilot.ctrl.takeoff import Takeoff
from mfs_pilot.sim.fake import FakeSim
from mfs_pilot.types import Controls, Runway, Waypoint

PRESETS = ["c172", "turboprop", "jet"]
RWY = Runway("TEST", "09", 47.0, 8.0, 90.0, 2500.0, 30.0, 1000.0)
FRAME = RunwayFrame(RWY)


# ---------------------------------------------------------------------------------------------
# helpers
def _wind(kind):
    return {"calm": dict(wind_kt=0, wind_from_deg=0, turbulence_kt=0.0),
            "wind": dict(wind_kt=12, wind_from_deg=300, turbulence_kt=2.0),
            "cross10": dict(wind_kt=10, wind_from_deg=0, turbulence_kt=2.0)}[kind]


def _arrival_sim(preset, seed, wind="cross10", start_nm=None, alt_off=0.0, ias_off=0.0,
                 cross0=0.0, ils=True):
    probe = FakeSim(aircraft=preset)
    ac = probe.ac
    d = (start_nm or default_final_fix_nm(ac)) * NM
    lat, lon = FRAME.point(-d, cross0)
    app0 = Approach(ac, RWY)
    gear_down = True if not ac.retractable_gear else None
    sim = FakeSim.airborne(lat, lon, glide_alt_ft(ac, RWY, -d) + alt_off, 90.0,
                           app0.arr_speed() + ias_off, ground_elev_ft=RWY.elevation_ft,
                           aircraft=preset, seed=seed, gear_down=gear_down, **_wind(wind))
    sim.add_runway(RWY)
    if ils:
        sim.set_ils(RWY)
    return sim, ac


def _fly_arrival(sim, ac, max_s=1500.0, dt=0.1):
    """Approach -> (go-around) -> landing -> stop. Returns a result dict."""
    app, land = Approach(ac, RWY, sim), Landing(ac, RWY, sim)
    ga = None
    phase = "app"
    res = {"crashed": False, "ga": False, "ga_reason": None, "ga_done": False}
    for _ in range(int(max_s / dt)):
        sim.tick(dt)
        st = sim.read()
        if st.crashed:
            res["crashed"] = True
            break
        if phase == "app":
            c = app.step(st, dt)
            if app.done:
                if app.go_around:
                    phase, ga = "ga", GoAround(ac, RWY, sim)
                    res.update(ga=True, ga_reason=app.status.get("go_around_reason"))
                else:
                    phase = "land"
        elif phase == "land":
            c = land.step(st, dt)
            if land.go_around:
                phase, ga = "ga", GoAround(ac, RWY, sim)
                res.update(ga=True, ga_reason=land.status.get("go_around_reason"))
                c = ga.step(st, dt)
            elif land.done:
                phase = "stop"
        elif phase == "ga":
            c = ga.step(st, dt)
            if ga.done:
                res["ga_done"] = True
                res["ga_state"] = st
                break
        if phase == "stop":
            c = Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            if st.gs_kt < 0.5:
                break
        sim.apply(c)
    along, cross = FRAME.locate(sim.lat, sim.lon)
    res.update(land.status)
    res.update(end_along=along, end_cross=cross, phase=phase, t=sim.t, st=sim.read())
    return res


# ---------------------------------------------------------------------------------------------
# takeoff
@pytest.mark.parametrize("preset", PRESETS)
@pytest.mark.parametrize("wind", ["calm", "wind"])
@pytest.mark.parametrize("seed", [0, 1])
def test_takeoff_to_500ft(preset, wind, seed):
    sim = FakeSim.at_runway(RWY, aircraft=preset, engine_running=True, seed=seed, **_wind(wind))
    ac = sim.ac
    tk = Takeoff(ac, RWY, sim)
    dt = 0.1
    max_cross = 0.0
    for _ in range(int(240 / dt)):
        sim.tick(dt)
        st = sim.read()
        assert not st.crashed
        sim.apply(tk.step(st, dt))
        if st.on_ground:
            max_cross = max(max_cross, abs(tk.status.get("cross_m", 0.0)))
        if tk.done:
            break
    st = sim.read()
    assert tk.done and not tk.failed and not tk.rejected, tk.status
    assert st.alt_agl_ft >= 495
    assert max_cross < 6.0
    assert st.ias_kt > ac.vr and st.ias_kt > 1.15 * ac.v_stall_clean
    if ac.retractable_gear:
        assert not st.gear_down
    along, cross = FRAME.locate(sim.lat, sim.lon)
    assert abs(cross) < 60.0
    assert tk.status["liftoff_along_m"] < 0.7 * RWY.length_m


@pytest.mark.parametrize("preset", PRESETS)
def test_takeoff_rejected_on_engine_failure(preset):
    sim = FakeSim.at_runway(RWY, aircraft=preset, engine_running=True)
    ac = sim.ac
    tk = Takeoff(ac, RWY, sim)
    dt = 0.1
    failed_at = None
    for _ in range(int(240 / dt)):
        sim.tick(dt)
        st = sim.read()
        if failed_at is None and st.ias_kt > 0.45 * ac.vr:
            sim.engine_running = False
            failed_at = st.t
        sim.apply(tk.step(sim.read(), dt))
        if tk.done:
            break
    st = sim.read()
    assert failed_at is not None
    assert tk.rejected and tk.done
    assert not st.crashed and st.gs_kt < 3.0
    along, cross = FRAME.locate(sim.lat, sim.lon)
    assert 0 < along < RWY.length_m and abs(cross) < RWY.width_m / 2


def test_takeoff_refuses_when_not_lined_up():
    sim = FakeSim.at_runway(RWY, aircraft="c172", engine_running=True, cross_m=20.0)
    tk = Takeoff(sim.ac, RWY, sim)
    sim.tick(0.1)
    tk.step(sim.read(), 0.1)
    assert tk.failed and tk.done


# ---------------------------------------------------------------------------------------------
# en route
_ENR = {"c172": (74.0, 5000.0, 1.0, 3000.0), "turboprop": (120.0, 9000.0, 1.5, 5000.0),
        "jet": (190.0, 15000.0, 2.5, 5000.0)}


def _route(preset):
    _, cruise, sc, end_alt = _ENR[preset]
    p0 = (47.0, 8.0)
    p1 = geo.offset(*p0, 90.0, 12 * NM * sc)
    p2 = geo.offset(*p1, 20.0, 14 * NM * sc)
    p3 = geo.offset(*p2, 95.0, 14 * NM * sc)
    return p0, [Waypoint(*p1, name="A"), Waypoint(*p2, name="B"),
                Waypoint(*p3, alt_ft=end_alt, name="C")]


def _fly_enroute(preset, mode, wind="calm", seed=0, sim_kw=None, hook=None, dt=0.2):
    ias, cruise, sc, end_alt = _ENR[preset]
    p0, wps = _route(preset)
    sim = FakeSim.airborne(p0[0], p0[1], 2000.0, 90.0, ias, ground_elev_ft=1000.0,
                           aircraft=preset, seed=seed, **_wind(wind), **(sim_kw or {}))
    en = Enroute(sim.ac, wps, cruise, sim, mode=mode)
    legs = [p0] + [(w.lat, w.lon) for w in wps]
    max_xtk, max_alt_dev, reached_cruise = 0.0, 0.0, None
    for i in range(int(7200 / dt)):
        sim.tick(dt)
        st = sim.read()
        assert not st.crashed
        if hook:
            hook(sim, st)
        sim.apply(en.step(st, dt))
        if en.done:
            break
        if en.phase == "cruise" and reached_cruise is None:
            reached_cruise = st.t
        if en.phase == "cruise" and reached_cruise is not None and st.t > reached_cruise + 90:
            max_alt_dev = max(max_alt_dev, abs(st.alt_msl_ft - cruise))
        # cross-track on straight legs only (away from the turns)
        k = en.idx
        if k >= 1 and en.phase == "cruise":
            a, b = legs[k], legs[k + 1]
            course = geo.bearing_deg(a[0], a[1], b[0], b[1])
            al, cr = geo.along_cross(a[0], a[1], course, st.lat, st.lon)
            leg_len = geo.distance_m(a[0], a[1], b[0], b[1])
            if 5 * NM < al < leg_len - 5 * NM * sc:
                max_xtk = max(max_xtk, abs(cr))
        elif k == 0 and en.phase == "cruise":
            a, b = legs[0], legs[1]
            course = geo.bearing_deg(a[0], a[1], b[0], b[1])
            al, cr = geo.along_cross(a[0], a[1], course, st.lat, st.lon)
            if al > 8 * NM * sc:
                max_xtk = max(max_xtk, abs(cr))
    return sim, en, max_xtk, max_alt_dev, reached_cruise


@pytest.mark.parametrize("preset", PRESETS)
@pytest.mark.parametrize("mode", ["hand", "ap"])
@pytest.mark.parametrize("wind", ["calm", "wind"])
def test_enroute_follows_route(preset, mode, wind):
    sim, en, max_xtk, max_alt_dev, reached = _fly_enroute(preset, mode, wind)
    assert en.done
    assert en.mode == mode, en.ap_fail_reason
    assert reached is not None
    assert max_xtk < 0.5 * NM, max_xtk
    assert max_alt_dev < 100.0, max_alt_dev
    st = sim.read()
    _, wps = _route(preset)
    assert abs(st.alt_msl_ft - wps[-1].alt_ft) < 500.0
    assert st.ias_kt > 1.15 * sim.ac.v_stall_clean


def test_enroute_without_ap_flies_by_hand():
    simx = FakeSim.airborne(47.0, 8.0, 2000.0, 90.0, 74.0, ground_elev_ft=1000.0,
                            aircraft="c172_noap")
    _, wps = _route("c172")
    en = Enroute(simx.ac, wps, 5000.0, simx, mode="auto")
    assert en.mode == "hand"
    dt = 0.2
    peak = 0.0
    for _ in range(int(1500 / dt)):
        simx.tick(dt)
        st = simx.read()
        simx.apply(en.step(st, dt))
        assert not st.crashed
        peak = max(peak, st.alt_msl_ft)
        if en.done:
            break
    assert en.done and en.mode == "hand"
    assert 4900.0 < peak < 5150.0


def test_enroute_ap_failure_falls_back_to_hand():
    def hook(sim, st):
        if st.t > 400 and sim.ap_available:
            sim.ap_available = False     # the autopilot dies; its master may stay latched
            sim.ap_master = False

    sim, en, max_xtk, _, _ = _fly_enroute("c172", "ap", hook=hook)
    assert en.mode == "hand"
    assert en.ap_fail_reason
    assert en.done
    assert not sim.crashed


# ---------------------------------------------------------------------------------------------
# approach + landing
@pytest.mark.parametrize("preset", PRESETS)
@pytest.mark.parametrize("seed", [0, 1, 2])
def test_approach_and_landing_crosswind(preset, seed):
    sim, ac = _arrival_sim(preset, seed)
    r = _fly_arrival(sim, ac)
    assert not r["crashed"], r
    assert not r["ga"], r.get("ga_reason")
    assert r["phase"] == "stop"
    assert r["td_sink_fpm"] < 300.0, r["td_sink_fpm"]
    assert abs(r["td_cross_m"]) < 5.0, r["td_cross_m"]
    assert 0.0 < r["td_along_m"] < RWY.length_m / 3.0, r["td_along_m"]
    assert 0 < r["end_along"] < RWY.length_m
    assert abs(r["end_cross"]) < RWY.width_m / 2.0


@pytest.mark.parametrize("preset", PRESETS)
def test_approach_without_ils_uses_geometry(preset):
    sim, ac = _arrival_sim(preset, 4, ils=False)
    r = _fly_arrival(sim, ac)
    assert not r["crashed"] and not r["ga"]
    assert r["td_sink_fpm"] < 300.0 and abs(r["td_cross_m"]) < 8.0
    assert 0 < r["td_along_m"] < RWY.length_m / 3.0
    assert 0 < r["end_along"] < RWY.length_m


@pytest.mark.parametrize("preset", PRESETS)
def test_approach_intercepts_from_offset(preset):
    sim, ac = _arrival_sim(preset, 5, wind="calm", cross0=700.0)
    r = _fly_arrival(sim, ac)
    assert not r["crashed"] and not r["ga"], r.get("ga_reason")
    assert r["td_sink_fpm"] < 300.0 and abs(r["td_cross_m"]) < 8.0


@pytest.mark.parametrize("preset", PRESETS)
def test_go_around_when_high_and_fast_at_1000ft(preset):
    # 3.6 NM out on a 3 degree path is roughly 1100 ft AGL; inject +700 ft and +30 kt
    sim, ac = _arrival_sim(preset, 6, wind="calm", start_nm=3.6, alt_off=700.0, ias_off=30.0)
    r = _fly_arrival(sim, ac)
    assert r["ga"], "go-around expected"
    assert not r["crashed"]
    assert r["ga_done"]
    st = r["ga_state"]
    assert st.alt_agl_ft >= 1990.0
    assert abs(r["end_cross"]) < 150.0
    if ac.retractable_gear:
        assert not st.gear_down


@pytest.mark.parametrize("preset", PRESETS)
def test_landing_survives_wind_and_turbulence(preset):
    sim, ac = _arrival_sim(preset, 7, wind="wind")
    r = _fly_arrival(sim, ac)
    assert not r["crashed"] and not r["ga"]
    assert r["td_sink_fpm"] < 300.0
    assert 0 < r["end_along"] < RWY.length_m


# ---------------------------------------------------------------------------------------------
# a complete flight through all controllers
@pytest.mark.parametrize("preset,mode", [("c172", "ap"), ("turboprop", "hand"), ("jet", "ap")])
def test_full_flight_takeoff_to_stop(preset, mode):
    rw_dep = RWY
    dest = Runway("DEST", "27", 47.0, 8.4, 270.0, 2500.0, 30.0, 1000.0)
    sim = FakeSim.at_runway(rw_dep, aircraft=preset, engine_running=True, seed=3,
                            wind_kt=8, wind_from_deg=20, turbulence_kt=1.0)
    sim.add_runway(dest)
    ac = sim.ac
    dt = 0.1
    # takeoff
    tk = Takeoff(ac, rw_dep, sim)
    for _ in range(int(240 / dt)):
        sim.tick(dt)
        st = sim.read()
        assert not st.crashed
        sim.apply(tk.step(st, dt))
        if tk.done:
            break
    assert tk.done and not tk.failed
    # en route: via a waypoint north of the field, then the arrival fixes
    cruise = {"c172": 4000.0, "turboprop": 6000.0, "jet": 9000.0}[preset]
    st = sim.read()
    arr = plan_arrival(ac, dest, st.lat, st.lon)
    mid = geo.offset(rw_dep.threshold_lat, rw_dep.threshold_lon, 0.0, 8000.0)
    mid = geo.offset(*mid, 90.0, 9000.0)
    wps = [Waypoint(*mid, name="MID")] + arr
    en = Enroute(ac, wps, cruise, sim, mode=mode)
    for _ in range(int(5400 / 0.2)):
        sim.tick(0.2)
        st = sim.read()
        assert not st.crashed
        sim.apply(en.step(st, 0.2))
        if en.done:
            break
    assert en.done, en.status
    # approach and landing
    sim.set_ils(dest)
    r = _fly_arrival_for(sim, ac, dest)
    assert not r["crashed"]
    assert r["phase"] == "stop" or r["ga"]
    if not r["ga"]:
        assert r["td_sink_fpm"] < 300.0
        fr = RunwayFrame(dest)
        along, cross = fr.locate(sim.lat, sim.lon)
        assert 0 < along < dest.length_m and abs(cross) < dest.width_m / 2


def _fly_arrival_for(sim, ac, rw, max_s=1500.0, dt=0.1):
    app, land = Approach(ac, rw, sim), Landing(ac, rw, sim)
    phase = "app"
    res = {"crashed": False, "ga": False}
    for _ in range(int(max_s / dt)):
        sim.tick(dt)
        st = sim.read()
        if st.crashed:
            res["crashed"] = True
            break
        if phase == "app":
            c = app.step(st, dt)
            if app.done:
                if app.go_around:
                    res["ga"] = True
                    break
                phase = "land"
        elif phase == "land":
            c = land.step(st, dt)
            if land.go_around:
                res["ga"] = True
                break
            if land.done:
                phase = "stop"
        if phase == "stop":
            c = Controls(throttle=0.0, brake_left=1.0, brake_right=1.0)
            if st.gs_kt < 0.5:
                break
        sim.apply(c)
    res.update(land.status)
    res["phase"] = phase
    return res
