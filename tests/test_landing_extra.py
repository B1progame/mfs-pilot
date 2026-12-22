"""Robustness tests for the landing law: many seeds, deadstick, low go-arounds, S-grade metrics."""
from __future__ import annotations

import pytest

from mfs_pilot.ctrl.approach import Approach, GoAround, glide_alt_ft
from mfs_pilot.ctrl.common import NM
from mfs_pilot.ctrl.landing import Landing
from mfs_pilot.sim.fake import FakeSim

from tests.test_controllers import FRAME, PRESETS, RWY, _arrival_sim, _fly_arrival, _wind

SEEDS = range(8)
SINK_LIM = {"c172": 250.0, "turboprop": 300.0, "jet": 300.0}
ZONE_LIM = {"c172": 1.0 / 3.0, "turboprop": 1.0 / 3.0, "jet": 0.4}     # jets float further
CROSS_LIM = {"c172": 5.0, "turboprop": 6.5, "jet": 6.5}


@pytest.mark.parametrize("preset", PRESETS)
def test_landing_robust_over_seeds(preset):
    sinks, crosses = [], []
    for seed in SEEDS:
        sim, ac = _arrival_sim(preset, seed)
        r = _fly_arrival(sim, ac)
        assert not r["crashed"] and not r["ga"], (seed, r.get("ga_reason"))
        assert r["phase"] == "stop", seed
        assert r["td_sink_fpm"] < SINK_LIM[preset], (seed, r["td_sink_fpm"])
        assert abs(r["td_cross_m"]) < CROSS_LIM[preset], (seed, r["td_cross_m"])
        assert 0.0 < r["td_along_m"] < ZONE_LIM[preset] * RWY.length_m, (seed, r["td_along_m"])
        assert r["bounces"] == 0, seed
        assert abs(r["end_cross"]) < 4.0, (seed, r["end_cross"])      # rollout holds the centreline
        for k in ("s_sink_ok", "s_cross_ok", "s_zone_ok", "s_bounce_ok", "s_ok",
                  "rollout_cross_max_m", "rollout_decel_max_ms2"):
            assert k in r, k
        sinks.append(r["td_sink_fpm"])
        crosses.append(abs(r["td_cross_m"]))
    assert sum(sinks) / len(sinks) < 170.0
    assert sum(crosses) / len(crosses) < 3.5


def _dead_sim(preset, seed, alt_off, nm=1.5):
    probe = FakeSim(aircraft=preset)
    ac = probe.ac
    d = nm * NM
    lat, lon = FRAME.point(-d, 0.0)
    sim = FakeSim.airborne(lat, lon, glide_alt_ft(ac, RWY, -d) + alt_off, 90.0, ac.v_app,
                           ground_elev_ft=RWY.elevation_ft, aircraft=preset, seed=seed,
                           gear_down=True, flaps=ac.flaps_landing, **_wind("cross10"))
    sim.add_runway(RWY)
    sim.set_ils(RWY)
    return sim, ac


@pytest.mark.parametrize("alt_off", [900.0, 1100.0])
@pytest.mark.parametrize("seed", [0, 1, 2, 3])
def test_deadstick_c172_lands_on_runway(alt_off, seed):
    """Engine out (never restarted): glide, flare without power, land and stop on the runway."""
    sim, ac = _dead_sim("c172", seed, alt_off)
    land = Landing(ac, RWY, sim)
    dt = 0.1
    for i in range(int(600 / dt)):
        sim.tick(dt)
        st = sim.read()
        assert not st.crashed
        if i == 20:                      # engine seen running, then it quits
            sim.engine_running = False
        sim.apply(land.step(st, dt))
        assert not land.go_around        # no power: never a go-around
        if land.done:
            break
    assert land.done and land.status.get("deadstick")
    assert land.status["td_sink_fpm"] < 450.0
    assert abs(land.status["td_cross_m"]) < 8.0
    assert 0.0 < land.status["td_along_m"] < 0.6 * RWY.length_m
    along, cross = FRAME.locate(sim.lat, sim.lon)
    assert 0.0 < along < RWY.length_m and abs(cross) < RWY.width_m / 2.0


def test_unreadable_engine_flag_is_not_deadstick():
    """A sim that never reports a running engine must not switch the landing to deadstick."""
    sim, ac = _arrival_sim("c172", 0)
    land = Landing(ac, RWY, sim)
    st = sim.read()
    st.engine_running = False
    for _ in range(40):
        land.step(st, 0.1)
    assert not land._dead


@pytest.mark.parametrize("preset", PRESETS)
@pytest.mark.parametrize("trigger_agl", [60.0, 25.0, 12.0])
def test_go_around_from_low_height(preset, trigger_agl):
    sim, ac = _arrival_sim(preset, 1)
    app, land = Approach(ac, RWY, sim), Landing(ac, RWY, sim)
    ga, phase, dt, touched = None, "app", 0.1, False
    for _ in range(int(1800 / dt)):
        sim.tick(dt)
        st = sim.read()
        assert not st.crashed
        if phase == "app":
            c = app.step(st, dt)
            phase = "land" if app.done else phase
        elif phase == "land":
            c = land.step(st, dt)
            if st.alt_agl_ft <= trigger_agl or land.go_around:
                phase, ga = "ga", GoAround(ac, RWY, sim)
                c = ga.step(st, dt)
        else:
            c = ga.step(st, dt)
            touched = touched or st.on_ground
            if ga.done:
                break
        sim.apply(c)
    assert phase == "ga" and ga.done and not touched
    assert sim.read().alt_agl_ft >= 1990.0


def test_turbulence_spike_does_not_trigger_gate_go_around():
    """Regression: jet seed 10 had one 1055 fpm gust sample at the 1000 ft gate."""
    sim, ac = _arrival_sim("jet", 10)
    r = _fly_arrival(sim, ac)
    assert not r["ga"] and not r["crashed"], r.get("ga_reason")
