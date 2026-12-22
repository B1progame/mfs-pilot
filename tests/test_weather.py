"""Weather read / assess / preflight go-no-go (no MSFS)."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from mfs_pilot import weather as wx
from mfs_pilot.cli import build_demo
from mfs_pilot.pilot import Pilot
from mfs_pilot.sim.fake import FakeSim, PRESETS
from mfs_pilot.types import Phase, Runway
from mfs_pilot.web.bus import StatusBus


def _rw(h=90.0, length=1500.0, elev=0.0):
    return Runway("X", "09", 0, 0, h, length, elevation_ft=elev)


def test_components():
    h, x = wx.components(90, 10, 90)
    assert abs(h - 10) < 1e-6 and abs(x) < 1e-6
    h, x = wx.components(0, 10, 90)          # wind from north, runway east: from the left
    assert abs(h) < 1e-6 and x < -9.9
    h, x = wx.components(270, 10, 90)
    assert h < -9.9


def test_read_weather_fake_and_missing():
    w = wx.read_weather(FakeSim(wind_kt=12, wind_from_deg=200))
    assert w.valid and w.wind_kt == 12 and w.wind_dir == 200
    assert not wx.read_weather(object()).valid


def test_classes_and_limits():
    assert wx.limits_for(PRESETS["c172"]["aircraft"])["max_crosswind_kt"] <= 15
    assert wx.limits_for(PRESETS["turboprop"]["aircraft"])["max_crosswind_kt"] == 25
    assert wx.limits_for(PRESETS["jet"]["aircraft"])["max_crosswind_kt"] > 28
    ac = PRESETS["c172"]["aircraft"]
    assert wx.limits_for(ac, {"max_crosswind_kt": 8})["max_crosswind_kt"] == 8


def test_assess_cases():
    ac = PRESETS["c172"]["aircraft"]
    r = _rw()
    ok = wx.assess(wx.Weather(wind_dir=80, wind_kt=8, gust_kt=8, visibility_m=20000, valid=True), ac, r, r)
    assert ok.go is True
    xw = wx.assess(wx.Weather(wind_dir=0, wind_kt=30, gust_kt=30, visibility_m=20000, valid=True), ac, r, r)
    assert xw.go is False and any("crosswind" in s for s in xw.reasons)
    vis = wx.assess(wx.Weather(wind_dir=90, wind_kt=3, gust_kt=3, visibility_m=2000, valid=True), ac, r, r)
    assert vis.go is False
    near = wx.assess(wx.Weather(wind_dir=0, wind_kt=14, gust_kt=14, visibility_m=20000, valid=True), ac, r, r)
    assert near.go == "caution"
    hot = wx.assess(wx.Weather(wind_dir=90, wind_kt=0, gust_kt=0, temperature_c=40, qnh_hpa=1000,
                               visibility_m=20000, valid=True), ac, _rw(length=500, elev=5000), _rw())
    assert hot.go is False and hot.density_alt_ft > 8000
    assert wx.assess(wx.Weather(), ac, r, r).go is True


def test_choose_runway_and_v_app_add():
    w = wx.Weather(wind_dir=270, wind_kt=20, gust_kt=30, valid=True)
    r09, r27 = _rw(90), _rw(270)
    assert wx.choose_runway([r09, r27], w) is r27
    d = wx.assess(w, PRESETS["turboprop"]["aircraft"], r27, r27)
    assert 9.0 <= d.v_app_add <= 15.0       # 0.5*20 + 0.5*10


def _pilot(wind, from_deg, **kw):
    sim, ac, plan, g, ag = build_demo("c172", wind_kt=wind, wind_from=from_deg)
    bus = StatusBus()
    p = Pilot(sim, ac, plan, taxi_graph=g, arr_graph=ag, bus=bus, write_note=False, **kw)
    return sim, p, bus


def test_pilot_refuses_strong_crosswind():
    sim, p, bus = _pilot(35.0, 0.0)
    s = p.run(max_wall_s=20)
    assert not s.ok and s.phase == Phase.ABORT and "weather no-go" in s.reason
    chk = bus._setup["preflight"]
    assert [c["id"] for c in chk] == ["weather", "route", "fuel", "engine"]
    assert chk[0]["state"] == "fail"


def test_pilot_accepts_moderate_wind_and_adds_approach_speed():
    sim, p, bus = _pilot(12.0, 70.0)
    base = p.ac.v_app
    for _ in range(40):
        p.step()
    assert p.phase != Phase.ABORT and p.weather_decision.go in (True, "caution")
    assert p.ac.v_app >= base and "v_app_add" in p.ac.extra
    assert bus._setup["preflight"][0]["state"] in ("ok", "warn")


def test_wait_for_weather_times_out():
    sim, p, bus = _pilot(35.0, 0.0, weather_rules={"wait_for_weather": True, "wait_max_s": 5.0})
    s = p.run(max_wall_s=20)
    assert s.phase == Phase.ABORT and "weather" in s.reason and p.sim_elapsed >= 5.0


def test_weather_check_can_be_disabled():
    sim, p, bus = _pilot(35.0, 0.0, weather_rules={"check": False})
    p.step()
    assert p.phase != Phase.ABORT
