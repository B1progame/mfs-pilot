import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import math
import struct

import pytest

from mfs_pilot.ctrl.pid import PID, clamp, lerp_table, slew
from mfs_pilot.ctrl.taxi import TaxiController
from mfs_pilot.geo import KT_TO_MS, distance_m, to_local
from mfs_pilot.nav import facility as fac
from mfs_pilot.nav.taxi_graph import (TaxiGraph, fillet_latlon, fillet_path, from_local,
                                      parse_taxi_clearance)
from mfs_pilot.types import Aircraft, State

LAT0, LON0 = 47.0, 8.0


def ll(e, n):
    return from_local(LAT0, LON0, e, n)


def make_airport():
    """
    n3(0,200) -- n4(100,200)                 taxiway B from n2 east to n5
    |                                         A: n0 -> n1 -> n2 ; C: n2 -> n3
    n2(0,100) -- n5(100,100) -- n6(200,100)  hold node n6 near runway 09 threshold
    |
    n1(0,50)
    |
    n0(0,0)  parking P1 at (-30,0) attached to n0
    """
    g = TaxiGraph("TEST", LAT0, LON0)
    pts = {0: (0, 0), 1: (0, 50), 2: (0, 100), 3: (0, 200), 4: (100, 200), 5: (100, 100), 6: (200, 100)}
    for i, (e, n) in pts.items():
        g.add_node(*ll(e, n), node_id=i, ptype=2 if i == 6 else 1)
    g.add_edge(0, 1, "A"); g.add_edge(1, 2, "A")
    g.add_edge(2, 3, "C"); g.add_edge(3, 4, "D"); g.add_edge(4, 5, "E")
    g.add_edge(2, 5, "B"); g.add_edge(5, 6, "B")
    g.add_node(*ll(-30, 0), node_id=10, kind="parking", label="GATE_A 1")
    g.add_edge(10, 0, "", 10, "parking")
    # runway 09 threshold east of node 6, heading 090
    g.add_runway("09", *ll(220, 100), 90.0, 1000.0)
    g.add_runway("27", *ll(1220, 100), 270.0, 1000.0)
    g.finalize()
    return g


# ------------------------------------------------------------------ PID
def test_pid_converges_and_limits():
    pid = PID(1.0, 0.5, 0.0, -1.0, 1.0)
    x = 0.0
    for _ in range(400):
        x += pid.update(1.0, x, 0.05) * 0.05 * 2
    assert abs(x - 1.0) < 0.02
    assert -1.0 <= pid.last_output <= 1.0


def test_pid_antiwindup_and_derivative_on_measurement():
    pid = PID(0.1, 1.0, 0.0, -1.0, 1.0, i_limit=0.5)
    for _ in range(1000):
        pid.update(100.0, 0.0, 0.1)
    assert pid.integral <= 0.5 + 1e-9
    d = PID(0.0, 0.0, 1.0, -10, 10)
    d.update(0.0, 0.0, 0.1)
    assert d.update(50.0, 0.0, 0.1) == 0.0          # setpoint step: no kick
    assert d.update(50.0, 1.0, 0.1) == pytest.approx(-10.0)  # measurement rising -> negative D
    assert pid.update(1, 0, 0.0) == pid.last_output  # dt=0 safe
    pid.reset()
    assert pid.integral == 0.0


def test_helpers():
    assert clamp(5, 0, 1) == 1
    assert slew(0.0, 1.0, 0.5, 0.5) == 0.25
    assert slew(1.0, 0.0, 10, 1) == 0.0
    tbl = [(0, 0), (10, 100)]
    assert lerp_table(5, tbl) == 50 and lerp_table(-1, tbl) == 0 and lerp_table(99, tbl) == 100


# ------------------------------------------------------------------ graph
def test_route_and_runway_and_parking():
    g = make_airport()
    r = g.route(0, 6)
    assert r == [0, 1, 2, 5, 6]
    assert g.route(10, 6)[0] == 10
    assert g.route_to_runway(0, "09")[-1] == 6
    assert g.route_to_parking(6, "gate_a 1")[-1] == 10
    assert g.route_to_parking(6)[-1] == 10
    assert g.route((LAT0 + 0.0001, LON0), 3)[0] == 0      # snaps to nearest node
    # parking nodes are never used as pass-through
    assert 10 not in g.route(0, 6)


def test_route_by_names_and_clearance():
    g = make_airport()
    assert g.route_by_names(0, ["A", "B"], until=[6]) == [0, 1, 2, 5, 6]
    assert g.route_by_names(0, ["A", "C"]) == [0, 1, 2, 3]
    names, hold = parse_taxi_clearance("Taxi via Alpha, Bravo, hold short runway zero niner")
    assert names == ["A", "B"] and hold == "09"
    names, hold = parse_taxi_clearance("taxi via A B3 and C hold short of runway 27L")
    assert names == ["A", "B3", "C"] and hold == "27L"


def test_json_roundtrip(tmp_path):
    g = make_airport()
    p = tmp_path / "x" / "TEST.json"
    g.save(str(p))
    g2 = TaxiGraph.load(str(p))
    assert g2.route(0, 6) == g.route(0, 6)
    assert g2.runway_holds["09"] == [6]
    assert g2.find_parking("GATE_A 1") == 10


def test_fillet_geometry():
    pts = [(0, 0), (0, 100), (100, 100)]          # 90 degree right turn
    out = fillet_path(pts, radius=15, step=1.0)
    # closest approach to the corner vertex = r*(sqrt2-1)
    dmin = min(math.hypot(x, y - 100) for x, y in out)
    assert dmin == pytest.approx(15 * (math.sqrt(2) - 1), abs=0.3)
    assert out[0] == (0, 0) and out[-1] == (100, 100)
    # tangent entry/exit: first/last points lie on the legs
    assert any(abs(x) < 1e-6 and abs(y - 85) < 1.0 for x, y in out)
    # spacing never large
    assert max(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(out, out[1:])) <= 1.6
    # short legs shrink the radius instead of overlapping
    out2 = fillet_path([(0, 0), (0, 10), (10, 10)], radius=15, step=1.0)
    assert min(math.hypot(x, y - 10) for x, y in out2) < 5


def test_route_waypoints_latlon():
    g = make_airport()
    wp = g.route_waypoints([0, 1, 2, 5, 6], radius_m=15, step_m=2.0)
    assert distance_m(*wp[0], *g.nodes[0].latlon) < 0.1
    assert distance_m(*wp[-1], *g.nodes[6].latlon) < 0.1
    assert len(wp) > 100


# ------------------------------------------------------------------ facility decode
def _pkt(typ, payload, idx=0):
    hdr = struct.pack("<3I", 40 + len(payload), 1, fac.MSG_FACILITY_DATA) + \
        struct.pack("<7I", fac._REQ_ID, 1, 0, typ, 1, idx, 10)
    return hdr + payload


def test_decode_records():
    ap = struct.pack("<9s3s4x3d5i4x", b"LSZH", b"LS", 47.45, 8.55, 432.0, 120, 20, 130, 12, 3)
    a = fac.decode_facility_record(0, ap)
    assert a["ident"] == "LSZH" and a["lat"] == 47.45 and a["n_taxi_points"] == 120 and a["n_runways"] == 3
    # packed layout (no padding) is auto-detected too
    ap2 = struct.pack("<9s3s3d5i", b"LSZH", b"LS", 47.45, 8.55, 432.0, 1, 2, 3, 4, 5)
    assert fac.decode_facility_record(0, ap2)["n_runways"] == 5
    tp = fac.decode_facility_record(14, struct.pack("<2i2f", 2, 1, 12.5, -40.0))
    assert tp["ptype"] == 2 and tp["bias_x"] == 12.5 and tp["bias_z"] == -40.0
    pk = fac.decode_facility_record(15, struct.pack("<4iIi4f", 4, 1, 12, 0, 7, 0, 90.0, 20.0, 1.0, 2.0))
    assert pk["number"] == 7 and pk["heading"] == 90.0 and pk["bias_z"] == 2.0
    path = fac.decode_facility_record(16, struct.pack("<i3fI2i4i2i2iI", 1, 23.0, 11.0, 12.0, 5, 0, 0,
                                                      0, 0, 0, 0, 0, 0, 4, 9, 3))
    assert path["width"] == 23.0 and path["start"] == 4 and path["end"] == 9 and path["name_index"] == 3
    nm = fac.decode_facility_record(17, b"A\0" + b"\0" * 30)
    assert nm["name"] == "A"
    rw = fac.decode_facility_record(1, struct.pack("<3d3f4i4b2fi2fi", 47.0, 8.0, 100.0, 90.0, 3000.0, 45.0,
                                                   9, 0, 27, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0))
    assert rw["length_m"] == 3000.0 and rw["primary_number"] == 9 and rw["secondary_number"] == 27
    with pytest.raises(fac.FacilityDecodeError):
        fac.decode_facility_record(14, b"\0" * 8)


def test_packet_prefix_is_40_bytes():
    hdr, payload = fac.parse_facility_packet(_pkt(14, struct.pack("<2i2f", 1, 0, 1.0, 2.0), idx=5))
    assert hdr["type"] == 14 and hdr["item_index"] == 5 and len(payload) == 16
    assert fac.decode_facility_record(14, payload)["bias_z"] == 2.0


def test_collect_and_build_graph():
    col = fac.FacilityCollector()
    col.add(0, struct.pack("<9s3s4x3d5i4x", b"TEST", b"LS", LAT0, LON0, 400.0, 3, 1, 3, 2, 1), 0)
    # points: (0,0) (0,100) (100,100 hold)
    for i, (x, z, t) in enumerate([(0, 0, 1), (0, 100, 1), (100, 100, 2)]):
        col.add(14, struct.pack("<2i2f", t, 0, x, z), i)
    col.add(15, struct.pack("<4iIi4f", 4, 1, 12, 0, 1, 0, 90.0, 20.0, -30.0, 0.0), 0)
    col.add(17, b"A".ljust(32, b"\0"), 0)
    col.add(17, b"B".ljust(32, b"\0"), 1)
    for i, (s, e, nmi) in enumerate([(0, 1, 0), (1, 2, 1)]):
        col.add(16, struct.pack("<i3fI2i4i2i2iI", 1, 20.0, 10.0, 10.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, s, e, nmi), i)
    col.add(16, struct.pack("<i3fI2i4i2i2iI", 3, 10.0, 5.0, 5.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0), 2)
    col.add(1, struct.pack("<3d3f4i4b2fi2fi", LAT0, LON0 + 0.003, 400.0, 90.0, 800.0, 30.0,
                           9, 0, 27, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0), 0)
    assert col.complete() and not col.errors
    g = fac.build_graph(col.result())
    r = g.route(0, 2)
    assert r == [0, 1, 2]
    assert g.nodes[1].lat > g.nodes[0].lat and g.nodes[2].lon > g.nodes[1].lon   # z north, x east
    assert g.edges[0].name == "A"
    assert g.route_to_parking(2)[-1] == 3
    assert "09" in g.runways and "27" in g.runways and g.runway_holds["09"] == [2]


def test_cache_fallback(tmp_path):
    assert fac.load_cached("ZZZZ", str(tmp_path)) is None
    fac.save_cached(make_airport(), str(tmp_path))
    assert fac.load_cached("test", str(tmp_path)).route(0, 6)


# ------------------------------------------------------------------ closed-loop taxi
class Bike:
    """Kinematic bicycle; position = rear axle... reported at the CG-ish rear point."""

    def __init__(self, e, n, hdg, wheelbase=3.0, nw_max=60.0):
        self.e, self.n, self.h, self.v = e, n, hdg, 0.0
        self.L, self.nw, self.delta = wheelbase, nw_max, 0.0
        self.thr = self.brk = 0.0
        self.r = 0.0

    def step(self, c, dt):
        if c.steering is not None:
            self.delta = clamp_(c.steering, -1, 1) * self.nw
        if c.throttle is not None:
            self.thr = c.throttle
        if c.brake_left is not None:
            self.brk = c.brake_left
        a = 3.0 * self.thr - 0.1 * self.v - (0.25 if self.v > 0.01 else 0.0) - 4.0 * self.brk
        if self.v <= 0.0 and a < 0:
            a = 0.0
        if c.parking_brake:
            self.v = 0.0
            a = 0.0
        self.v = max(0.0, self.v + a * dt)
        self.r = math.degrees(self.v / self.L * math.tan(math.radians(self.delta)))
        self.h = (self.h + self.r * dt) % 360.0
        self.e += self.v * math.sin(math.radians(self.h)) * dt
        self.n += self.v * math.cos(math.radians(self.h)) * dt

    def state(self, t):
        lat, lon = from_local(LAT0, LON0, self.e, self.n)
        return State(t=t, lat=lat, lon=lon, heading_true=self.h, gs_kt=self.v / KT_TO_MS, r_rate=self.r)


def clamp_(x, lo, hi):
    return max(lo, min(hi, x))


def run_route(ac, wps, hold_short=None, t_max=400.0, dt=0.1, release_at=None):
    ctl = TaxiController(ac)
    ctl.set_route(wps, hold_short=hold_short)
    sim = Bike(0, 0, 0.0, wheelbase=ac.extra.get("wheelbase_m", 3.0))
    e0, n0 = to_local(LAT0, LON0, *wps[0])
    sim.e, sim.n = e0, n0
    from math import atan2, degrees
    e1, n1 = to_local(LAT0, LON0, *wps[1])
    sim.h = degrees(atan2(e1 - e0, n1 - n0)) % 360
    max_xtk = max_v = 0.0
    held_seen = False
    t = 0.0
    while t < t_max and not ctl.done:
        st = sim.state(t)
        c = ctl.update(st, dt)
        sim.step(c, dt)
        s = ctl.status()
        max_xtk = max(max_xtk, abs(s.xtk_m))
        max_v = max(max_v, st.gs_kt)
        if s.held and not ctl.done:
            held_seen = True
            if release_at is not None:
                ctl.release_hold()
        t += dt
    return ctl, sim, max_xtk, max_v, held_seen, t


def l_route(radius=15.0):
    pts = [ll(0, 0), ll(0, 200), ll(150, 200)]
    return fillet_latlon(pts, radius, 2.0)


def test_taxi_follows_l_route_and_stops():
    ac = Aircraft(name="t", title_match=[], v_taxi_kt=10.0)
    wps = l_route()
    ctl, sim, max_xtk, max_v, _, t = run_route(ac, wps)
    assert ctl.done, f"not done after {t}s"
    assert max_xtk < 3.0
    assert max_v <= ac.v_taxi_kt * 1.05
    end_e, end_n = to_local(LAT0, LON0, *wps[-1])
    assert math.hypot(sim.e - end_e, sim.n - end_n) < 5.0
    assert sim.v < 0.2


def test_taxi_hold_short_and_release():
    ac = Aircraft(name="t", title_match=[], v_taxi_kt=10.0)
    wps = l_route()
    ctl = TaxiController(ac)
    ctl.set_route(wps, hold_short=[len(wps) // 3])
    sim = Bike(0, 0, 0.0)
    held_at = None
    for k in range(6000):
        c = ctl.update(sim.state(k * 0.1), 0.1)
        sim.step(c, 0.1)
        if ctl.status().held and held_at is None:
            held_at = (sim.e, sim.n)
            break
    assert held_at is not None
    hs = to_local(LAT0, LON0, *wps[len(wps) // 3])
    assert math.hypot(held_at[0] - hs[0], held_at[1] - hs[1]) < 5.0
    ctl.release_hold()
    for k in range(6000):
        sim.step(ctl.update(sim.state(k * 0.1), 0.1), 0.1)
        if ctl.done:
            break
    assert ctl.done


def test_large_aircraft_profile_wide_turns():
    ac = Aircraft(name="big", title_match=[], v_taxi_kt=15.0,
                  extra=dict(wheelbase_m=20.0, turn_radius_m=40.0, nose_wheel_max_deg=65.0,
                             nose_offset_m=0.0))
    wps = fillet_latlon([ll(0, 0), ll(0, 400), ll(300, 400)], ac.extra["turn_radius_m"], 2.0)
    ctl, sim, max_xtk, max_v, _, t = run_route(ac, wps, t_max=600)
    assert ctl.done
    assert max_xtk < 6.0
    assert max_v <= ac.v_taxi_kt * 1.05


def test_stop_hold_command():
    ac = Aircraft(name="t", title_match=[], v_taxi_kt=10.0)
    ctl = TaxiController(ac)
    ctl.set_route(l_route())
    sim = Bike(0, 0, 0.0)
    for k in range(300):
        sim.step(ctl.update(sim.state(k * 0.1), 0.1), 0.1)
    assert sim.v > 1.0
    ctl.stop_hold()
    for k in range(300):
        sim.step(ctl.update(sim.state(k * 0.1), 0.1), 0.1)
    assert sim.v < 0.1 and not ctl.done
    ctl.resume()
    for k in range(200):
        sim.step(ctl.update(sim.state(k * 0.1), 0.1), 0.1)
    assert sim.v > 0.5
