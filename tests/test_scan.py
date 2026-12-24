"""Offline tests for mfs_pilot.scan (FakeSim + sample .pln XML)."""
import os
import time

import pytest

from mfs_pilot import scan as S
from mfs_pilot.sim.fake import FakeSim

PLN = """<?xml version="1.0" encoding="UTF-8"?>
<SimBase.Document Type="AceXML" version="1,0">
    <Descr>AceXML Document</Descr>
    <FlightPlan.FlightPlan>
        <Title>LSZH to LSZR</Title>
        <FPType>VFR</FPType>
        <RouteType>Direct</RouteType>
        <CruisingAlt>4500.000</CruisingAlt>
        <DepartureID>LSZH</DepartureID>
        <DepartureLLA>N47&#176; 27' 52.00",E8&#176; 32' 57.00",+001416.00</DepartureLLA>
        <DestinationID>LSZR</DestinationID>
        <DestinationLLA>N47&#176; 29' 3.00",E9&#176; 33' 39.00",+001300.00</DestinationLLA>
        <Descr>LSZH, LSZR</Descr>
        <DepartureName>Zurich</DepartureName>
        <DestinationName>St Gallen Altenrhein</DestinationName>
        <AppVersion><AppVersionMajor>11</AppVersionMajor><AppVersionBuild>282174</AppVersionBuild></AppVersion>
        <ATCWaypoint id="LSZH">
            <ATCWaypointType>Airport</ATCWaypointType>
            <WorldPosition>N47&#176; 27' 52.00",E8&#176; 32' 57.00",+001416.00</WorldPosition>
            <RunwayNumberFP>14</RunwayNumberFP>
            <RunwayDesignatorFP>NONE</RunwayDesignatorFP>
            <ICAO><ICAOIdent>LSZH</ICAOIdent></ICAO>
        </ATCWaypoint>
        <ATCWaypoint id="RILAX">
            <ATCWaypointType>Intersection</ATCWaypointType>
            <WorldPosition>N47&#176; 40' 0.00",E9&#176; 0' 0.00",+004500.00</WorldPosition>
            <ATCAirway>UL856</ATCAirway>
            <ICAO><ICAOIdent>RILAX</ICAOIdent></ICAO>
        </ATCWaypoint>
        <ATCWaypoint id="LSZR">
            <ATCWaypointType>Airport</ATCWaypointType>
            <WorldPosition>N47&#176; 29' 3.00",E9&#176; 33' 39.00",+001300.00</WorldPosition>
            <ApproachTypeFP>ILS</ApproachTypeFP>
            <RunwayNumberFP>10</RunwayNumberFP>
            <RunwayDesignatorFP>NONE</RunwayDesignatorFP>
            <ICAO><ICAOIdent>LSZR</ICAOIdent></ICAO>
        </ATCWaypoint>
    </FlightPlan.FlightPlan>
</SimBase.Document>
"""


class FakeReader:
    def __init__(self):
        self.calls = []

    def read_airport(self, icao, timeout_s=30.0):
        self.calls.append(icao)
        lat, lon, num = {"LSZH": (47.4647, 8.5492, 14), "LSZR": (47.4850, 9.5607, 10)}[icao]
        return {"airport": {"ident": icao, "lat": lat, "lon": lon},
                "runways": [dict(lat=lat, lon=lon, alt_m=400.0, heading=num * 10.0, length_m=2500.0,
                                 width_m=45.0, primary_number=num, primary_designator=0,
                                 secondary_number=num + 18, secondary_designator=0)]}


def _write_pln(tmp_path, text=PLN, name="plan.pln"):
    p = tmp_path / name
    p.write_text(text, encoding="utf-8")
    return p


def _sim(lat=47.4647, lon=8.5492):
    sim = FakeSim(lat, lon, 140.0, aircraft="c172", wind_kt=8, wind_from_deg=100)
    return sim


# ----------------------------------------------------------------------- pure parsers
def test_parse_lla():
    lat, lon, alt = S.parse_lla("N47\u00b0 1' 3.00\",E8\u00b0 3' 4.00\",+000500.00")
    assert lat == pytest.approx(47 + 1 / 60 + 3 / 3600)
    assert lon == pytest.approx(8 + 3 / 60 + 4 / 3600)
    assert alt == 500.0
    lat, lon, alt = S.parse_lla("S33\u00b0 56' 0.00\",W70\u00b0 0' 0.00\",-000010.00")
    assert lat < 0 and lon < 0 and alt == -10.0
    assert S.parse_lla("") is None and S.parse_lla("garbage") is None
    # broken degree sign (encoding damage) still parses
    assert S.parse_lla("N47? 30' 0.00\",E8? 0' 0.00\",+000000.00")[0] == pytest.approx(47.5)


def test_parse_pln():
    d = S.parse_pln(PLN)
    assert d["departure_id"] == "LSZH" and d["destination_id"] == "LSZR"
    assert d["cruise_alt_ft"] == 4500.0
    assert d["dep_runway"] == "14" and d["arr_runway"] == "10"
    assert d["approach_type"] == "ILS"
    assert [w["id"] for w in d["waypoints"]] == ["LSZH", "RILAX", "LSZR"]
    assert d["waypoints"][1]["alt_ft"] == 4500.0 and d["waypoints"][1]["airway"] == "UL856"
    assert d["departure_lla"][0] == pytest.approx(47.4644, abs=1e-3)


def test_parse_pln_runway_designator_and_junk():
    d = S.parse_pln(PLN.replace("<RunwayNumberFP>14</RunwayNumberFP>\n            <RunwayDesignatorFP>NONE",
                                "<RunwayNumberFP>14</RunwayNumberFP>\n            <RunwayDesignatorFP>LEFT"))
    assert d["dep_runway"] == "14L"
    assert S.parse_pln("") is None and S.parse_pln("not xml at all") is None
    assert S.parse_pln("\ufeff  junk" + PLN)["destination_id"] == "LSZR"
    assert S.parse_pln(PLN.replace("St Gallen Altenrhein", "A & B"))["destination_name"] == "A & B"


def test_find_plan_files_newest_first(tmp_path):
    a = _write_pln(tmp_path, name="a.pln")
    b = _write_pln(tmp_path, name="b.pln")
    os.utime(a, (time.time() - 100, time.time() - 100))
    (tmp_path / "ignore.txt").write_text("x")
    files = S.find_plan_files([tmp_path])
    assert [p.name for p in files] == ["b.pln", "a.pln"]


# ----------------------------------------------------------------------- full scan
def test_scan_pln_with_facility_reader(tmp_path):
    p = _write_pln(tmp_path)
    reader = FakeReader()
    r = S.scan_loaded_flight(_sim(), reader, str(tmp_path / "ap"), plan_files=[p])
    assert r.found and r.plan.origin == "LSZH" and r.plan.destination == "LSZR"
    assert r.plan.dep_runway.ident == "14" and r.plan.arr_runway.ident == "10"
    assert r.plan.cruise_alt_ft == 4500.0
    assert [w.name for w in r.plan.waypoints] == ["RILAX"]
    assert r.summary["source"] == "pln" and r.summary["distance_nm"] > 40
    assert r.summary["dep_runway"] == "14" and r.summary["wind"].startswith("100/8")
    assert r.summary["waypoints"][0]["name"] == "RILAX"
    assert r.aircraft is not None and r.fuel_gal > 0
    assert not any("ungefaehr" in x for x in r.problems)     # real runway data -> no approximation
    assert sorted(reader.calls) == ["LSZH", "LSZR"]
    # second scan uses the on-disk airport cache, no reader calls
    reader2 = FakeReader()
    r2 = S.scan_loaded_flight(_sim(), reader2, str(tmp_path / "ap"), plan_files=[p])
    assert r2.found and reader2.calls == []


def test_scan_without_facility_data_marks_runways_approximate(tmp_path):
    p = _write_pln(tmp_path)
    r = S.scan_loaded_flight(_sim(), None, str(tmp_path / "ap"), plan_files=[p])
    assert r.found
    assert r.plan.dep_runway.ident == "14" and r.plan.dep_runway.heading_true == 140.0
    assert any("ungefaehr" in x for x in r.problems)


def test_scan_gps_confirms_pln(tmp_path):
    p = _write_pln(tmp_path)
    sim = _sim()
    sim.scan_data = {"GPS IS ACTIVE FLIGHT PLAN": 1, "GPS FLIGHT PLAN WP COUNT": 3,
                     "GPS FLIGHT PLAN WP INDEX": 1, "GPS WP NEXT ID": "RILAX", "GPS WP PREV ID": "LSZH",
                     "GPS WP NEXT LAT": 47.667, "GPS WP NEXT LON": 9.0}
    r = S.scan_loaded_flight(sim, FakeReader(), str(tmp_path / "ap"), plan_files=[p])
    assert r.found and r.summary["source"] == "gps+pln"


def test_scan_gps_mismatch_warns(tmp_path):
    p = _write_pln(tmp_path)
    sim = _sim()
    sim.scan_data = {"GPS IS ACTIVE FLIGHT PLAN": 1, "GPS FLIGHT PLAN WP COUNT": 2, "GPS WP NEXT ID": "EDDM"}
    r = S.scan_loaded_flight(sim, FakeReader(), str(tmp_path / "ap"), plan_files=[p])
    assert r.summary["source"] == "pln" and any("weicht" in x for x in r.problems)


def test_scan_gps_only(tmp_path):
    sim = _sim()
    sim.scan_data = {"GPS IS ACTIVE FLIGHT PLAN": 1, "GPS FLIGHT PLAN WP COUNT": 2, "GPS FLIGHT PLAN WP INDEX": 1,
                     "GPS WP PREV ID": "LSZH", "GPS WP PREV LAT": 47.4647, "GPS WP PREV LON": 8.5492,
                     "GPS WP NEXT ID": "LSZR", "GPS WP NEXT LAT": 47.485, "GPS WP NEXT LON": 9.5607}
    r = S.scan_loaded_flight(sim, FakeReader(), str(tmp_path / "ap"), plan_files=[])
    assert r.found and r.summary["source"] == "gps"
    assert (r.plan.origin, r.plan.destination) == ("LSZH", "LSZR")
    assert any("Wegpunkt" in x for x in r.problems)


def test_scan_nothing_found(tmp_path):
    r = S.scan_loaded_flight(_sim(), None, str(tmp_path / "ap"), plan_files=[])
    assert not r.found and r.plan is None and r.problems
    assert r.summary["source"] == "none"


def test_scan_position_mismatch_and_stale_plan(tmp_path):
    p = _write_pln(tmp_path)
    r = S.scan_loaded_flight(_sim(lat=40.0, lon=-100.0), FakeReader(), str(tmp_path / "ap"), plan_files=[p])
    assert r.found
    assert any("Naehe des Flugzeugs" in x for x in r.problems)
    assert any("entfernt" in x for x in r.problems)


def test_scan_never_raises():
    class Broken:
        def read(self):
            raise RuntimeError("boom")

        def read_var(self, *a):
            raise RuntimeError("boom")

    r = S.scan_loaded_flight(Broken(), None, None, plan_files=[])
    assert isinstance(r, S.ScanResult) and not r.found
    r = S.scan_loaded_flight(None, plan_files=[])   # never read the real plan folders of this PC
    assert isinstance(r, S.ScanResult) and not r.found


def test_summary_is_json_friendly(tmp_path):
    import json
    p = _write_pln(tmp_path)
    r = S.scan_loaded_flight(_sim(), FakeReader(), str(tmp_path / "ap"), plan_files=[p])
    json.dumps(r.summary)
    for k in ("aircraft", "origin", "destination", "waypoints", "distance_nm", "cruise_alt_ft",
              "dep_runway", "arr_runway", "wind", "fuel", "source"):
        assert k in r.summary


# ----------------------------------------------------------------------- airborne without a plan
def _cache_airports(root):
    from mfs_pilot.nav import facility
    for icao in ("LSZH", "LSZR"):
        g = facility.build_graph(FakeReader().read_airport(icao))
        g.icao = icao
        facility.save_cached(g, str(root))


def _scan_no_plan(sim, root, **kw):
    kw.setdefault("plan_files", [])
    return S.scan_loaded_flight(sim, airports_dir=str(root), **kw)


def _air(lat=47.45, lon=9.35, alt_ft=4000.0, heading=80.0):
    return FakeSim.airborne(lat, lon, alt_ft, heading, 100.0, ground_elev_ft=1300.0, aircraft="c172")


def test_airborne_without_plan_goes_to_nearest_airport(tmp_path):
    _cache_airports(tmp_path)
    res = _scan_no_plan(_air(), tmp_path)
    assert res.found and res.plan.destination == "LSZR"
    assert res.summary["source"] == "nearest" and res.summary["found"]
    assert "Kein Flugplan: ich fliege LSZR an und lande dort." in res.problems
    assert res.plan.cruise_alt_ft == pytest.approx(4000.0, abs=100.0)


def test_airborne_ignores_plan_file_of_another_flight(tmp_path):
    _cache_airports(tmp_path)
    res = _scan_no_plan(_air(lat=45.0, lon=5.0), tmp_path, plan_files=[_write_pln(tmp_path)])
    assert res.summary["source"] == "nearest"


def test_airborne_keeps_matching_plan_file(tmp_path):
    _cache_airports(tmp_path)
    res = _scan_no_plan(_air(lat=47.62, lon=8.95), tmp_path, plan_files=[_write_pln(tmp_path)])
    assert res.found and res.summary["source"] == "pln" and res.plan.destination == "LSZR"


def test_on_ground_without_plan_stays_unchanged(tmp_path):
    _cache_airports(tmp_path)
    res = _scan_no_plan(_sim(), tmp_path)
    assert not res.found and res.plan is None
    assert any("Kein Flug im Sim erkannt" in p for p in res.problems)


def test_airborne_without_any_airport_data(tmp_path):
    res = _scan_no_plan(_air(), tmp_path)
    assert not res.found and any("kein Flughafen" in p for p in res.problems)


@pytest.mark.parametrize("lat,lon,alt_ft,heading", [
    (47.45, 9.35, 4000.0, 80.0),     # 9 NM out, roughly lined up
    (47.50, 9.75, 4500.0, 90.0),     # past the field, flying away
    (47.485, 9.52, 5000.0, 260.0),   # high and close
])
def test_pilot_takes_over_and_lands_without_plan(tmp_path, lat, lon, alt_ft, heading):
    from mfs_pilot import logbook
    from mfs_pilot.pilot import Phase, Pilot
    _cache_airports(tmp_path)
    sim = _air(lat, lon, alt_ft, heading)
    res = _scan_no_plan(sim, tmp_path)
    rw = res.plan.arr_runway
    sim.add_runway(rw)
    sim.set_ils(rw)
    pilot = Pilot(sim, res.aircraft, res.plan, atc=None, atc_async=False, taxi_in=False,
                  logger=logbook.Logbook(enabled=False))
    for _ in range(200000):
        pilot.step()
        if pilot.phase in (Phase.DONE, Phase.ABORT, Phase.SHUTDOWN) or sim.crashed:
            break
    st = sim.read()
    assert not sim.crashed and pilot.phase != Phase.ABORT, pilot.phase
    assert st.on_ground and st.gs_kt < 40.0, (pilot.phase, st.alt_agl_ft, st.gs_kt)
    assert S.geo.distance_m(st.lat, st.lon, rw.threshold_lat, rw.threshold_lon) < rw.length_m + 200.0
