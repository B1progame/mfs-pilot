"""Forced landing: candidate choice, ATC radio, and a divert in cruise on the fake simulator."""
import pathlib
import struct
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from mfs_pilot import divert as dv
from mfs_pilot import geo, logbook
from mfs_pilot.atc.menu import AtcOption
from mfs_pilot.cli import build_demo, make_demo_airport
from mfs_pilot.pilot import MenuAtc, Pilot, RatePolicy
from mfs_pilot.types import Phase


def _end(ident, heading, length, surface=None, lat=47.0, lon=8.0):
    r = dict(ident=ident, lat=lat, lon=lon, heading=heading, length_m=length, width_m=30.0)
    if surface is not None:
        r["surface"] = surface
    return r


def test_pick_runway_length_surface_wind():
    ends = [_end("09", 90, 1500, 1), _end("27", 270, 1500, 1), _end("18", 180, 900, 4),
            _end("36", 360, 900, 4), _end("05", 50, 300, 4)]
    c = dv.pick_runway("X", ends, 600.0, (350.0, 12.0), 47.0, 8.0, 0.0)
    assert c.runway.ident == "36" and c.paved and not c.too_short        # paved, into the wind
    c = dv.pick_runway("X", ends, 1200.0, (260.0, 12.0), 47.0, 8.0, 0.0)
    assert c.runway.ident == "27"                                        # only the grass one is long enough
    assert dv.pick_runway("X", ends[-1:], 600.0, None, 47.0, 8.0, 0.0).too_short
    assert dv.pick_runway("X", [_end("09", 90, 3000, 2)], 600.0, None, 47.0, 8.0, 0.0) is None   # water


def test_rank_prefers_long_enough_and_paved():
    def c(icao, d, length, paved, short=False):
        return dv.Candidate(icao, None, d, length, paved, 0.0, short)
    assert [x.icao for x in dv.rank([c("GRASS", 5, 900, False), c("HARD", 9, 900, True),
                                     c("SHORT", 1, 200, True, True)])] == ["HARD", "GRASS"]
    assert dv.rank([c("A", 1, 200, True, True), c("B", 3, 400, True, True)])[0].icao == "B"


def test_parse_airport_list():
    entries = b"".join(struct.pack("<9s3s3d", i, b"ED", la, 11.0, 300.0) for i, la in ((b"EDQC", 50.2), (b"EDDN", 49.5)))
    head = struct.pack("<3I4I", 28 + len(entries), 1, dv.MSG_AIRPORT_LIST, 1, 2, 0, 1)
    number, out_of, got = dv.parse_airport_list(head + entries)
    assert (number, out_of) == (0, 1) and [g[0] for g in got] == ["EDQC", "EDDN"] and got[1][1] == 49.5


class _Menu:
    """Scripted ATC window."""
    def __init__(self, *screens):
        self.screens = [[AtcOption(i + 1, t) for i, t in enumerate(s)] for s in screens]
        self.chosen, self.i = [], 0

    def open(self):
        self.i = 0

    def close(self):
        pass

    def wait_for_menu(self):
        return self.screens[0] if self.screens else []

    def wait_for_menu_change(self, timeout=8.0):
        self.i += 1
        return self.screens[self.i] if self.i < len(self.screens) else None

    def choose(self, idx):
        self.chosen.append(self.screens[self.i][idx - 1].text)


def test_radio_nearest_airport_menu_german():
    m = _Menu(["Funkfrequenz", "Nächstgelegener Flughafen"], ["DEMA Alpha", "DEMC Charlie"],
              ["Landeerlaubnis anfordern"], ["Bestätigen"])
    seen = []
    status, _ = MenuAtc(m).ask_divert("DEMC", False, seen.append)
    assert status == "approved" and len(seen) == 4
    assert m.chosen == ["Nächstgelegener Flughafen", "DEMC Charlie", "Landeerlaubnis anfordern", "Bestätigen"]


def test_radio_refused_silent_and_not_listed():
    m = _Menu(["Request landing"])
    assert MenuAtc(m, text_reader=lambda: "Unable, runway closed").ask_divert("DEMC", False, print)[0] == "refused"
    assert MenuAtc(_Menu()).ask_divert("DEMC", False, print)[0] == "no_answer"
    assert MenuAtc(_Menu(["Say again"])).ask_divert("DEMC", False, print)[0] == "no_option"
    m = _Menu(["Nearest airport"], ["DEMA Alpha"])
    assert MenuAtc(m).ask_divert("DEMC", False, print)[0] == "not_listed"


class _Radio:
    """ATC that answers per airport."""
    def __init__(self, answers):
        self.answers, self.asked = answers, []

    def request(self, goal, pilot):
        return None

    def ask_divert(self, icao, emergency, note):
        self.asked.append(icao)
        note([AtcOption(1, "Request landing")])
        return self.answers.get(icao, "no_answer"), None


def _setup(tmp_path, atc, **kw):
    sim, ac, plan, dg, ag = build_demo("c172", wind_kt=6.0, seed=3)
    la, lo = geo.offset(47.0, 8.0, 120.0, 11.0 * 1852.0)          # off the planned route
    third, rw09, rw27 = make_demo_airport("DEMC", la, lo)
    for rw in (rw09, rw27):
        rw.elevation_ft = 300.0
        sim.add_runway(rw)
    root = str(tmp_path / "airports")
    for g in (dg, third, ag):
        g.save(str(pathlib.Path(root) / (g.icao + ".json")))
    pilot = Pilot(sim, ac, plan, taxi_graph=dg, arr_graph=ag, atc=atc, atc_async=False,
                  airports=dv.AirportSource(root), logger=logbook.Logbook(tmp_path, name="divert"), **kw)
    return sim, pilot, third


def _fly_to_cruise(pilot):
    for _ in range(60000):
        pilot.step()
        if pilot.phase == Phase.CRUISE and pilot._phase_t > 30.0:
            return
    raise AssertionError(pilot.phase)


def test_divert_in_cruise_lands_at_the_other_airport(tmp_path):
    atc = _Radio({"DEMC": "approved"})
    sim, pilot, third = _setup(tmp_path, atc, rate_policy=RatePolicy(max_rate=4.0))
    _fly_to_cruise(pilot)
    assert pilot.request_divert()
    assert not pilot.request_divert()                  # one at a time
    pilot.step()
    pilot.step()
    assert pilot.diverting and pilot.plan.destination == "DEMC", pilot.divert_result
    rates = set()
    for _ in range(200000):
        pilot.step()
        rates.add(pilot.state.sim_rate)
        if pilot.phase in (Phase.DONE, Phase.ABORT):
            break
    s = pilot.summary()
    assert s.phase == Phase.DONE and not s.crashed, s.reason
    assert rates == {1.0}
    st = sim.read()
    assert geo.distance_m(st.lat, st.lon, third.ref[0], third.ref[1]) < 2500.0
    assert st.gs_kt < 1.0 and not st.engine_running
    assert pilot.divert_result["radio"] == "approved" and atc.asked == ["DEMA", "DEMC"]   # DEMA is nearer, silent


def test_divert_with_silent_radio_lands_anyway(tmp_path):
    sim, pilot, _ = _setup(tmp_path, None)
    _fly_to_cruise(pilot)
    pilot.request_divert()
    s = pilot.run(max_wall_s=200.0)
    assert s.phase == Phase.DONE and not s.crashed, s.reason
    st = sim.read()
    assert geo.distance_m(st.lat, st.lon, 47.0, 8.0) < 2500.0              # the nearest: back to DEMA
    assert pilot.divert_result["icao"] == "DEMA" and pilot.divert_result["radio"] == "no_answer"


def test_divert_on_the_ground_is_refused(tmp_path):
    sim, pilot, _ = _setup(tmp_path, None)
    pilot.step()
    pilot.request_divert()
    pilot.step()
    assert not pilot.diverting and pilot.plan.destination == "DEMB"
