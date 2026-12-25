"""The game's hold-short marker and ATC TAXIPATH DISTANCE choose the hold (synthetic airport + image)."""
from types import SimpleNamespace

import pytest

from mfs_pilot import geo
from mfs_pilot.nav.taxi_graph import TaxiGraph
from mfs_pilot.ui.arrows import GameRouteGuide, parse_marker, read_marker

LAT, LON = 39.0, -108.0


def at(east, north):
    return geo.offset(*geo.offset(LAT, LON, 90.0, east), 0.0, north)


def airport():
    """Runway 27 along north=0 (threshold east), parallel taxiway 100 m south, connectors at the
    threshold (node 2/hold 12) and 900 m further west (node 1/hold 11). Start at node 0, further west."""
    g = TaxiGraph("TEST", LAT, LON)
    xy = {0: (-1100, -100), 1: (-900, -100), 2: (0, -100), 11: (-900, -60), 12: (0, -60),
          21: (-900, 0), 22: (0, 0), 30: (-1900, 0)}
    for i, p in xy.items():
        g.add_node(*at(*p), node_id=i, ptype=2 if i in (11, 12) else 1)
    for a, b in ((0, 1), (1, 2), (1, 11), (11, 21), (2, 12), (12, 22)):
        g.add_edge(a, b, "A")
    for a, b in ((22, 21), (21, 30)):
        g.add_edge(a, b, "RW27", 40.0, "runway")
    g.add_runway("27", *at(0, 0), heading=270.0, length_m=1900.0, width_m=40.0)
    g.finalize()
    return g


def state(east, north, hdg=90.0):
    la, lo = at(east, north)
    return SimpleNamespace(lat=la, lon=lo, heading_true=hdg, gs_kt=5.0)


def guide(g, reading, sim=None):
    t = [0.0]

    def clock():
        t[0] += 5.0
        return t[0]

    return GameRouteGuide(g, sim, reader=lambda: reading, clock=clock, threaded=False)


def dist_to(g, st, node):
    return geo.distance_m(st.lat, st.lon, *g.nodes[node].latlon)


@pytest.mark.parametrize("text,m", [("Hold Short 0,03 NM", 55.56), ("HoldShort0.12NM", 222.24),
                                    ("Id Short 0,03 NM", 55.56)])
def test_parse_marker(text, m):
    assert parse_marker(text) == pytest.approx(m)


@pytest.mark.parametrize("text", ["Stop before holdshort line", "Runway 34 0,04 NM", "",
                                  "Hold Short 0,03 NM Hold Short 0,50 NM"])
def test_parse_marker_rejects(text):
    assert parse_marker(text) is None


def test_graph_default_is_full_length():
    g = airport()
    assert g.route_to_runway(0, "27")[-1] == 12


def test_marker_picks_intersection_hold_after_two_readings():
    g, st = airport(), state(-940, -100)
    q = guide(g, dist_to(g, st, 11))
    assert q.update(st, "27") is False
    assert q.update(st, "27") is True
    assert g.preferred_holds == {"27": 11}
    route = g.route_to_runway(0, "27")
    assert route == [0, 1, 11, 21, 22]          # through the game's hold, back-taxi to the threshold
    q.reset()
    assert g.route_to_runway(0, "27")[-1] == 12


def test_unclear_or_missing_marker_keeps_graph_route():
    g, st = airport(), state(-940, -100)
    for reading in (None, 5000.0, 400.0):
        q = guide(g, reading)
        assert not any(q.update(st, "27") for _ in range(4))
    assert g.preferred_holds == {}


def test_never_turns_round_for_a_hold_behind():
    g, st = airport(), state(-500, -100)          # already past the connector, heading away
    q = guide(g, dist_to(g, st, 11))
    assert not any(q.update(st, "27") for _ in range(4))


def test_taxipath_distance_vetoes_a_marker_choice():
    g, st = airport(), state(-940, -100)
    sim = SimpleNamespace(read_var=lambda n, u: 1.0 if n == "ATC CLEARED TAXI" else 300.0)
    q = guide(g, dist_to(g, st, 11), sim)
    assert not any(q.update(st, "27") for _ in range(4))


def test_read_marker_from_picture():
    np = pytest.importorskip("numpy")
    Image = pytest.importorskip("PIL.Image")
    from PIL import ImageDraw, ImageFont

    from mfs_pilot.ui.ocr import OcrEngine
    engine = OcrEngine()
    if not engine.available:
        pytest.skip("no OCR backend")
    im = Image.new("RGB", (1280, 720), (90, 110, 80))
    d = ImageDraw.Draw(im)
    d.rectangle((500, 250, 760, 290), fill=(20, 30, 45))
    d.text((512, 255), "Hold Short 0,03 NM", fill=(255, 255, 255), font=ImageFont.load_default(26))
    assert read_marker(np.asarray(im)[:, :, ::-1].copy(), engine) == pytest.approx(55.56)
