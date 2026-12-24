"""Records golden results of the Python navigation code, for rust/core/tests/nav.rs.

Run from mfs-pilot: python -B rust/core/tests/data/gen_nav_traces.py . rust/core/tests/data/nav_traces.json
No simulator is contacted. The airports here are made up; for the cached ones in profiles/airports
(game data, not in git) only results are recorded, together with a hash of the file."""
import json, math, random, struct, sys, tempfile
from dataclasses import asdict
from pathlib import Path

root = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(root))
from mfs_pilot import divert, geo
from mfs_pilot.nav import facility as fc
from mfs_pilot.nav.taxi_graph import TaxiGraph, fillet_path, parse_taxi_clearance
from mfs_pilot.types import Aircraft, Runway

rng = random.Random(6)


def fnv(data):
    h = 0xcbf29ce484222325
    for b in data:
        h = ((h ^ b) * 0x100000001b3) & 0xffffffffffffffff
    return f"{h:016x}"


def packet(type_id, payload, index=0, size=None):
    head = struct.pack("<3I7I", size if size is not None else 40 + len(payload), 1, 28, 5, 1, 0, type_id, 1, index, 9)
    return head + payload


# --- clearances and fillets --------------------------------------------------------------
TEXTS = ["taxi via Alpha, B 3 and C, hold short runway two seven left", "Taxi to runway 09 via A B",
         "via taxiway Kilo then Lima one, holding short of runway 4", "A, B, hold short 27R.",
         "taxiways alpha bravo", "hold short", "taxi via AA 2 of on at x-ray hold short runway niner",
         "Alpha 12 3 Bravo", "cleared to park", "", "runway 18 holdshort via C", "threshold short via Delta",
         "hold  short   rwy one three center via Z9 ab3 abc q", "via papa hold short of runway left"]
clearances = [dict(text=t, out=list(parse_taxi_clearance(t))) for t in TEXTS]

fillets = []
for i in range(14):
    n = [1, 2, 3, 3, 4, 5, 6][i % 7]
    pts = [(0.0, 0.0)]
    for _ in range(n - 1):
        x, y = pts[-1]
        L, a = rng.choice([0.01, 8.0, 40.0, 130.0]), rng.uniform(0, 2 * math.pi)
        pts.append((x + L * math.cos(a), y + L * math.sin(a)))
    r, step = rng.choice([5.0, 15.0, 30.0]), rng.choice([2.0, 5.0])
    fillets.append(dict(pts=pts, radius=r, step=step, out=fillet_path(pts, r, step)))

# --- facility records --------------------------------------------------------------------
AIR = (47.1, 11.2, 580.0, 5, 2, 6, 3, 1)
RW = (47.1, 11.2, 581.0, 87.5, 1500.0, 30.0, 9, 1, 27, 2)
PAYLOADS = [
    (0, struct.pack("<8s3d5i", b"LO", *AIR)), (0, struct.pack("<8s3d5i", b"LO", 500.0, 0.0, 0.0, 1, 1, 1, 1, 1)),
    (0, struct.pack("<9s3s4x3d5i4x", b"LOWI", b"LO", *AIR)), (0, struct.pack("<9s3s4x3d5i", b"LOWI", b"LO", *AIR)),
    (0, struct.pack("<9s3s3d5i", b"LOWI", b"LO", *AIR)), (0, bytes(20)),
    (1, struct.pack("<3d3f4i4b", *RW, 0, -1, 1, 0)), (1, struct.pack("<3d3f4i4b2fi2fi", *RW, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0)),
    (1, struct.pack("<3d3f4i4i2fi2fi", *RW, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0)), (1, bytes(60)),
    (14, struct.pack("<2i2f", 2, 1, 12.5, -40.25)), (14, bytes(12)),
    (15, struct.pack("<4iIi4f", 4, 1, 12, 0, 7, 0, 181.5, 18.0, 3.5, 4.5)),
    (16, struct.pack("<i3fI2i4i2i2iI", 1, 23.0, 11.0, 12.0, 5000, 9, 1, 1, 0, 1, 0, 1, 0, 3, -2, 4)),
    (16, bytes(60)), (17, struct.pack("<32s", b" A1 \xff ")), (17, bytes(8)), (5, bytes(64)),
]
records = []
for t, p in PAYLOADS:
    try:
        records.append(dict(type=t, hex=p.hex(), out=fc.decode_facility_record(t, p)))
    except fc.FacilityDecodeError as e:
        records.append(dict(type=t, hex=p.hex(), error=str(e)))


def synth_airport(icao, seed):
    """A jittered grid of taxi points with a runway along its south side, as facility packets."""
    r = random.Random(seed)
    cols, rows, gap = r.randint(4, 7), r.randint(3, 4), 90.0
    pts, paths = [], []
    for y in range(rows):
        for x in range(cols):
            ptype = 2 if y == 0 and x in (0, cols - 1, cols // 2) else 1
            pts.append((ptype, x * gap + r.uniform(-15, 15), y * gap + r.uniform(-15, 15)))
    names = [b"A", b"B", b"C", b"D", b"E"]
    path = lambda t, s, e, ni, w=23.0, num=0, des=0: paths.append((t, w, s, e, ni, num, des))
    for y in range(rows):
        for x in range(cols - 1):
            path(1 if r.random() < 0.9 else 4, y * cols + x, y * cols + x + 1, y % 3)
    for x in range(cols):
        for y in range(rows - 1):
            if x in (0, cols - 1) or r.random() < 0.6:
                path(1, y * cols + x, (y + 1) * cols + x, 3 + x % 2)
    # two runway points and the links to the hold points
    for x in (-20.0, (cols - 1) * gap + 20.0):
        pts.append((1, x, -80.0))
    first = cols * rows
    path(1, 0, first, 3)
    path(1, cols - 1, first + 1, 4)
    path(2, first, first + 1, 0, 30.0, 9, 0)
    path(5, 0, cols, 0)          # closed: skipped
    path(1, 0, 999, 0)           # bad end: skipped
    parks = []
    for i in range(4):
        parks.append((10 if i % 2 else 1, 12 + i if i == 3 else (10 if i % 2 else 1), i + 1,
                      r.uniform(0, 360), i * gap, (rows - 1) * gap + 60.0))
    for i in range(3):           # the last parking has no path
        e = (rows - 1) * cols + i
        path(3, i, e, 0) if i != 1 else path(3, e, i, 0)
    length = (cols - 1) * gap + 80.0
    mid = geo.offset(47.0 + seed * 0.3, 11.0, 90.0, (cols - 1) * gap / 2)
    mid = geo.offset(mid[0], mid[1], 180.0, 80.0)
    lat0, lon0 = 47.0 + seed * 0.3, 11.0
    out = [packet(0, struct.pack("<9s3s4x3d5i4x", icao.encode(), b"LO", lat0, lon0, 500.0,
                                 len(pts), len(parks), len(paths), len(names), 1))]
    out.append(packet(1, struct.pack("<3d3f4i4b", mid[0], mid[1], 500.0, 90.0, length, 30.0, 9, 0, 27, 0, 0, 0, 1, 1)))
    out += [packet(14, struct.pack("<2i2f", t, 0, x, z), i) for i, (t, x, z) in reversed(list(enumerate(pts)))]
    out += [packet(15, struct.pack("<4iIi4f", t, 1, nm, 0, num, 0, h, 18.0, x, z), i)
            for i, (t, nm, num, h, x, z) in enumerate(parks)]
    out += [packet(16, struct.pack("<i3fI2i4i2i2iI", t, w, 11.0, 11.0, 0, num, des, 0, 0, 0, 0, 0, 0, s, e, ni), i)
            for i, (t, w, s, e, ni, num, des) in enumerate(paths)]
    out += [packet(17, struct.pack("<32s", n), i) for i, n in enumerate(names)]
    return out


def queries(g, seed, count):
    r = random.Random(seed)
    ids, parks = list(g.nodes), [p.id for p in g.parking_spots()]
    starts = (parks[:3] + r.sample(ids, min(count, len(ids))))[:count + 2]
    q = []
    for s in starts:
        for rw in list(g.runways)[:4]:
            up = r.random() < 0.5
            q.append(dict(op="to_runway", start=s, ident=rw, line_up=up, out=g.route_to_runway(s, rw, up)))
        q.append(dict(op="to_parking", start=s, spot=None, out=g.route_to_parking(s)))
        if parks:
            label = g.nodes[r.choice(parks)].label
            q.append(dict(op="to_parking", start=s, spot=label, out=g.route_to_parking(s, label)))
        goal = r.choice(ids)
        q.append(dict(op="route", start=s, goal=goal, out=g.route(s, goal)))
        # follow the names of a real route, with and without an end node
        route = g.route(s, goal)
        names = []
        for a, b in zip(route, route[1:]):
            name = next(e.name for n, e in g.adj[a] if n == b)
            if name and (not names or names[-1] != name):
                names.append(name)
        for until in (None, [goal]):
            q.append(dict(op="by_names", start=s, names=names[:3], until=until,
                          out=g.route_by_names(s, names[:3], until)))
    for q_ in [x for x in q if len(x["out"]) > 3][:3]:
        pos = geo.offset(g.ref[0], g.ref[1], 45.0, 100.0)
        wp = g.route_waypoints(q_["out"], 15.0, 2.0, start=pos)
        q.append(dict(op="waypoints", route=q_["out"], start=pos, count=len(wp), out=wp[::25] + [wp[-1]]))
        la, lo = geo.offset(g.ref[0], g.ref[1], r.uniform(0, 360), r.uniform(0, 400))
        q.append(dict(op="nearest", at=[la, lo], out=g.nearest_node(la, lo, max_m=300.0)))
    return q


synth, graphs = [], {}
for seed, icao in enumerate(["XAAA", "XBBB", "XCCC", "XDDD"]):
    packets = synth_airport(icao, seed)
    col = fc.FacilityCollector()
    for p in packets:
        col.add_packet(p)
    g = fc.build_graph(col.result())
    graphs[icao] = (g, col.result())
    synth.append(dict(packets=[p.hex() for p in packets], facility=col.result(), complete=col.complete(),
                      graph=g.to_dict(), holds=g.runway_holds, queries=queries(g, seed, 6)))

real = []
for path in sorted((root / "profiles" / "airports").glob("*.json")):
    g = TaxiGraph.load(str(path))
    if not g.nodes:
        continue
    real.append(dict(file=path.name, hash=fnv(path.read_bytes()), edges=len(g.edges), holds=g.runway_holds,
                     queries=queries(g, len(g.nodes), 4)))

# --- airport list ------------------------------------------------------------------------
lists = []
for stride in (36, 41, 20):
    body = b""
    for name, la, lo in (("LOWI", 47.2, 11.3), ("", 1.0, 1.0), ("BAD", 200.0, 0.0), ("EDDM", 48.3, 11.7)):
        body += struct.pack("<%ds3d" % (stride - 24), name.encode(), la, lo, 100.0) if stride > 24 else bytes(stride)
    raw = struct.pack("<3I4I", 28 + len(body), 1, 18, 7, 4, 1, 2) + body
    lists.append(dict(hex=raw.hex(), out=divert.parse_airport_list(raw)))
lists.append(dict(hex=bytes(10).hex(), out=divert.parse_airport_list(bytes(10))))


# --- landing candidates ------------------------------------------------------------------
class Reader:
    dll_path = "none"

    def read_airport(self, icao, timeout_s=8.0):
        if icao not in graphs:
            raise RuntimeError("unknown airport")
        return graphs[icao][1]


def cand(c):
    return dict(icao=c.icao, ident=c.runway.ident, dist_nm=c.dist_nm, length_m=c.length_m, paved=c.paved,
                headwind_kt=c.headwind_kt, too_short=c.too_short, elevation_ft=c.runway.elevation_ft,
                width_m=c.runway.width_m, heading=c.runway.heading_true)


surfaces = {"XAAA": [4], "XBBB": [1], "XCCC": [2], "XDDD": [None]}
divert.read_surfaces = lambda dll, icao, timeout_s=8.0: surfaces[icao]
extra = [Runway("xzzz", "18", 47.05, 11.05, 180.0, 2500.0), Runway("XAAA", "09", 47.0, 11.0, 90.0, 100.0)]
divs = []
for v_ref, need, wind, lat, want in [(40.0, None, None, 47.0, 4), (62.0, 300, (90.0, 12.0), 47.7, 1),
                                     (62.0, 450, (270.0, 2.0), 46.9, 4), (135.0, None, (100.0, 20.0), 47.4, 4),
                                     (62.0, 100, (260.0, 9.0), 47.65, 1)]:
    ac = Aircraft(name="t", title_match=[], v_ref=v_ref, extra={} if need is None else {"min_runway_m": need})
    with tempfile.TemporaryDirectory() as tmp:
        src = divert.AirportSource(tmp, reader=Reader(), list_fn=lambda: [
            (i, g.ref[0], g.ref[1], 500.0) for i, (g, _) in graphs.items()] + [("NONE", 47.01, 11.0, 0.0)])
        first = [cand(c) for c in src.candidates(ac, lat, 11.0, wind, 123.0, tuple(extra), want)]
        src = divert.AirportSource(tmp)              # now from the cache alone
        again = [cand(c) for c in src.candidates(ac, lat, 11.0, wind, 123.0, tuple(extra), want)]
    divs.append(dict(v_ref=v_ref, need=need, wind=wind, lat=lat, want=want, min_m=divert.min_runway_m(ac),
                     first=first, cached=again))

out = dict(clearances=clearances, fillets=fillets, records=records, synth=synth, real=real, lists=lists,
           surfaces=surfaces, extra=[asdict(r) for r in extra], divert=divs)
Path(sys.argv[2]).write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
