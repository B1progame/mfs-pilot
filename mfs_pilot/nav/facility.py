"""Airport facility (taxi network) acquisition for MSFS 2024.

Layers
  1. PURE (unit-tested, no sim): ``decode_facility_record``, ``parse_facility_packet``,
     ``FacilityCollector``, ``build_graph``, cache load/save.
  2. SHELL (LIVE ONLY, unverified without the sim): ``FacilityReader`` - opens its own SimConnect
     connection through the SDK ``SimConnect.dll`` with ctypes and issues
     SimConnect_AddToFacilityDefinition / SimConnect_RequestFacilityData.

NOTE: the PyPI 'SimConnect' package ships an OLD DLL that does NOT export the facility
functions (checked: AddToFacilityDefinition / RequestFacilityData missing). The reader therefore
loads the MSFS SDK DLL (``C:\\MSFS 2024 SDK\\SimConnect SDK\\lib\\SimConnect.dll`` or env
``MSFS_SIMCONNECT_DLL``) and uses a separate connection, so it never disturbs the main sim link.

Byte layout (from the old project's native reader + SDK header, VALIDATE LIVE):
  SIMCONNECT_RECV_FACILITY_DATA = RECV{size,version,id}(12) + UserRequestId, UniqueRequestId,
  ParentUniqueRequestId, Type, IsListItem, ItemIndex, ListSize (7 DWORDs) -> payload at byte 40.
  The old reader failed because it started the payload at 44 (it counted the SDK's placeholder
  ``Data`` DWORD as extra header). ``FACILITY_PAYLOAD_OFFSET = 40`` here.
  Struct padding of the AIRPORT record (char[9]+char[3] then doubles) is not certain, so
  ``decode_facility_record`` tries several candidate layouts, picks by exact payload length and
  sanity-checks lat/lon.
"""
from __future__ import annotations

import ctypes
import json
import math
import os
import struct
import time
from ctypes import wintypes
from typing import Dict, List, Optional, Tuple

from .taxi_graph import TaxiGraph

FACILITY_PAYLOAD_OFFSET = 40
MSG_FACILITY_DATA = 28
MSG_FACILITY_DATA_END = 29

T_AIRPORT, T_RUNWAY, T_TAXI_POINT, T_TAXI_PARKING, T_TAXI_PATH, T_TAXI_NAME = 0, 1, 14, 15, 16, 17
TYPE_NAMES = {T_AIRPORT: "airport", T_RUNWAY: "runway", T_TAXI_POINT: "taxi_point",
              T_TAXI_PARKING: "taxi_parking", T_TAXI_PATH: "taxi_path", T_TAXI_NAME: "taxi_name"}

# taxi path TYPE enum (SDK): 1 taxi, 2 runway, 3 parking, 4 path, 5 closed, 6 vehicle, 7 road, 8 painted
PATH_TAXI, PATH_RUNWAY, PATH_PARKING, PATH_PATH = 1, 2, 3, 4
SKIP_PATH_TYPES = (0, 5, 6, 7, 8)

_PARK_NAMES = ["", "PARKING", "N_PARKING", "NE_PARKING", "E_PARKING", "SE_PARKING", "S_PARKING",
               "SW_PARKING", "W_PARKING", "NW_PARKING", "GATE", "DOCK"] + \
              ["GATE_" + chr(65 + i) for i in range(26)]
_DESIG = {0: "", 1: "L", 2: "R", 3: "C", 4: "W", 5: "A", 6: "B"}


class FacilityDecodeError(ValueError):
    pass


def _text(b: bytes) -> str:
    return b.split(b"\0", 1)[0].decode("ascii", "replace").strip()


def _sane_pos(lat: float, lon: float) -> bool:
    return all(math.isfinite(v) for v in (lat, lon)) and abs(lat) <= 90 and abs(lon) <= 180


def decode_facility_record(type_id: int, data: bytes) -> dict:
    """Decode ONE facility record payload (the bytes AFTER the 40-byte prefix).
    Pure function. Raises FacilityDecodeError with sizes if the payload is too short."""
    n = len(data)
    if type_id == T_AIRPORT:
        if n == 52:     # MSFS 2024 live: no IDENT field -> region(8), lat, lon, alt, 5 counts
            f = struct.unpack_from("<8s3d5i", data, 0)
            if _sane_pos(f[1], f[2]):
                return dict(type="airport", ident="", region=_text(f[0]), lat=f[1], lon=f[2], alt_m=f[3],
                            n_taxi_points=f[4], n_taxi_parkings=f[5], n_taxi_paths=f[6],
                            n_taxi_names=f[7], n_runways=f[8], layout="<8s3d5i")
        # (format, size) candidates; exact-length match preferred, then any that fits & is sane.
        cands = [("<9s3s4x3d5i4x", 64), ("<9s3s4x3d5i", 60), ("<9s3s3d5i", 56), ("<8s4s3d5i", 56)]
        err = None
        for fmt, size in sorted(cands, key=lambda c: (c[1] != n, c[1])):
            if n < size:
                continue
            f = struct.unpack_from(fmt, data, 0)
            if not _sane_pos(f[2], f[3]):
                continue
            return dict(type="airport", ident=_text(f[0]), region=_text(f[1]), lat=f[2], lon=f[3],
                        alt_m=f[4], n_taxi_points=f[5], n_taxi_parkings=f[6], n_taxi_paths=f[7],
                        n_taxi_names=f[8], n_runways=f[9], layout=fmt)
        raise FacilityDecodeError(f"airport payload {n}B matches no known layout")
    if type_id == T_RUNWAY:
        # 56 B (MSFS 2024 live, no threshold records), 80 B (flags as sbyte) or 92 B (flags as int32)
        if n == 56:
            f = struct.unpack_from("<3d3f4i4b", data, 0)
            if _sane_pos(f[0], f[1]):
                return dict(type="runway", lat=f[0], lon=f[1], alt_m=f[2], heading=f[3], length_m=f[4],
                            width_m=f[5], primary_number=f[6], primary_designator=f[7],
                            secondary_number=f[8], secondary_designator=f[9], primary_closed=f[10],
                            secondary_closed=f[11], primary_landing=f[12], secondary_landing=f[13])
        for fmt, size in (("<3d3f4i4b2fi2fi", 80), ("<3d3f4i4i2fi2fi", 92)):
            if n >= size and (n == size or size == 80):
                f = struct.unpack_from(fmt, data, 0)
                if not _sane_pos(f[0], f[1]):
                    continue
                return dict(type="runway", lat=f[0], lon=f[1], alt_m=f[2], heading=f[3],
                            length_m=f[4], width_m=f[5], primary_number=f[6], primary_designator=f[7],
                            secondary_number=f[8], secondary_designator=f[9],
                            primary_closed=f[10], secondary_closed=f[11],
                            primary_landing=f[12], secondary_landing=f[13])
        raise FacilityDecodeError(f"runway payload {n}B too short/invalid (need 80)")
    if type_id == T_TAXI_POINT:
        _need(n, 16, "taxi point")
        t, o, bx, bz = struct.unpack_from("<2i2f", data)
        return dict(type="taxi_point", ptype=t, orientation=o, bias_x=bx, bias_z=bz)
    if type_id == T_TAXI_PARKING:
        _need(n, 40, "taxi parking")
        t, tpt, name, suf, num, ori, hdg, rad, bx, bz = struct.unpack_from("<4iIi4f", data)
        return dict(type="taxi_parking", ptype=t, taxi_point_type=tpt, name=name, suffix=suf,
                    number=num, orientation=ori, heading=hdg, radius=rad, bias_x=bx, bias_z=bz)
    if type_id == T_TAXI_PATH:
        _need(n, 64, "taxi path")
        f = struct.unpack_from("<i3fI2i4i2i2iI", data)
        return dict(type="taxi_path", ptype=f[0], width=f[1], left_half_width=f[2], right_half_width=f[3],
                    weight_lb=f[4], runway_number=f[5], runway_designator=f[6], start=f[13],
                    end=f[14], name_index=f[15])
    if type_id == T_TAXI_NAME:
        _need(n, 32, "taxi name")
        return dict(type="taxi_name", name=_text(data[:32]))
    raise FacilityDecodeError(f"unsupported facility type {type_id}")


def _need(n: int, size: int, what: str) -> None:
    if n < size:
        raise FacilityDecodeError(f"{what} payload too short: {n} < {size} bytes "
                                  f"(a 4-byte excess header offset gives exactly this symptom)")


def parse_facility_packet(raw: bytes, prefix: int = FACILITY_PAYLOAD_OFFSET) -> Tuple[dict, bytes]:
    """Split a SIMCONNECT_RECV_FACILITY_DATA message into (header dict, payload bytes)."""
    if len(raw) < prefix:
        raise FacilityDecodeError(f"packet {len(raw)}B shorter than header {prefix}B")
    size, version, mid = struct.unpack_from("<3I", raw, 0)
    user, uniq, parent, typ, is_list, idx, lsize = struct.unpack_from("<7I", raw, 12)
    end = min(size, len(raw)) if size else len(raw)
    hdr = dict(msg_id=mid, user_request_id=user, unique_id=uniq, parent_id=parent, type=typ,
               is_list_item=bool(is_list), item_index=idx, list_size=lsize)
    return hdr, bytes(raw[prefix:end])


class FacilityCollector:
    """Assembles decoded records into the facility dict consumed by ``build_graph``."""

    def __init__(self) -> None:
        self.airport: Optional[dict] = None
        self.lists: Dict[int, Dict[int, dict]] = {T_RUNWAY: {}, T_TAXI_POINT: {}, T_TAXI_PARKING: {},
                                                  T_TAXI_PATH: {}, T_TAXI_NAME: {}}
        self.errors: List[str] = []

    def add_packet(self, raw: bytes) -> None:
        hdr, payload = parse_facility_packet(raw)
        self.add(hdr["type"], payload, hdr["item_index"])

    def add(self, type_id: int, payload: bytes, item_index: int = 0) -> None:
        if type_id not in TYPE_NAMES:
            return
        try:
            rec = decode_facility_record(type_id, payload)
        except FacilityDecodeError as e:
            self.errors.append(str(e))
            return
        if type_id == T_AIRPORT:
            self.airport = rec
        else:
            self.lists[type_id][item_index] = rec

    def result(self) -> dict:
        def ordered(t):
            d = self.lists[t]
            return [d[k] for k in sorted(d)]
        return dict(airport=self.airport, runways=ordered(T_RUNWAY), taxi_points=ordered(T_TAXI_POINT),
                    taxi_parkings=ordered(T_TAXI_PARKING), taxi_paths=ordered(T_TAXI_PATH),
                    taxi_names=ordered(T_TAXI_NAME))

    def complete(self) -> bool:
        a = self.airport
        if not a:
            return False
        return (len(self.lists[T_TAXI_POINT]) >= a["n_taxi_points"]
                and len(self.lists[T_TAXI_PARKING]) >= a["n_taxi_parkings"]
                and len(self.lists[T_TAXI_PATH]) >= a["n_taxi_paths"]
                and len(self.lists[T_RUNWAY]) >= a["n_runways"])


# ---------------------------------------------------------------------------------------------
def _runway_ident(num: int, des: int) -> str:
    return f"{num:02d}{_DESIG.get(des, '')}"


def build_graph(fac: dict, z_sign: float = 1.0, x_sign: float = 1.0) -> TaxiGraph:
    """Facility dict -> TaxiGraph. BIAS_X is metres EAST and BIAS_Z metres NORTH of the airport
    reference point (assumed; LIVE-VERIFY against a known parked position - flip ``z_sign`` /
    ``x_sign`` if the map is mirrored). Parking-type path end-point ordering (start = parking,
    end = taxi point) is also an assumption; both orders are tried."""
    from ..geo import offset
    ap = fac["airport"]
    lat0, lon0 = ap["lat"], ap["lon"]

    def pos(bx, bz):
        e, n = bx * x_sign, bz * z_sign
        d = math.hypot(e, n)
        if d < 1e-6:
            return lat0, lon0
        return offset(lat0, lon0, math.degrees(math.atan2(e, n)) % 360.0, d)

    g = TaxiGraph(ap.get("ident", ""), lat0, lon0)
    pts, parks = fac.get("taxi_points", []), fac.get("taxi_parkings", [])
    for i, p in enumerate(pts):
        la, lo = pos(p["bias_x"], p["bias_z"])
        g.add_node(la, lo, node_id=i, kind="point", ptype=p["ptype"])
    base = len(pts)
    for i, p in enumerate(parks):
        la, lo = pos(p["bias_x"], p["bias_z"])
        nm = p["name"]
        label = f"{_PARK_NAMES[nm] if 0 <= nm < len(_PARK_NAMES) else nm} {p['number']}".strip()
        g.add_node(la, lo, node_id=base + i, kind="parking", label=label, heading=p["heading"],
                   radius=p["radius"], spot_type=p["ptype"])
    names = [n["name"] for n in fac.get("taxi_names", [])]
    for p in fac.get("taxi_paths", []):
        if p["ptype"] in SKIP_PATH_TYPES:
            continue
        s, e = p["start"], p["end"]
        if p["ptype"] == PATH_PARKING:
            cands = [(base + s if s < len(parks) else None, e if e < len(pts) else None),
                     (s if s < len(pts) else None, base + e if e < len(parks) else None)]
            a = b = None
            for ca, cb in cands:
                if ca is not None and cb is not None:
                    a, b = ca, cb
                    break
            kind = "parking"
        else:
            a = s if s < len(pts) else None
            b = e if e < len(pts) else None
            kind = "runway" if p["ptype"] == PATH_RUNWAY else ("path" if p["ptype"] == PATH_PATH else "taxi")
        if a is None or b is None:
            continue
        if kind == "runway":
            nm = "RW" + _runway_ident(p["runway_number"], p["runway_designator"])
        else:
            ni = p["name_index"]
            nm = names[ni] if 0 <= ni < len(names) else ""
        g.add_edge(a, b, nm, p["width"], kind)
    # connect parkings that have no path to the nearest taxi point
    for n in g.parking_spots():
        if not g.adj[n.id]:
            r = g.nearest_node(n.lat, n.lon, max_m=250.0)
            if r:
                g.add_edge(n.id, r[0], "", 10.0, "parking")
    from ..geo import offset as _off
    for rw in fac.get("runways", []):
        hdg, half = rw["heading"], rw["length_m"] / 2.0
        p_id = _runway_ident(rw["primary_number"], rw["primary_designator"])
        s_id = _runway_ident(rw["secondary_number"], rw["secondary_designator"])
        la1, lo1 = _off(rw["lat"], rw["lon"], (hdg + 180) % 360, half)   # primary threshold
        la2, lo2 = _off(rw["lat"], rw["lon"], hdg, half)                 # secondary threshold
        g.add_runway(p_id, la1, lo1, hdg % 360, rw["length_m"], rw["width_m"], alt_m=rw["alt_m"])
        g.add_runway(s_id, la2, lo2, (hdg + 180) % 360, rw["length_m"], rw["width_m"], alt_m=rw["alt_m"])
    g.finalize()
    return g


# ---------------------------------------------------------------------------------------------
def cache_path(icao: str, root: str = "profiles/airports") -> str:
    return os.path.join(root, icao.upper() + ".json")


def save_cached(graph: TaxiGraph, root: str = "profiles/airports") -> str:
    p = cache_path(graph.icao, root)
    graph.save(p)
    return p


def load_cached(icao: str, root: str = "profiles/airports") -> Optional[TaxiGraph]:
    """No-sim fallback: graph from profiles/airports/ICAO.json, or None."""
    p = cache_path(icao, root)
    if not os.path.exists(p):
        return None
    try:
        return TaxiGraph.load(p)
    except (OSError, ValueError, KeyError, json.JSONDecodeError):
        return None


def get_graph(icao: str, root: str = "profiles/airports", reader: "Optional[FacilityReader]" = None,
              refresh: bool = False) -> Optional[TaxiGraph]:
    """Cache first; otherwise read live (if a reader is given) and cache the result."""
    if not refresh:
        g = load_cached(icao, root)
        if g is not None:
            return g
    if reader is None:
        return None
    g = build_graph(reader.read_airport(icao))
    g.icao = icao.upper()
    save_cached(g, root)
    return g


# ---------------------------------------------------------------------------------------------
# LIVE SHELL - everything below needs MSFS running and is UNVERIFIED without it.
# ---------------------------------------------------------------------------------------------
_DEF_ID, _REQ_ID = 0x4D465301, 0x4D465302

AIRPORT_DEFINITION = [
    "OPEN AIRPORT", "REGION", "LATITUDE", "LONGITUDE", "ALTITUDE",
    "N_TAXI_POINTS", "N_TAXI_PARKINGS", "N_TAXI_PATHS", "N_TAXI_NAMES", "N_RUNWAYS",
    "OPEN RUNWAY", "LATITUDE", "LONGITUDE", "ALTITUDE", "HEADING", "LENGTH", "WIDTH",
    "PRIMARY_NUMBER", "PRIMARY_DESIGNATOR", "SECONDARY_NUMBER", "SECONDARY_DESIGNATOR",
    "PRIMARY_CLOSED", "SECONDARY_CLOSED", "PRIMARY_LANDING", "SECONDARY_LANDING",
    "CLOSE RUNWAY",
    "OPEN TAXI_POINT", "TYPE", "ORIENTATION", "BIAS_X", "BIAS_Z", "CLOSE TAXI_POINT",
    "OPEN TAXI_PARKING", "TYPE", "TAXI_POINT_TYPE", "NAME", "SUFFIX", "NUMBER",
    "ORIENTATION", "HEADING", "RADIUS", "BIAS_X", "BIAS_Z", "CLOSE TAXI_PARKING",
    "OPEN TAXI_PATH", "TYPE", "WIDTH", "LEFT_HALF_WIDTH", "RIGHT_HALF_WIDTH", "WEIGHT",
    "RUNWAY_NUMBER", "RUNWAY_DESIGNATOR", "LEFT_EDGE", "LEFT_EDGE_LIGHTED", "RIGHT_EDGE",
    "RIGHT_EDGE_LIGHTED", "CENTER_LINE", "CENTER_LINE_LIGHTED", "START", "END", "NAME_INDEX",
    "CLOSE TAXI_PATH", "OPEN TAXI_NAME", "NAME", "CLOSE TAXI_NAME", "CLOSE AIRPORT",
]

_SDK_DLL_CANDIDATES = [r"C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll"]


def find_sdk_dll() -> Optional[str]:
    env = os.environ.get("MSFS_SIMCONNECT_DLL")
    for p in ([env] if env else []) + _SDK_DLL_CANDIDATES:
        if p and os.path.exists(p):
            return p
    return None


class FacilityReader:
    """LIVE ONLY. ``read_airport(icao)`` -> facility dict (see ``FacilityCollector.result``)."""

    def __init__(self, dll_path: Optional[str] = None, app_name: str = "mfs-pilot facility"):
        self.dll_path = dll_path or find_sdk_dll()
        self.app_name = app_name
        self.last_collector: Optional[FacilityCollector] = None

    def read_airport(self, icao: str, timeout_s: float = 30.0) -> dict:
        if not self.dll_path:
            raise RuntimeError("SimConnect SDK DLL not found (set MSFS_SIMCONNECT_DLL)")
        dll = ctypes.WinDLL(self.dll_path)
        for fn in ("SimConnect_AddToFacilityDefinition", "SimConnect_RequestFacilityData"):
            if not hasattr(dll, fn):
                raise RuntimeError(f"{self.dll_path} does not export {fn}")
        H = wintypes.HANDLE
        dll.SimConnect_Open.argtypes = [ctypes.POINTER(H), ctypes.c_char_p, wintypes.HWND,
                                        wintypes.DWORD, wintypes.HANDLE, wintypes.DWORD]
        dll.SimConnect_Open.restype = ctypes.c_long
        dll.SimConnect_Close.argtypes = [H]
        dll.SimConnect_AddToFacilityDefinition.argtypes = [H, wintypes.DWORD, ctypes.c_char_p]
        dll.SimConnect_RequestFacilityData.argtypes = [H, wintypes.DWORD, wintypes.DWORD,
                                                       ctypes.c_char_p, ctypes.c_char_p]
        proc_t = ctypes.WINFUNCTYPE(None, ctypes.c_void_p, wintypes.DWORD, ctypes.c_void_p)
        dll.SimConnect_CallDispatch.argtypes = [H, proc_t, ctypes.c_void_p]
        col = FacilityCollector()
        self.last_collector = col
        state = {"end": False}

        def on_msg(ptr, cb, _ctx):
            if not ptr or cb < 12:
                return
            raw = ctypes.string_at(ptr, cb)
            mid = struct.unpack_from("<I", raw, 8)[0]
            if mid == MSG_FACILITY_DATA_END:
                state["end"] = True
            elif mid == MSG_FACILITY_DATA and cb >= FACILITY_PAYLOAD_OFFSET:
                try:
                    if struct.unpack_from("<I", raw, 12)[0] == _REQ_ID:
                        col.add_packet(raw)
                except Exception as e:  # never raise through the C callback
                    col.errors.append(repr(e))

        cb_ref = proc_t(on_msg)
        h = H()
        if dll.SimConnect_Open(ctypes.byref(h), self.app_name.encode(), None, 0, None, 0) < 0:
            raise RuntimeError("SimConnect_Open failed (is MSFS running?)")
        try:
            for f in AIRPORT_DEFINITION:
                if dll.SimConnect_AddToFacilityDefinition(h, _DEF_ID, f.encode()) < 0:
                    raise RuntimeError(f"AddToFacilityDefinition({f}) failed")
            if dll.SimConnect_RequestFacilityData(h, _DEF_ID, _REQ_ID, icao.upper().encode(), b"") < 0:
                raise RuntimeError("RequestFacilityData failed")
            t_end = time.time() + timeout_s
            while not state["end"] and time.time() < t_end:
                dll.SimConnect_CallDispatch(h, cb_ref, None)
                time.sleep(0.002)
        finally:
            dll.SimConnect_Close(h)
        if not state["end"]:
            raise TimeoutError(f"no FACILITY_DATA_END for {icao} in {timeout_s}s")
        if col.airport is None or col.errors:
            raise FacilityDecodeError(f"facility decode problems: {col.errors[:3]}")
        return col.result()
