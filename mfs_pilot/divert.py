"""Forced / emergency landing: find the nearest airport the aircraft can land on.

Candidates come from SimConnect's facility list (live only) and from the cached profiles in
``profiles/airports``. The pilot (``Pilot.request_divert``) asks ATC and builds the new plan.

UNVERIFIED live: the facility list packet, the separate runway-surface request and everything that
reads them. Without them the cached profiles (and the plan's own two runways) are still used.
"""
from __future__ import annotations

import ctypes
import logging
import math
import os
import struct
import time
from ctypes import wintypes
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

from . import geo
from .nav import facility
from .types import Aircraft, Runway

log = logging.getLogger("mfs_pilot.divert")

NM = 1852.0
FT_PER_M = 3.28084
# SIMCONNECT surface numbers
PAVED = frozenset({0, 4, 17, 18, 19, 23})       # concrete, asphalt, bituminous, brick, macadam, tarmac
WATER = frozenset({2})
UNPAVED_PENALTY_NM = 10.0                        # a paved runway may be this much further away
MSG_AIRPORT_LIST = 18
LIST_HEADER = 28                                 # RECV(12) + request, array size, entry number, out of
_LIST_REQ, _SURF_DEF, _SURF_REQ = 0x4D465310, 0x4D465311, 0x4D465312
_DEFAULT_ROOT = str(Path(__file__).resolve().parent.parent / "profiles" / "airports")


@dataclass
class Candidate:
    icao: str
    runway: Runway
    dist_nm: float
    length_m: float
    paved: Optional[bool] = None                 # None = surface unknown
    headwind_kt: float = 0.0
    too_short: bool = False
    graph: object = None                         # TaxiGraph for taxi-in, if we have one

    @property
    def score(self) -> float:
        return self.dist_nm + (UNPAVED_PENALTY_NM if self.paved is False else 0.0)


def min_runway_m(ac: Aircraft) -> float:
    """Shortest runway the landing code should be sent to: grows with the square of the approach
    speed (C172 about 600 m, a jet at 135 kt about 2200 m). A profile may set ``min_runway_m``."""
    return float(ac.extra.get("min_runway_m", max(600.0, 0.12 * ac.v_ref ** 2)))


def pick_runway(icao: str, ends: list, need_m: float, wind: Optional[tuple], lat: float, lon: float,
                elev_ft: float) -> Optional[Candidate]:
    """Best runway end of one airport: long enough before short, paved before grass, then most
    headwind, then longest, then nearest threshold. ``wind`` = (from_deg, kt) or None."""
    best, best_key = None, None
    for r in ends:
        length = float(r.get("length_m") or 0.0)
        surf = r.get("surface")
        if length <= 0.0 or surf in WATER:
            continue
        paved = None if surf is None else surf in PAVED
        head = 0.0
        if wind and wind[1] >= 3.0:
            head = wind[1] * math.cos(math.radians(wind[0] - r["heading"]))
        d = geo.distance_m(lat, lon, r["lat"], r["lon"])
        key = (length >= need_m, paved is not False, round(head), length if length < need_m else 0.0,
               round(length), -d)
        if best_key is None or key > best_key:
            alt = r.get("alt_m")
            rw = Runway(icao=icao, ident=r["ident"], threshold_lat=r["lat"], threshold_lon=r["lon"],
                        heading_true=r["heading"], length_m=length, width_m=float(r.get("width_m") or 30.0),
                        elevation_ft=alt * FT_PER_M if alt is not None else elev_ft)
            best_key = key
            best = Candidate(icao, rw, d / NM, length, paved, head, length < need_m)
    return best


def rank(cands: list) -> list:
    """Long enough ones by distance (unpaved counts as further). Only when there is none: the
    longest first, flagged ``too_short``."""
    ok = sorted((c for c in cands if not c.too_short), key=lambda c: c.score)
    return ok or sorted(cands, key=lambda c: (-c.length_m, c.dist_nm))


def parse_airport_list(raw: bytes) -> tuple:
    """SIMCONNECT_RECV_AIRPORT_LIST -> (entry_number, out_of, [(icao, lat, lon, alt_m)]). The struct
    is packed; the entry size is taken from the packet, the position is its last 24 bytes."""
    if len(raw) < LIST_HEADER:
        return 0, 1, []
    size, _, _ = struct.unpack_from("<3I", raw, 0)
    _, count, number, out_of = struct.unpack_from("<4I", raw, 12)
    end = min(size or len(raw), len(raw))
    step = (end - LIST_HEADER) // count if count else 0
    out = []
    for i in range(count if step >= 25 else 0):
        entry = raw[LIST_HEADER + i * step: LIST_HEADER + (i + 1) * step]
        icao = entry.split(b"\0", 1)[0].decode("ascii", "ignore").strip()
        lat, lon, alt = struct.unpack_from("<3d", entry, step - 24)
        if icao and facility._sane_pos(lat, lon):
            out.append((icao, lat, lon, alt))
    return number, out_of, out


def _simconnect(dll_path: str, setup: Callable, on_packet: Callable, timeout_s: float) -> None:
    """Own short-lived connection (like ``FacilityReader``): ``setup(dll, handle)`` sends the
    request, ``on_packet(msg_id, raw)`` returns True when the answer is complete. LIVE ONLY."""
    dll = ctypes.WinDLL(dll_path)
    h_t = wintypes.HANDLE
    dll.SimConnect_Open.argtypes = [ctypes.POINTER(h_t), ctypes.c_char_p, wintypes.HWND,
                                    wintypes.DWORD, wintypes.HANDLE, wintypes.DWORD]
    dll.SimConnect_Open.restype = ctypes.c_long
    dll.SimConnect_Close.argtypes = [h_t]
    proc_t = ctypes.WINFUNCTYPE(None, ctypes.c_void_p, wintypes.DWORD, ctypes.c_void_p)
    dll.SimConnect_CallDispatch.argtypes = [h_t, proc_t, ctypes.c_void_p]
    done = [False]

    def on_msg(ptr, cb, _ctx):
        try:                                     # never raise through the C callback
            if ptr and cb >= 12:
                raw = ctypes.string_at(ptr, cb)
                if on_packet(struct.unpack_from("<I", raw, 8)[0], raw):
                    done[0] = True
        except Exception:  # noqa: BLE001
            log.debug("divert packet", exc_info=True)

    cb_ref = proc_t(on_msg)
    h = h_t()
    if dll.SimConnect_Open(ctypes.byref(h), b"mfs-pilot divert", None, 0, None, 0) < 0:
        raise RuntimeError("SimConnect_Open failed")
    try:
        setup(dll, h)
        end = time.time() + timeout_s
        while not done[0] and time.time() < end:
            dll.SimConnect_CallDispatch(h, cb_ref, None)
            time.sleep(0.01)
    finally:
        dll.SimConnect_Close(h)


def read_airport_list(dll_path: str, timeout_s: float = 10.0) -> list:
    """All airports the sim currently knows around the aircraft. LIVE ONLY, unverified."""
    found: list = []
    seen: set = set()

    def setup(dll, h):
        dll.SimConnect_RequestFacilitiesList.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
        if dll.SimConnect_RequestFacilitiesList(h, 0, _LIST_REQ) < 0:     # 0 = airports
            raise RuntimeError("RequestFacilitiesList failed")

    def packet(mid, raw):
        if mid != MSG_AIRPORT_LIST:
            return False
        number, out_of, entries = parse_airport_list(raw)
        found.extend(entries)
        seen.add(number)
        return len(seen) >= out_of

    _simconnect(dll_path, setup, packet, timeout_s)
    return found


def read_surfaces(dll_path: str, icao: str, timeout_s: float = 8.0) -> list:
    """Surface number of every runway, in facility order. LIVE ONLY, unverified."""
    found: dict = {}

    def setup(dll, h):
        dll.SimConnect_AddToFacilityDefinition.argtypes = [wintypes.HANDLE, wintypes.DWORD, ctypes.c_char_p]
        dll.SimConnect_RequestFacilityData.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD,
                                                       ctypes.c_char_p, ctypes.c_char_p]
        for f in (b"OPEN AIRPORT", b"OPEN RUNWAY", b"SURFACE", b"CLOSE RUNWAY", b"CLOSE AIRPORT"):
            if dll.SimConnect_AddToFacilityDefinition(h, _SURF_DEF, f) < 0:
                raise RuntimeError("surface definition failed")
        if dll.SimConnect_RequestFacilityData(h, _SURF_DEF, _SURF_REQ, icao.encode(), b"") < 0:
            raise RuntimeError("surface request failed")

    def packet(mid, raw):
        if mid == facility.MSG_FACILITY_DATA:
            hdr, payload = facility.parse_facility_packet(raw)
            if hdr["type"] == facility.T_RUNWAY and len(payload) >= 4:
                found[hdr["item_index"]] = struct.unpack_from("<i", payload)[0]
        return mid == facility.MSG_FACILITY_DATA_END

    _simconnect(dll_path, setup, packet, timeout_s)
    return [found.get(i) for i in range(max(found, default=-1) + 1)]


class AirportSource:
    """Where candidates come from. ``list_fn()`` -> [(icao, lat, lon, alt_m)] (facility list),
    ``reader`` reads taxi data / runways of airports not yet cached."""

    def __init__(self, root: str = _DEFAULT_ROOT, reader=None, list_fn: Optional[Callable] = None):
        self.root, self.reader, self.list_fn = root, reader, list_fn

    def _cached(self) -> dict:
        out = {}
        try:
            names = [n[:-5] for n in os.listdir(self.root) if n.lower().endswith(".json")]
        except OSError:
            names = []
        for icao in names:
            g = facility.load_cached(icao, self.root)
            if g is not None and g.runways:
                out[icao.upper()] = g
        return out

    def _load(self, icao: str):
        g = facility.load_cached(icao, self.root)
        if g is not None or self.reader is None:
            return g
        g = facility.build_graph(self.reader.read_airport(icao, timeout_s=8.0))
        g.icao = icao.upper()
        try:
            surf = read_surfaces(self.reader.dll_path, g.icao)
            for i, r in enumerate(g.runways.values()):     # two ends per facility runway, in order
                if i // 2 < len(surf) and surf[i // 2] is not None:
                    r["surface"] = surf[i // 2]
        except Exception as e:  # noqa: BLE001
            log.warning("runway surface of %s: %s", icao, e)
        facility.save_cached(g, self.root)
        return g

    def candidates(self, ac: Aircraft, lat: float, lon: float, wind: Optional[tuple] = None,
                   ground_ft: float = 0.0, extra_runways: tuple = (), want: int = 4,
                   max_reads: int = 10) -> list:
        """Ranked landing candidates around (lat, lon)."""
        cached = self._cached()
        pos = {i: (g.ref[0], g.ref[1]) for i, g in cached.items()}
        if self.list_fn is not None:
            try:
                for icao, la, lo, _ in self.list_fn():
                    pos[icao.upper()] = (la, lo)
            except Exception as e:  # noqa: BLE001
                log.warning("facility list: %s", e)
        need = min_runway_m(ac)
        out: list = []
        reads = 0
        for d, icao in sorted((geo.distance_m(lat, lon, *p), i) for i, p in pos.items()):
            good = [c for c in out if not c.too_short]
            if len(good) >= want and d / NM > min(c.score for c in good):
                break
            g = cached.get(icao)
            if g is None:
                if self.reader is None or reads >= max_reads:
                    continue
                reads += 1
                try:
                    g = self._load(icao)
                except Exception as e:  # noqa: BLE001
                    log.warning("facility read %s: %s", icao, e)
                    continue
            if g is None:
                continue
            c = pick_runway(icao, list(g.runways.values()), need, wind, lat, lon, ground_ft)
            if c is not None:
                c.graph = g
                out.append(c)
        have = {c.icao for c in out}
        for rw in extra_runways:                   # the flight plan's own runways are always known
            if rw.icao and rw.icao.upper() not in have:
                have.add(rw.icao.upper())
                d = geo.distance_m(lat, lon, rw.threshold_lat, rw.threshold_lon) / NM
                out.append(Candidate(rw.icao.upper(), rw, d, rw.length_m, None, 0.0, rw.length_m < need))
        return rank(out)


def default_source(sim) -> AirportSource:
    """Cached profiles; on the real simulator also the facility list and reader."""
    if type(sim).__name__ != "MsfsSim":
        return AirportSource()
    dll = facility.find_sdk_dll()
    if not dll:
        return AirportSource()
    return AirportSource(reader=facility.FacilityReader(dll), list_fn=lambda: read_airport_list(dll))
