"""ATC options from the in-sim companion panel over SimConnect CommBus (no OCR).

HONEST STATUS: never run against MSFS. The ctypes subscription (``start``) follows the old,
also-unvalidated ``mfs_ai/simconnect_mission_objectives.py``. Everything else (payload validation,
staleness, fallback, reader/choose interface) is pure Python and tested with synthetic payloads.

``CommBusAtcReader`` is callable as ``reader(image) -> list[AtcOption]``, so it plugs into
``AtcMenu(reader=...)``. When no fresh data has arrived within ``stale_after`` seconds it delegates to
``fallback`` (e.g. the OCR reader) or returns [].
"""
from __future__ import annotations

import ctypes
import json
import time
from dataclasses import dataclass, field
from threading import Lock
from typing import Any, Callable, Optional

from .menu import AtcOption

EVENT_ATC = "MFS_PILOT.ATC.V1"
EVENT_CHOOSE = "MFS_PILOT.ATC.CHOOSE"
EVENT_ID = 0x4D465041          # arbitrary client-chosen id for the subscription
RECV_COMM_BUS = 43             # MSFS 2024 SimConnect.h RECV_ID_COMM_BUS (unverified)
MAX_PACKET_BYTES = 8192
MAX_MESSAGE_BYTES = 65536
SCHEMA = "MFS_PILOT.ATC"


class PayloadError(ValueError):
    pass


@dataclass(frozen=True)
class AtcSnapshot:
    session: str
    seq: int
    prompt: str
    options: tuple              # tuple[AtcOption] of SELECTABLE options, index = menu number
    radio_on: Optional[bool] = None
    message_playing: Optional[bool] = None
    atis: str = ""
    received_at: float = 0.0


def parse_payload(raw: Any) -> dict:
    """bytes/str/dict -> validated dict (kind 'atc' or 'choose_ack'). Raises PayloadError."""
    if isinstance(raw, (bytes, bytearray)):
        if len(raw) > MAX_MESSAGE_BYTES:
            raise PayloadError("too_large")
        try:
            raw = bytes(raw).rstrip(b"\0").decode("utf-8")
        except UnicodeDecodeError as e:
            raise PayloadError("not_utf8") from e
    if isinstance(raw, str):
        try:
            raw = json.loads(raw, parse_constant=lambda _: (_ for _ in ()).throw(ValueError("non_finite")))
        except ValueError as e:
            raise PayloadError("bad_json") from e
    if not isinstance(raw, dict):
        raise PayloadError("not_object")
    if raw.get("schema") != SCHEMA or raw.get("v") != 1 or type(raw.get("v")) is not int:
        raise PayloadError("schema_or_version")
    if type(raw.get("seq")) is not int or raw["seq"] < 0:
        raise PayloadError("bad_seq")
    if not isinstance(raw.get("session"), str):
        raise PayloadError("bad_session")
    kind = raw.get("kind")
    if kind == "choose_ack":
        return raw
    if kind != "atc":
        raise PayloadError("unknown_kind")
    if not isinstance(raw.get("options"), list) or len(raw["options"]) > 32:
        raise PayloadError("bad_options")
    for o in raw["options"]:
        if not isinstance(o, dict) or not isinstance(o.get("text"), str) or type(o.get("active")) is not bool:
            raise PayloadError("bad_option_entry")
        mn = o.get("menu_number")
        if mn is not None and (type(mn) is not int or not 1 <= mn <= 10):
            raise PayloadError("bad_menu_number")
    return raw


class FragmentAssembler:
    """Reassembles CommBus fragments (entry index / count) into one message."""

    def __init__(self) -> None:
        self.parts: list = []
        self.count: Optional[int] = None

    def add(self, index: int, count: int, data: bytes) -> Optional[bytes]:
        if not 1 <= count <= 64 or not 0 <= index < count or not data or len(data) > MAX_PACKET_BYTES:
            self.reset()
            raise PayloadError("fragment_bounds")
        if index == 0:
            self.parts, self.count = [], count
        if self.count != count or index != len(self.parts):
            self.reset()
            raise PayloadError("fragment_sequence")
        self.parts.append(data)
        if sum(map(len, self.parts)) > MAX_MESSAGE_BYTES:
            self.reset()
            raise PayloadError("too_large")
        if len(self.parts) < count:
            return None
        out = b"".join(self.parts)
        self.reset()
        return out

    def reset(self) -> None:
        self.parts, self.count = [], None


class _Header(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in (
        "dwSize", "dwVersion", "dwID", "dwRequestID", "dwArraySize", "dwEntryNumber", "dwOutOf", "uEventID")]


class CommBusAtcReader:
    def __init__(self, fallback: Optional[Callable] = None, stale_after: float = 5.0,
                 clock: Callable[[], float] = time.monotonic,
                 send: Optional[Callable[[str, str], None]] = None,
                 fallback_choose: Optional[Callable[[int], None]] = None) -> None:
        self.fallback, self.stale_after, self._clock = fallback, stale_after, clock
        self._send, self._fallback_choose = send, fallback_choose
        self._lock = Lock()
        self._snap: Optional[AtcSnapshot] = None
        self._asm = FragmentAssembler()
        self.error: Optional[str] = None
        self.accepted = self.rejected = self.stale_dropped = 0
        self.used_fallback = 0
        self.last_ack: Optional[dict] = None
        self._sc: Any = None
        self._prev_dispatch: Any = None
        self._callback: Any = None
        self.available = False

    # ---------------- ingest ----------------
    def ingest(self, raw: Any) -> bool:
        """Feed one complete message. True when it replaced the current snapshot."""
        try:
            p = parse_payload(raw)
        except PayloadError as e:
            self.rejected += 1
            self.error = f"payload:{e}"
            return False
        if p["kind"] == "choose_ack":
            self.last_ack = p
            return False
        with self._lock:
            cur = self._snap
            if cur and cur.session == p["session"] and p["seq"] <= cur.seq:
                self.stale_dropped += 1          # duplicate or out of order within one JS session
                return False
            opts = tuple(AtcOption(int(o["menu_number"]), o["text"]) for o in p["options"]
                         if o["active"] and o.get("menu_number") and o["text"])
            self._snap = AtcSnapshot(p["session"], p["seq"], str(p.get("prompt") or ""), opts,
                                     p.get("radio_on") if isinstance(p.get("radio_on"), bool) else None,
                                     p.get("message_playing") if isinstance(p.get("message_playing"), bool) else None,
                                     str(p.get("atis") or ""), self._clock())
        self.accepted += 1
        self.error = None
        return True

    def ingest_fragment(self, index: int, count: int, data: bytes) -> bool:
        try:
            whole = self._asm.add(index, count, data)
        except PayloadError as e:
            self.rejected += 1
            self.error = f"payload:{e}"
            return False
        return False if whole is None else self.ingest(whole)

    # ---------------- reader interface ----------------
    def snapshot(self) -> Optional[AtcSnapshot]:
        with self._lock:
            return self._snap

    def fresh(self) -> bool:
        s = self.snapshot()
        return s is not None and (self._clock() - s.received_at) <= self.stale_after

    def options(self) -> list:
        s = self.snapshot()
        return list(s.options) if s and self.fresh() else []

    def __call__(self, image: Any = None) -> list:
        if self.fresh():
            return self.options()
        if self.fallback is not None:
            self.used_fallback += 1
            return list(self.fallback(image))
        return []

    # ---------------- choosing ----------------
    def choose(self, index: int) -> None:
        """Request option ``index`` (menu number). Tries CommBus to the panel when a sender is wired,
        else the fallback (e.g. SimConnect ATC_MENU_n). Raises if neither exists."""
        if self._send is not None and self.fresh():
            s = self.snapshot()
            self._send(EVENT_CHOOSE, json.dumps({"seq": s.seq if s else 0, "index": int(index)}))
            return
        if self._fallback_choose is not None:
            self._fallback_choose(index)
            return
        raise RuntimeError("no way to choose: no CommBus sender and no fallback_choose")

    # ---------------- SimConnect wiring (UNVERIFIED) ----------------
    def start(self, simconnect: Any) -> None:
        dll = getattr(getattr(simconnect, "dll", None), "SimConnect", None)
        sub = getattr(dll, "SimConnect_SubscribeToCommBusEvent", None)
        if sub is None:
            raise RuntimeError("SimConnect DLL lacks SimConnect_SubscribeToCommBusEvent")
        sub.restype = ctypes.c_long
        sub.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_char_p]
        owner = getattr(simconnect, "call_on_simconnect_thread", None) or (lambda fn: fn())
        self._sc = simconnect
        self._prev_dispatch = owner(lambda: simconnect.my_dispatch_proc_rd)

        def dispatch(pointer, cb_data, context):
            try:
                hdr = pointer.contents
                if int(hdr.dwID) == RECV_COMM_BUS and int(hdr.dwSize) >= ctypes.sizeof(_Header):
                    m = ctypes.cast(pointer, ctypes.POINTER(_Header)).contents
                    if int(m.uEventID) == EVENT_ID:
                        size = int(m.dwSize) - ctypes.sizeof(_Header)
                        if int(cb_data) >= int(m.dwSize) and size > 0:
                            data = ctypes.string_at(ctypes.addressof(pointer.contents) + ctypes.sizeof(_Header), size)
                            self.ingest_fragment(int(m.dwEntryNumber), int(m.dwOutOf), data)
                        return
            except Exception as e:                      # never raise into SimConnect
                self.error = f"dispatch:{type(e).__name__}:{e}"
                return
            if self._prev_dispatch:
                self._prev_dispatch(pointer, cb_data, context)

        self._callback = simconnect.dll.DispatchProc(dispatch)

        def go():
            simconnect.my_dispatch_proc_rd = self._callback
            return sub(simconnect.hSimConnect, EVENT_ID, EVENT_ATC.encode("ascii"))

        rc = int(owner(go))
        if rc != 0:
            owner(lambda: setattr(simconnect, "my_dispatch_proc_rd", self._prev_dispatch))
            self._callback = None
            raise RuntimeError(f"CommBus subscription failed: {rc}")
        self.available = True

    def stop(self) -> None:
        sc = self._sc
        if sc is not None and self._prev_dispatch is not None:
            try:
                owner = getattr(sc, "call_on_simconnect_thread", None) or (lambda fn: fn())
                owner(lambda: setattr(sc, "my_dispatch_proc_rd", self._prev_dispatch))
                dll = getattr(getattr(sc, "dll", None), "SimConnect", None)
                unsub = getattr(dll, "SimConnect_UnsubscribeToCommBusEvent", None)
                if unsub is not None:
                    unsub.restype = ctypes.c_long
                    unsub.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
                    owner(lambda: unsub(sc.hSimConnect, EVENT_ID))
            except Exception as e:
                self.error = f"stop:{type(e).__name__}:{e}"
        self._sc = self._prev_dispatch = self._callback = None
        self.available = False

    def reconnect(self, simconnect: Any) -> bool:
        """Drop the old subscription (stale handle after a sim restart) and subscribe again."""
        self.stop()
        with self._lock:
            self._snap = None
        self._asm.reset()
        try:
            self.start(simconnect)
            return True
        except Exception as e:
            self.error = f"reconnect:{e}"
            return False
