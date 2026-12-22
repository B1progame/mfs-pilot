"""Connection diagnostics for MSFS (no pilot logic, stdlib only until the actual connect).

``probe_connection(timeout)`` answers "why can I (not) talk to MSFS?" with ONE structured result:
ok, a reason ``code``, a German message and a fix hint. It checks, in order:

  1. MSFS process running?                       -> NO_MSFS
  2. privilege levels (me vs MSFS)               -> PRIV_MISMATCH (only reported if the connect then fails)
  3. SimConnect python package + DLL (bitness)   -> NO_PACKAGE / DLL_BAD
  4. connect with a short bounded timeout        -> REFUSED / NO_OPEN_REPLY / NOT_IN_FLIGHT
  5. read the aircraft title as proof            -> OK

Everything environment-specific is injectable through ``deps`` so tests run without MSFS.
"""
from __future__ import annotations

import os
import struct
import subprocess
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

MSFS_PROCESSES = ("flightsimulator2024.exe", "flightsimulator.exe", "flightsimulator2024_steam.exe", "fsx.exe")

OK = "OK"
NO_MSFS = "NO_MSFS"
PRIV_MISMATCH = "PRIV_MISMATCH"
NO_PACKAGE = "NO_PACKAGE"
DLL_BAD = "DLL_BAD"
REFUSED = "REFUSED"
NO_OPEN_REPLY = "NO_OPEN_REPLY"
NOT_IN_FLIGHT = "NOT_IN_FLIGHT"
ERROR = "ERROR"

_MSG: Dict[str, Tuple[str, str]] = {
    OK: ("Verbindung zu MSFS steht, Flugzeug erkannt.", ""),
    NO_MSFS: ("MSFS laeuft nicht.",
              "MSFS 2024 starten, einen Freiflug laden (Flugzeug im Cockpit, nicht im Menue), dann erneut pruefen."),
    PRIV_MISMATCH: ("MSFS und dieses Fenster haben unterschiedliche Rechte, SimConnect antwortet nicht.",
                    "Beides gleich starten: Start-MFS-Pilot.cmd bittet um Administrator-Rechte (Ja klicken) "
                    "und MSFS dann ebenfalls als Administrator starten, oder beides ohne Administrator."),
    NO_PACKAGE: ("Das Python-Paket 'SimConnect' fehlt.",
                 "Start-MFS-Pilot.cmd erneut starten, es installiert die Pakete."),
    DLL_BAD: ("SimConnect.dll laesst sich nicht laden (falsche Version oder 32/64-Bit).",
              "MSFS 2024 SDK installieren oder die Umgebungsvariable MSFS2024_SIMCONNECT_DLL auf eine "
              "64-Bit SimConnect.dll setzen. 64-Bit Python verwenden."),
    REFUSED: ("MSFS lehnt die SimConnect-Verbindung ab.",
              "In MSFS einen Freiflug laden und warten, bis du im Cockpit sitzt. Rechte von MSFS und diesem "
              "Fenster muessen gleich sein."),
    NO_OPEN_REPLY: ("MSFS antwortet nicht auf SimConnect (noch im Hauptmenue oder beim Laden?).",
                    "Warten, bis der Flug fertig geladen ist und du im Cockpit sitzt. Wenn das so bleibt: "
                    "Rechte angleichen (beides Administrator) oder passende SimConnect.dll setzen."),
    NOT_IN_FLIGHT: ("SimConnect antwortet, aber es gibt keine Flugzeugdaten: MSFS ist noch im Menue.",
                    "Freiflug starten und warten, bis das Flugzeug im Cockpit steht, dann erneut pruefen."),
    ERROR: ("Unerwarteter Fehler bei der Verbindungspruefung.", "Support-Paket erstellen und der KI schicken."),
}


@dataclass
class ProbeResult:
    ok: bool
    code: str
    message: str
    hint: str = ""
    aircraft: str = ""
    details: dict = field(default_factory=dict)

    def as_dict(self) -> dict:
        return dict(ok=self.ok, code=self.code, message=self.message, hint=self.hint,
                    aircraft=self.aircraft, details=self.details)

    def lines(self) -> List[str]:
        out = [("[OK] " if self.ok else "[FEHLER] ") + self.message]
        if self.aircraft:
            out.append("     Flugzeug: " + self.aircraft)
        if self.hint:
            out.append("     So geht es weiter: " + self.hint)
        d = self.details
        if d:
            bits = []
            if d.get("msfs_process"):
                bits.append(f"MSFS-Prozess={d['msfs_process']}")
            if d.get("me_admin") is not None:
                bits.append("ich=" + ("Administrator" if d["me_admin"] else "normal"))
            if d.get("msfs_admin") is not None:
                bits.append("MSFS=" + ("Administrator" if d["msfs_admin"] else "normal"))
            if d.get("dll"):
                bits.append(f"DLL={d['dll']} ({d.get('dll_bits', '?')} Bit)")
            if d.get("python_bits"):
                bits.append(f"Python={d['python_bits']} Bit")
            if d.get("detail"):
                bits.append(str(d["detail"]))
            if bits:
                out.append("     Details: " + ", ".join(bits))
        return out


# --------------------------------------------------------------------------- real environment probes
def find_msfs_process() -> Optional[Tuple[str, int]]:
    """(exe name, pid) of a running MSFS, else None."""
    try:
        out = subprocess.run(["tasklist", "/fo", "csv", "/nh"], capture_output=True, text=True, timeout=15).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    for line in out.splitlines():
        parts = line.strip().strip('"').split('","')
        if len(parts) >= 2 and parts[0].lower() in MSFS_PROCESSES:
            try:
                return parts[0], int(parts[1])
            except ValueError:
                return parts[0], 0
    return None


def is_admin() -> Optional[bool]:
    try:
        import ctypes
        return bool(ctypes.windll.shell32.IsUserAnAdmin())
    except Exception:  # noqa: BLE001
        return None


def process_elevated(pid: int) -> Optional[bool]:
    """Is process ``pid`` elevated? Access denied while querying counts as elevated (it outranks us)."""
    if not pid:
        return None
    try:
        import ctypes
        from ctypes import wintypes
        k32, adv = ctypes.windll.kernel32, ctypes.windll.advapi32
        k32.OpenProcess.restype = wintypes.HANDLE
        h = k32.OpenProcess(0x1000, False, pid)          # PROCESS_QUERY_LIMITED_INFORMATION
        if not h:
            return True if ctypes.GetLastError() == 5 else None
        try:
            tok = wintypes.HANDLE()
            if not adv.OpenProcessToken(h, 0x0008, ctypes.byref(tok)):   # TOKEN_QUERY
                return True if ctypes.GetLastError() == 5 else None
            try:
                elev = wintypes.DWORD()
                ret = wintypes.DWORD()
                if not adv.GetTokenInformation(tok, 20, ctypes.byref(elev), ctypes.sizeof(elev),
                                               ctypes.byref(ret)):    # TokenElevation
                    return None
                return bool(elev.value)
            finally:
                k32.CloseHandle(tok)
        finally:
            k32.CloseHandle(h)
    except Exception:  # noqa: BLE001
        return None


def dll_bitness(path: Optional[str]) -> Optional[int]:
    """32 or 64 from the PE header, None if unreadable."""
    if not path:
        return None
    try:
        with open(path, "rb") as f:
            head = f.read(4096)
        off = struct.unpack_from("<I", head, 0x3C)[0]
        machine = struct.unpack_from("<H", head, off + 4)[0]
        return {0x14C: 32, 0x8664: 64, 0xAA64: 64}.get(machine)
    except (OSError, struct.error):
        return None


def python_bitness() -> int:
    return 64 if sys.maxsize > 2 ** 32 else 32


def _has_package() -> bool:
    import importlib.util
    try:
        return importlib.util.find_spec("SimConnect") is not None
    except (ImportError, ValueError):
        return False


def _make_backend(dll: Optional[str], timeout: float):
    from .msfs import PackageBackend
    return PackageBackend(open_timeout=timeout, dll_candidates=[dll])


def _dll_candidates() -> list:
    from .msfs import simconnect_dll_candidates
    return simconnect_dll_candidates()


def _bundled_dll() -> Optional[str]:
    try:
        import importlib.util
        spec = importlib.util.find_spec("SimConnect")
        if spec and spec.submodule_search_locations:
            p = os.path.join(list(spec.submodule_search_locations)[0], "SimConnect.dll")
            return p if os.path.isfile(p) else None
    except Exception:  # noqa: BLE001
        pass
    return None


def _result(code: str, details: dict, aircraft: str = "", detail: str = "") -> ProbeResult:
    msg, hint = _MSG[code]
    d = dict(details)
    if detail:
        d["detail"] = detail
    return ProbeResult(ok=code == OK, code=code, message=msg, hint=hint, aircraft=aircraft, details=d)


def probe_connection(timeout: float = 15.0, deps: Optional[dict] = None,
                     progress: Optional[Callable[[], None]] = None) -> ProbeResult:
    """Diagnose and prove the MSFS connection. Never raises, never blocks longer than ~timeout + a few s.

    ``deps`` keys (all optional, for tests): find_msfs() -> (name,pid)|None, me_admin() -> bool|None,
    proc_admin(pid) -> bool|None, has_package() -> bool, dll_candidates() -> list[str|None],
    bundled_dll() -> str|None, bits(path) -> int|None, py_bits() -> int,
    make_backend(dll, timeout) -> backend (open/define/read_string/close), clock, sleep.
    ``progress`` is called between attempts (the wizard prints dots)."""
    d = dict(find_msfs=find_msfs_process, me_admin=is_admin, proc_admin=process_elevated,
             has_package=_has_package, dll_candidates=_dll_candidates, bundled_dll=_bundled_dll,
             bits=dll_bitness, py_bits=python_bitness, make_backend=_make_backend,
             clock=time.monotonic, sleep=time.sleep)
    d.update(deps or {})
    details: dict = {}
    try:
        proc = d["find_msfs"]()
        if not proc:
            return _result(NO_MSFS, details)
        details["msfs_process"] = proc[0]
        me = d["me_admin"]()
        ms = d["proc_admin"](proc[1])
        details["me_admin"], details["msfs_admin"] = me, ms
        mismatch = me is not None and ms is not None and bool(me) != bool(ms)

        if not d["has_package"]():
            return _result(NO_PACKAGE, details)
        pybits = d["py_bits"]()
        details["python_bits"] = pybits
        cands = [c for c in d["dll_candidates"]()]
        # real file or the bundled DLL (None in the list)
        paths = [c if c is not None else d["bundled_dll"]() for c in cands]
        paths = [p for p in paths if p]
        bad = [(p, d["bits"](p)) for p in paths if d["bits"](p) not in (None, pybits)]
        if paths:
            details["dll"], details["dll_bits"] = paths[0], d["bits"](paths[0])
        if paths and len(bad) == len(paths):
            details["dll"], details["dll_bits"] = bad[0]
            return _result(DLL_BAD, details, detail=f"Python {pybits} Bit, DLL {bad[0][1]} Bit")

        deadline = d["clock"]() + timeout
        last_code, last_err = REFUSED, ""
        tried: List[Optional[str]] = cands or [None]
        for dll in tried:
            left = deadline - d["clock"]()
            if left <= 0:
                break
            be = d["make_backend"](dll, max(1.0, min(left, 10.0)))
            try:
                be.open()
                if progress:
                    progress()
                try:
                    be.define([("PLANE ALTITUDE", "feet"), ("AIRSPEED INDICATED", "knots")])
                except Exception as e:  # noqa: BLE001
                    code = getattr(e, "code", "")
                    last_code, last_err = (NOT_IN_FLIGHT if code in ("not_in_flight", "") else ERROR), str(e)
                    break
                title = ""
                try:
                    title = be.read_string("TITLE") or be.read_string("ATC MODEL")
                except Exception as e:  # noqa: BLE001
                    last_err = str(e)
                if title:
                    return _result(OK, details, aircraft=title)
                last_code, last_err = NOT_IN_FLIGHT, last_err or "kein Flugzeugtitel lesbar"
                break
            except Exception as e:  # noqa: BLE001
                code = getattr(e, "code", "refused")
                last_code = {"dll": DLL_BAD, "refused": REFUSED, "no_open_reply": NO_OPEN_REPLY,
                             "not_in_flight": NOT_IN_FLIGHT}.get(code, REFUSED)
                last_err = str(e)
                if progress:
                    progress()
            finally:
                try:
                    be.close()
                except Exception:  # noqa: BLE001
                    pass
        if mismatch and last_code in (REFUSED, NO_OPEN_REPLY):
            return _result(PRIV_MISMATCH, details, detail=last_err)
        return _result(last_code, details, detail=last_err)
    except Exception as e:  # noqa: BLE001
        return _result(ERROR, details, detail=f"{type(e).__name__}: {e}")


def main(argv=None) -> int:
    """``python -m mfs_pilot.sim.probe [--json] [--timeout S]`` prints the diagnosis."""
    import argparse
    import json
    ap = argparse.ArgumentParser(prog="mfs_pilot.sim.probe")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--timeout", type=float, default=15.0)
    a = ap.parse_args(argv)
    res = probe_connection(a.timeout)
    print(json.dumps(res.as_dict()) if a.json else "\n".join(res.lines()))
    return 0 if res.ok else 1


if __name__ == "__main__":
    sys.exit(main())
