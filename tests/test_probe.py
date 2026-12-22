"""probe_connection with injected fakes (no MSFS, no DLL)."""
from mfs_pilot.sim import probe as P
from mfs_pilot.sim.msfs import SimConnectError


class FakeBE:
    def __init__(self, open_exc=None, define_exc=None, title="Cessna 172"):
        self.open_exc, self.define_exc, self.title = open_exc, define_exc, title
        self.closed = False

    def open(self):
        if self.open_exc:
            raise self.open_exc

    def define(self, v):
        if self.define_exc:
            raise self.define_exc
        return [True] * len(v)

    def read_string(self, n):
        return self.title

    def close(self):
        self.closed = True


def deps(be=None, **over):
    d = dict(find_msfs=lambda: ("FlightSimulator2024.exe", 42), me_admin=lambda: True,
             proc_admin=lambda pid: True, has_package=lambda: True, dll_candidates=lambda: ["C:/sdk.dll"],
             bundled_dll=lambda: None, bits=lambda p: 64, py_bits=lambda: 64,
             make_backend=lambda dll, t: be or FakeBE())
    d.update(over)
    return d


def test_ok_reads_title():
    r = P.probe_connection(5, deps())
    assert r.ok and r.code == P.OK and r.aircraft == "Cessna 172"
    assert any("Cessna" in l for l in r.lines())


def test_no_msfs():
    r = P.probe_connection(5, deps(find_msfs=lambda: None))
    assert not r.ok and r.code == P.NO_MSFS and r.hint


def test_missing_package_and_bad_bitness():
    assert P.probe_connection(5, deps(has_package=lambda: False)).code == P.NO_PACKAGE
    r = P.probe_connection(5, deps(bits=lambda p: 32))
    assert r.code == P.DLL_BAD and "32" in r.details["detail"]


def test_not_in_flight_when_define_fails():
    be = FakeBE(define_exc=SimConnectError("not_in_flight", "no SimVar answered"))
    r = P.probe_connection(5, deps(be))
    assert r.code == P.NOT_IN_FLIGHT and "Menue" in r.message and be.closed


def test_refused_and_privilege_mismatch():
    be = FakeBE(open_exc=SimConnectError("refused", "Open failed"))
    r = P.probe_connection(5, deps(be, me_admin=lambda: True, proc_admin=lambda pid: True))
    assert r.code == P.REFUSED
    r = P.probe_connection(5, deps(be, me_admin=lambda: False, proc_admin=lambda pid: True))
    assert r.code == P.PRIV_MISMATCH and r.details["msfs_admin"] is True


def test_no_open_reply_and_unexpected_error():
    be = FakeBE(open_exc=SimConnectError("no_open_reply", "silent"))
    assert P.probe_connection(5, deps(be)).code == P.NO_OPEN_REPLY
    assert P.probe_connection(5, deps(make_backend=lambda d, t: 1 / 0)).code == P.ERROR


def test_dll_load_error_code():
    be = FakeBE(open_exc=SimConnectError("dll", "WinError 193"))
    assert P.probe_connection(5, deps(be)).code == P.DLL_BAD


def test_dll_bitness_reads_pe(tmp_path):
    import struct
    f = tmp_path / "x.dll"
    b = bytearray(256)
    struct.pack_into("<I", b, 0x3C, 0x80)
    b[0x80:0x84] = b"PE\0\0"
    struct.pack_into("<H", b, 0x84, 0x8664)
    f.write_bytes(bytes(b))
    assert P.dll_bitness(str(f)) == 64
    assert P.dll_bitness(str(tmp_path / "none.dll")) is None
