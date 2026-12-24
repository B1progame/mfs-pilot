"""Coherent debugger client against a local fake server (no sim)."""
import base64
import hashlib
import json
import socket
import struct
import threading

import pytest

from mfs_pilot.ui import coherent as C

TEXT = ("ATC\nZurich Tower: runway 14, hold short\n1. Request taxi to runway\n2 - Cleared to land request\n"
        "Cessna 12, taxi to runway 14 via Alpha, hold short runway 14\n" + "x" * 200)


class FakeDebugger:
    """One thread, serves pagelist.json and the inspector WebSocket."""

    def __init__(self, pages=None, text=TEXT, mode="ok"):
        self.pages = [{"id": 3, "title": "VCockpit01"}, {"id": 7, "title": "ATC Panel"}] if pages is None else pages
        self.text, self.mode, self.requests = text, mode, []
        self.s = socket.socket()
        self.s.bind(("127.0.0.1", 0))
        self.s.listen(8)
        self.port = self.s.getsockname()[1]
        threading.Thread(target=self._serve, daemon=True).start()

    def close(self):
        self.s.close()

    def _serve(self):
        while True:
            try:
                c, _ = self.s.accept()
            except OSError:
                return
            with c:
                try:
                    self._client(c)
                except (OSError, ValueError):
                    pass

    @staticmethod
    def _frame(payload, opcode=1, fin=True):
        head = bytes([(0x80 if fin else 0) | opcode])
        n = len(payload)
        head += bytes([n]) if n < 126 else bytes([126]) + struct.pack("!H", n)
        return head + payload

    def _client(self, c):
        f = c.makefile("rb")
        line = f.readline().decode()
        headers = {}
        while True:
            h = f.readline().decode().strip()
            if not h:
                break
            k, _, v = h.partition(":")
            headers[k.lower()] = v.strip()
        path = line.split()[1]
        if path == "/pagelist.json":
            body = json.dumps(self.pages).encode()
            c.sendall(b"HTTP/1.1 200 OK\r\nContent-Length: %d\r\nConnection: close\r\n\r\n" % len(body) + body)
            return
        if self.mode == "refuse":
            c.sendall(b"HTTP/1.1 403 Forbidden\r\n\r\n")
            return
        accept = base64.b64encode(hashlib.sha1((headers["sec-websocket-key"] + C._GUID).encode()).digest())
        c.sendall(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nSec-WebSocket-Accept: "
                  + accept + b"\r\n\r\n")
        _, b1 = f.read(2)
        n = b1 & 0x7F
        if n == 126:
            n = struct.unpack("!H", f.read(2))[0]
        assert b1 & 0x80, "client frames must be masked"
        mask = f.read(4)
        msg = json.loads(bytes(b ^ mask[i & 3] for i, b in enumerate(f.read(n))))
        self.requests.append((path, msg))
        if self.mode == "close":
            c.sendall(self._frame(struct.pack("!H", 1000), opcode=8))
            return
        if self.mode == "silent":
            f.read(1)
            return
        result = {"result": {"type": "object", "value": {"title": "ATC", "url": "coui://atc", "text": self.text}}}
        if self.mode == "throw":
            result = {"result": {"type": "object"}, "wasThrown": True}
        reply = json.dumps({"id": 1, "result": result}).encode()
        out = self._frame(json.dumps({"method": "Console.messageAdded"}).encode())      # an event first
        out += self._frame(b"hi", opcode=9)                                             # a ping
        out += self._frame(reply[:40], fin=False) + self._frame(reply[40:], opcode=0)   # fragmented
        c.sendall(out)
        f.read(8)


@pytest.fixture
def server():
    made = []

    def make(**kw):
        made.append(FakeDebugger(**kw))
        return made[-1]

    yield make
    for s in made:
        s.close()


def test_reads_atc_view_and_separates_options(server, tmp_path):
    s = server()
    res = C.read_atc(port=s.port)
    assert res["reachable"] and res["error"] is None and res["unverified"]
    assert [v["title"] for v in res["views"]] == ["ATC Panel"]
    assert res["options"] == [(1, "Request taxi to runway"), (2, "Cleared to land request")]
    assert "taxi to runway 14 via Alpha" in res["clearance"] and "Request" not in res["clearance"]
    (path, msg), = s.requests
    assert path == "/devtools/inspector/7"
    assert msg["method"] == "Runtime.evaluate" and msg["params"]["returnByValue"]


def test_text_reader_writes_dump(server, tmp_path):
    out = tmp_path / "runs" / "coherent_dump.json"
    read = C.text_reader(out, port=server().port)
    assert "hold short runway 14" in read()
    assert json.loads(out.read_text(encoding="utf-8"))["pages"][1]["title"] == "ATC Panel"


def test_no_atc_view_reads_nothing(server):
    s = server(pages=[{"id": 1, "title": "EFB"}, {"id": 2, "title": "Watch"}])
    res = C.read_atc(port=s.port)
    assert res["reachable"] and res["clearance"] is None and "atc" in res["error"] and not s.requests


@pytest.mark.parametrize("mode,word", [("refuse", "403"), ("close", "geschlossen"), ("throw", "JavaScript"),
                                       ("silent", "Zeitueberschreitung")])
def test_errors_are_explained(server, mode, word):
    res = C.read_atc(port=server(mode=mode).port, timeout=1.0)
    assert res["clearance"] is None and word in res["error"]


def test_nothing_listening():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    res = C.read_atc(port=port)
    assert not res["reachable"] and "nichts antwortet" in res["error"]
    assert C.text_reader(port=port)() is None


def test_only_localhost():
    with pytest.raises(C.CoherentError):
        C.list_pages("example.com")
    with pytest.raises(C.CoherentError):
        C.evaluate(1, "1", host="10.0.0.1")
    with pytest.raises(C.CoherentError):
        C.evaluate("../x", "1")
