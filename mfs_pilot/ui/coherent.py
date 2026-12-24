"""Read-only client for the Coherent GT debugger of MSFS (localhost:19999).

UNVERIFIED against the real simulator: written from the protocol notes of
github.com/oasis1701/msfs-blind-assist (``GET /pagelist.json``, then a WebSocket to
``/devtools/inspector/<id>`` speaking DevTools ``Runtime.evaluate``) and tested only against a fake
server. The name of the MSFS 2024 ATC view and its markup are not known: pages whose title or URL
contain "atc" are read, and everything found is dumped to ``runs/coherent_dump.json`` for study.

Read-only: the only script ever evaluated is ``ATC_JS``, which reads text. It never clicks.
One connection per read, closed at once (the debugger allows one client per view).

Diagnose by hand: ``python -m mfs_pilot.ui.coherent``
"""
from __future__ import annotations

import base64
import hashlib
import http.client
import json
import logging
import os
import re
import socket
import struct
import time
from pathlib import Path
from typing import Callable, Optional

log = logging.getLogger("mfs_pilot.coherent")

HOST, PORT = "127.0.0.1", 19999
LOCAL_HOSTS = ("127.0.0.1", "localhost", "::1")
MAX_BYTES = 4 * 1024 * 1024
_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

# ES5 only (the game's engine is old). Visible text of the view, line by line.
ATC_JS = """(function () {
  var body = document.body;
  var text = body ? (body.innerText || body.textContent || "") : "";
  return {title: document.title, url: String(location.href), text: String(text).slice(0, 20000)};
})()"""

_ATC_NAME = re.compile(r"(?<![A-Za-z])[Aa][Tt][Cc]|(?<![Ww])ATC|Atc(?![a-z])")     # not "Watch"
_OPTION = re.compile(r"^\s*([0-9])\s*[.):\-]?\s+(\S.*)$")
_CLEARANCE = re.compile(r"cleared|taxi to|taxi via|hold short|line up|contact |squawk|climb|descend|fly heading|"
                        r"unable|negative|approved|denied|genehmigt|abgelehnt|"
                        r"freigegeben|rollen sie|halten sie|kontaktieren|steigen sie|sinken sie", re.I)


class CoherentError(Exception):
    """Anything that kept us from reading; the message says what to check."""


def _check_host(host: str) -> None:
    if host not in LOCAL_HOSTS:
        raise CoherentError(f"nur localhost erlaubt, nicht {host!r}")


def list_pages(host: str = HOST, port: int = PORT, timeout: float = 1.0) -> list:
    """The views the debugger offers: dicts with at least ``id`` and ``title``."""
    _check_host(host)
    c = http.client.HTTPConnection(host, port, timeout=timeout)
    try:
        c.request("GET", "/pagelist.json")
        r = c.getresponse()
        body = r.read(MAX_BYTES)
        if r.status != 200:
            raise CoherentError(f"pagelist.json: HTTP {r.status} - ist Port {port} wirklich der Debugger?")
        pages = json.loads(body.decode("utf-8", "replace"))
    except (OSError, http.client.HTTPException) as e:
        raise CoherentError(f"nichts antwortet auf {host}:{port} ({type(e).__name__}) - MSFS laeuft nicht "
                            "oder der Coherent-Debugger ist aus (ggf. Developer Mode einschalten).") from e
    except ValueError as e:
        raise CoherentError(f"pagelist.json ist kein JSON ({e})") from e
    finally:
        c.close()
    if not isinstance(pages, list):
        raise CoherentError("pagelist.json hat ein unerwartetes Format")
    return [p for p in pages if isinstance(p, dict) and "id" in p]


def atc_pages(pages: list) -> list:
    return [p for p in pages if _ATC_NAME.search(f"{p.get('title', '')} {p.get('url', '')}")]


class _Socket:
    """Just enough WebSocket (RFC 6455) for one request and its answer."""

    def __init__(self, host: str, port: int, path: str, timeout: float):
        self.deadline = time.monotonic() + timeout
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.buf = b""
        try:
            key = base64.b64encode(os.urandom(16)).decode()
            self.s.sendall((f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n"
                            f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
                            "Sec-WebSocket-Version: 13\r\n\r\n").encode())
            while b"\r\n\r\n" not in self.buf:
                if len(self.buf) > 65536:
                    raise CoherentError("WebSocket-Antwort zu lang")
                self._fill()
            head, self.buf = self.buf.split(b"\r\n\r\n", 1)
            lines = head.decode("latin-1").split("\r\n")
            if " 101 " not in lines[0] + " ":
                raise CoherentError(f"Debugger lehnt die Verbindung ab: {lines[0]} "
                                    "(haelt ein anderes Programm diese Ansicht?)")
            want = base64.b64encode(hashlib.sha1((key + _GUID).encode()).digest()).decode()
            got = {k.strip().lower(): v.strip() for k, _, v in (x.partition(":") for x in lines[1:])}
            if got.get("sec-websocket-accept", want) != want:
                raise CoherentError("falsche WebSocket-Antwort")
        except BaseException:
            self.s.close()
            raise

    def _fill(self) -> None:
        left = self.deadline - time.monotonic()
        if left <= 0:
            raise socket.timeout()
        self.s.settimeout(left)
        data = self.s.recv(65536)
        if not data:
            raise CoherentError("Debugger hat die Verbindung geschlossen - nur ein Programm pro Ansicht; "
                                "anderes Werkzeug beenden.")
        self.buf += data

    def _take(self, n: int) -> bytes:
        while len(self.buf) < n:
            self._fill()
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def send(self, payload: bytes, opcode: int = 1) -> None:
        n = len(payload)
        if n < 126:
            head = struct.pack("!BB", 0x80 | opcode, 0x80 | n)
        elif n < 65536:
            head = struct.pack("!BBH", 0x80 | opcode, 0x80 | 126, n)
        else:
            head = struct.pack("!BBQ", 0x80 | opcode, 0x80 | 127, n)
        mask = os.urandom(4)
        self.s.sendall(head + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(payload)))

    def recv(self) -> bytes:
        """The next complete text message."""
        message = b""
        while True:
            b0, b1 = self._take(2)
            opcode, n = b0 & 0x0F, b1 & 0x7F
            if n == 126:
                n = struct.unpack("!H", self._take(2))[0]
            elif n == 127:
                n = struct.unpack("!Q", self._take(8))[0]
            if n + len(message) > MAX_BYTES:
                raise CoherentError("Antwort zu gross")
            mask = self._take(4) if b1 & 0x80 else None
            data = self._take(n)
            if mask:
                data = bytes(b ^ mask[i & 3] for i, b in enumerate(data))
            if opcode == 8:
                raise CoherentError("Debugger hat die Ansicht geschlossen (schon von einem anderen "
                                    "Programm belegt?)")
            if opcode == 9:
                self.send(data, opcode=10)
                continue
            if opcode == 10:
                continue
            message += data
            if b0 & 0x80:
                return message

    def close(self) -> None:
        try:
            self.send(struct.pack("!H", 1000), opcode=8)
        except OSError:
            pass
        self.s.close()


def evaluate(page_id, expression: str, host: str = HOST, port: int = PORT, timeout: float = 5.0):
    """Value of ``expression`` in the view ``page_id``."""
    _check_host(host)
    try:
        path = f"/devtools/inspector/{int(page_id)}"
    except (TypeError, ValueError) as e:
        raise CoherentError(f"ungueltige Seiten-Id {page_id!r}") from e
    try:
        ws = _Socket(host, port, path, timeout)
        try:
            ws.send(json.dumps({"id": 1, "method": "Runtime.evaluate", "params": {
                "expression": expression, "returnByValue": True, "awaitPromise": True}}).encode())
            for _ in range(80):                       # events may come first
                reply = json.loads(ws.recv().decode("utf-8", "replace"))
                if isinstance(reply, dict) and reply.get("id") == 1:
                    break
            else:
                raise CoherentError("keine Antwort auf Runtime.evaluate")
        finally:
            ws.close()
    except socket.timeout as e:
        raise CoherentError(f"Zeitueberschreitung nach {timeout:.0f} s") from e
    except OSError as e:
        raise CoherentError(f"Verbindung verloren ({type(e).__name__}: {e})") from e
    except ValueError as e:
        raise CoherentError(f"Antwort ist kein JSON ({e})") from e
    if "error" in reply:
        raise CoherentError(f"Debugger-Fehler: {reply['error']}")
    result = reply.get("result") or {}
    if result.get("wasThrown") or result.get("exceptionDetails"):
        raise CoherentError(f"JavaScript-Fehler: {result.get('exceptionDetails') or result.get('result')}")
    return (result.get("result") or {}).get("value")


def split_atc_text(text: str) -> tuple:
    """Visible text -> (menu options [(index, text)], clearance-like lines). Guesswork, unverified."""
    options, messages = [], []
    for line in (text or "").splitlines():
        line = line.strip()
        m = _OPTION.match(line)
        if m:                                   # what we could SAY is never something ATC told us
            options.append((int(m.group(1)), m.group(2)))
        elif _CLEARANCE.search(line):
            messages.append(line)
    return options, messages


def read_atc(host: str = HOST, port: int = PORT, timeout: float = 5.0) -> dict:
    """Never raises. -> {reachable, error, pages, views, options, clearance}."""
    out = {"reachable": False, "error": None, "pages": [], "views": [], "options": [], "clearance": None,
           "unverified": True}
    try:
        pages = list_pages(host, port, timeout=min(timeout, 1.0))
    except CoherentError as e:
        out["error"] = str(e)
        return out
    out["reachable"], out["pages"] = True, pages
    wanted = atc_pages(pages)
    if not wanted:
        out["error"] = "keine Ansicht mit 'atc' im Namen - Seitenliste im Dump ansehen"
    messages: list = []
    for p in wanted:
        view = {"id": p["id"], "title": p.get("title")}
        try:
            got = evaluate(p["id"], ATC_JS, host, port, timeout)
            view["result"] = got
            options, lines = split_atc_text((got or {}).get("text", "") if isinstance(got, dict) else "")
            out["options"] += options
            messages += lines
        except CoherentError as e:
            view["error"] = out["error"] = str(e)
        out["views"].append(view)
    if messages:
        out["clearance"] = " ".join(messages[-2:])     # the newest ones; older history would mislead
    return out


def dump(result: dict, path) -> None:
    try:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(result, indent=1, ensure_ascii=False), encoding="utf-8")
    except OSError as e:
        log.warning("coherent dump: %s", e)


def text_reader(dump_path=None, host: str = HOST, port: int = PORT) -> Callable[[], Optional[str]]:
    """Clearance text for ``MenuAtc``; None whenever the debugger does not answer."""
    last = [None]

    def read() -> Optional[str]:
        res = read_atc(host, port)
        if res["error"] != last[0]:
            last[0] = res["error"]
            if res["error"]:
                log.info("Coherent (unverified): %s", res["error"])
        if not res["reachable"]:
            return None
        if dump_path:
            dump(res, dump_path)
        if res["clearance"]:
            log.info("Coherent clearance (unverified): %s", res["clearance"])
        return res["clearance"]

    return read


def main() -> int:
    path = Path(__file__).resolve().parents[2] / "runs" / "coherent_dump.json"
    res = read_atc()
    if res["reachable"] and not res["views"]:      # ATC view not recognised: keep every view's text for study
        for p in res["pages"]:
            try:
                p["result"] = evaluate(p["id"], ATC_JS)
            except CoherentError as e:
                p["error"] = str(e)
    dump(res, path)
    print(f"reachable={res['reachable']} pages={len(res['pages'])} atc_views={len(res['views'])} "
          f"options={len(res['options'])}")
    for p in res["pages"]:
        print(f"  {p['id']}: {p.get('title')}")
    print(f"clearance: {res['clearance']}\nerror: {res['error']}\ndump: runs/{path.name}")
    return 0 if res["reachable"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
