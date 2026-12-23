"""Phone control: crypto interop with the page, rejection rules, allowlist, off by default, local only."""
import base64
import http.client
import json
import secrets
import shutil
import subprocess
from pathlib import Path

import pytest

pytest.importorskip("cryptography")
pytest.importorskip("paho.mqtt.client")

from mfs_pilot.web import remote as R
from mfs_pilot.web.bus import StatusBus
from mfs_pilot.web.server import start_server

ROOT = Path(__file__).resolve().parents[1]
NODE = shutil.which("node")


class Clock:
    def __init__(self):
        self.t = 1_000_000.0

    def __call__(self):
        return self.t


@pytest.fixture
def bridge(tmp_path):
    clock = Clock()
    b = R.RemoteBridge(StatusBus(), path=tmp_path / "remote.json", keys_allowed=False, clock=clock)
    b.clock = clock
    b.key = secrets.token_bytes(32)
    b._open(b.key)
    return b


def msg(b, cmd, val=None, key=None, **over):
    m = {"v": 1, "id": secrets.token_hex(8), "t": b.clock(), "n": b.session, "cmd": cmd, **over}
    if val is not None:
        m["val"] = val
    return R.seal(key or b._k_in, b._topic + "/c", m)


def names(b):
    return [(c["name"], c["value"]) for c in b.bus.pop_commands()]


@pytest.mark.skipif(not NODE, reason="node not installed")
def test_python_and_page_crypto_interop(tmp_path):
    key = secrets.token_bytes(32)
    topic, out, back = R.derive(key)
    blob = R.seal(out, topic + "/s", {"hallo": "Höhe", "n": 1})
    js = """
const P = require(process.argv[1]);
(async () => {
  const [key, blob] = [process.argv[2], Buffer.from(process.argv[3], "base64")];
  const k = await P.derive(key.replace(/(.{4})/g, "$1 "));
  const got = await P.open(k.fromPc, k.topic + "/s", new Uint8Array(blob));
  const reply = await P.seal(k.toPc, k.topic + "/c", { got });
  let wrongTopic = false;
  try { await P.open(k.fromPc, k.topic + "/c", new Uint8Array(blob)); } catch (_) { wrongTopic = true; }
  const last = { v: 1, t: 1000, n: "a", seq: 5, s: {} };
  const checks = [P.checkStatus(last, null, 1001), P.checkStatus(last, last, 1001),
    P.checkStatus({ ...last, seq: 6 }, last, 1001), P.checkStatus(last, null, 5000),
    P.checkStatus({ ...last, n: "b", t: 999 }, last, 1001)];
  console.log(JSON.stringify({ topic: k.topic, reply: Buffer.from(reply).toString("base64"), wrongTopic, checks }));
})();
"""
    run = subprocess.run([NODE, "-e", js, str(ROOT / "docs" / "remote" / "crypto.js"), R.b64url(key),
                          base64.b64encode(blob).decode()], capture_output=True, text=True, timeout=30,
                         encoding="utf-8")
    assert run.returncode == 0, run.stderr
    res = json.loads(run.stdout)
    assert res["topic"] == topic and res["wrongTopic"]
    assert R.open_(back, topic + "/c", base64.b64decode(res["reply"])) == {"got": {"hallo": "Höhe", "n": 1}}
    assert res["checks"] == ["", "replay", "", "old", "replay"]


def test_rejects_wrong_key_stale_duplicate_session_oversize(bridge):
    b = bridge
    assert b.handle(msg(b, "pause", key=secrets.token_bytes(32))) == "bad"
    assert b.handle(msg(b, "pause", key=b._k_out)) == "bad"            # the other direction's key
    assert b.handle(b"x" * 40) == "bad"
    assert b.handle(b"x" * 2000) == "oversize"
    assert b.handle(msg(b, "pause", t=b.clock() - 31)) == "stale"
    assert b.handle(msg(b, "pause", t=b.clock() + 31)) == "stale"
    assert b.handle(msg(b, "pause", t=float("nan"))) == "stale"
    assert b.handle(msg(b, "pause", n="0" * 16)) == "session"
    assert names(b) == []
    once = msg(b, "pause")
    assert b.handle(once) == "ok" and b.handle(once) == "duplicate"
    b.clock.t += 31
    assert b.handle(once) == "stale"
    assert names(b) == [("pause", None)]
    b._reset_session()                                                  # app restarted
    assert b.handle(msg(b, "resume", n="f" * 16)) == "session"


def test_allowlist_and_same_commands_as_the_page(bridge):
    b = bridge
    for cmd in ("kill", "shell", "set_sim_rate_max", "skip_to_phase", "rescan", "__class__"):
        b.clock.t += 2
        assert b.handle(msg(b, cmd)) == "unknown"
    for bad in (3, "4", True, 128, None):
        b.clock.t += 2
        assert b.handle(msg(b, "sim_rate", bad)) == "bad_value"
    b.clock.t += 20
    for cmd, val in (("start", None), ("takeover", None), ("pause", None), ("resume", None), ("stop", None),
                     ("sim_rate", 4), ("sim_rate", "auto"), ("ack_alarm", "rate")):
        b.clock.t += 2
        assert b.handle(msg(b, cmd, val)) == "ok", cmd
    assert names(b) == [("start_flight", None), ("start_flight", "force"), ("pause", None), ("resume", None),
                        ("stop", None), ("set_sim_rate", 4.0), ("rate_mode", "auto")]
    assert b.handle(msg(b, "flaps_up")) == "no_sim"
    assert b.handle(msg(b, "enter")) == "demo"                          # demo never types into a game


def test_rate_limit_but_stop_always_works(bridge):
    b = bridge
    results = [b.handle(msg(b, "resume")) for _ in range(20)]
    assert results.count("ok") == 8 and results[-1] == "rate_limited"
    assert b.handle(msg(b, "stop")) == "ok"


def test_status_has_no_paths_or_names(bridge):
    b = bridge
    b.bus.set_session(status="error", message=r"C:\Users\someone\x.py failed")
    b.bus.set_mind({"now": r"Read C:\Users\someone\OneDrive\log.txt", "why": "climb"})
    b.bus.raise_alarm("x", "warn", "Error in /home/someone/a b/c.py")
    out = R.open_(b._k_out, b._topic + "/s", b.status_blob())
    assert "someone" not in json.dumps(out) and out["s"]["why"] == "climb" and out["n"] == b.session


def test_off_by_default(tmp_path):
    b = R.RemoteBridge(StatusBus(), path=tmp_path / "remote.json")
    assert b.info()["enabled"] is False and "key" not in b.info()
    assert b.start() is False and not (tmp_path / "remote.json").exists()
    (tmp_path / "remote.json").write_text('{"enabled": "yes"}', "utf-8")
    assert b.start() is False


def test_endpoint_is_local_only_and_toggles(tmp_path, monkeypatch):
    monkeypatch.setattr(R.RemoteBridge, "_connect", lambda self: type(
        "C", (), {"disconnect": lambda s: None, "loop_stop": lambda s: None})())
    bridge = R.RemoteBridge(StatusBus(), path=tmp_path / "remote.json")
    h = start_server(bridge.bus, port=0, remote=bridge)
    host = f"127.0.0.1:{h.port}"

    def post(action, **headers):
        head = {"Content-Type": "application/json", "X-MFS-Local": "1", "Host": host, **headers}
        c = http.client.HTTPConnection("127.0.0.1", h.port, timeout=5)
        c.request("POST", "/api/remote", json.dumps({"action": action}),
                  {k: v for k, v in head.items() if v is not None})
        r = c.getresponse()
        return r.status, json.loads(r.read())

    try:
        for bad in ({"Origin": "https://evil.example"}, {"Origin": "http://localhost:1234"}, {"Origin": "null"},
                    {"Host": f"evil.example:{h.port}"}, {"X-MFS-Local": None},
                    {"Content-Type": "text/plain"}, {"Sec-Fetch-Site": "cross-site"}):
            code, body = post("on", **bad)
            assert code == 403 and "key" not in body, bad
        assert not (tmp_path / "remote.json").exists()
        code, body = post("status", Origin=f"http://{host}")
        assert code == 200 and body["enabled"] is False and "key" not in body
        code, body = post("on")
        assert code == 200 and body["enabled"] and len(R.parse_key(body["key"])) == 32
        first = body["key"]
        assert post("new_key")[1]["key"] != first
        code, body = post("off")
        assert body["enabled"] is False and "key" not in body
        assert post("rm -rf")[0] == 400
    finally:
        h.stop()


def test_divert_is_on_the_bus_and_the_phone():
    from mfs_pilot.web.bus import COMMANDS
    from mfs_pilot.web.remote import SIMPLE, phone_status
    assert "divert" in COMMANDS and SIMPLE["divert"] == ("divert", None)
    snap = {"session": {"status": "running"}, "state": {"on_ground": False, "alt_msl_ft": 8360.0, "alt_ind_ft": 8800.0}}
    assert phone_status(snap)["divert_ok"] and phone_status(snap)["alt"] == 8800.0
