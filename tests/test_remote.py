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


class FakeClient:
    def __init__(self):
        self.topics, self.sent = set(), []

    def subscribe(self, t):
        self.topics.add(t)

    def unsubscribe(self, t):
        self.topics.discard(t)

    def publish(self, t, blob):
        self.sent.append((t, blob))
        return type("I", (), {"wait_for_publish": lambda s, n: None})()

    def disconnect(self):
        pass

    def loop_stop(self):
        pass


@pytest.fixture
def bridge(tmp_path, monkeypatch):
    clock = Clock()
    fake = FakeClient()
    monkeypatch.setattr(R.RemoteBridge, "_connect", lambda self: fake)
    monkeypatch.setattr(R.RemoteBridge, "_run", lambda self, halt: None)
    b = R.RemoteBridge(StatusBus(), path=tmp_path / "remote.json", keys_allowed=False, clock=clock)
    b.clock, b.fake = clock, fake
    b.set_enabled(True)
    b._connected = True
    assert b.add_device() == ""
    b.ident, b.link = next(iter(b._links.items()))
    return b


def msg(b, cmd, val=None, key=None, link=None, **over):
    link = link or b.link
    m = {"v": 1, "id": secrets.token_hex(8), "t": b.clock(), "n": link.session, "cmd": cmd, **over}
    if val is not None:
        m["val"] = val
    return R.seal(key or link.k_in, link.topic + "/c", m)


def do(b, cmd, val=None, key=None, **over):
    return b.handle(b.ident, msg(b, cmd, val, key, **over))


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
    assert do(b, "pause", key=secrets.token_bytes(32)) == "bad"
    assert do(b, "pause", key=b.link.k_out) == "bad"                    # the other direction's key
    assert b.handle(b.ident, b"x" * 40) == "bad"
    assert b.handle(b.ident, b"x" * 2000) == "oversize"
    assert do(b, "pause", t=b.clock() - 31) == "stale"
    assert do(b, "pause", t=b.clock() + 31) == "stale"
    assert do(b, "pause", t=float("nan")) == "stale"
    assert do(b, "pause", n="0" * 16) == "session"
    assert names(b) == []
    once = msg(b, "pause")
    assert b.handle(b.ident, once) == "ok" and b.handle(b.ident, once) == "duplicate"
    b.clock.t += 31
    assert b.handle(b.ident, once) == "stale"
    assert names(b) == [("pause", None)]
    b.close()                                                           # app restarted
    b.start()
    b.link = b._links[b.ident]
    assert do(b, "resume", n="f" * 16) == "session"


def test_allowlist_and_same_commands_as_the_page(bridge):
    b = bridge
    for cmd in ("kill", "shell", "set_sim_rate_max", "skip_to_phase", "rescan", "__class__"):
        b.clock.t += 2
        assert do(b, cmd) == "unknown"
    for bad in (3, "4", True, 128, None):
        b.clock.t += 2
        assert do(b, "sim_rate", bad) == "bad_value"
    b.clock.t += 20
    for cmd, val in (("start", None), ("takeover", None), ("pause", None), ("resume", None), ("stop", None),
                     ("sim_rate", 4), ("sim_rate", "auto"), ("ack_alarm", "rate")):
        b.clock.t += 2
        assert do(b, cmd, val) == "ok", cmd
    assert names(b) == [("start_flight", None), ("start_flight", "force"), ("pause", None), ("resume", None),
                        ("stop", None), ("set_sim_rate", 4.0), ("rate_mode", "auto")]
    assert do(b, "flaps_up") == "no_sim"
    assert do(b, "enter") == "demo"                                     # demo never types into a game


def test_rate_limit_is_per_device_and_stop_always_works(bridge):
    b = bridge
    results = [do(b, "resume") for _ in range(20)]
    assert results.count("ok") == 8 and results[-1] == "rate_limited"
    assert do(b, "stop") == "ok"
    b.add_device()
    other = next(v for k, v in b._links.items() if k != b.ident)
    ident = next(k for k in b._links if k != b.ident)
    assert b.handle(ident, msg(b, "resume", link=other)) == "ok"


def test_qr_holds_the_pairing_url(bridge):
    pytest.importorskip("segno")
    cv2, np = pytest.importorskip("cv2"), pytest.importorskip("numpy")
    p = bridge.info()["pairing"]
    assert p["url"] == R.PAGE_URL + "#pair=" + p["key"] and R.parse_key(p["key"]) == bridge.link.key
    png = base64.b64decode(p["qr"].split(",", 1)[1])
    img = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_GRAYSCALE)
    assert cv2.QRCodeDetector().detectAndDecode(img)[0] == p["url"]


def test_add_and_expire(bridge):
    b = bridge
    info = b.info()
    assert info["devices"] == [] and info["pairing"]["id"] == b.ident
    assert b.fake.topics == {b.link.topic + "/c"}
    assert b.add_device() == ""                        # replaces the open code
    assert len(b._links) == 1 and b.ident not in b._links
    topic = next(iter(b._links.values())).topic
    assert b.fake.topics == {topic + "/c"}
    b.clock.t += 299
    assert b.info()["pairing"]["expires_in"] == 1
    b.clock.t += 1
    info = b.info()
    assert "pairing" not in info and info["devices"] == [] and b._links == {} and b.fake.topics == set()
    assert json.loads(b.path.read_text("utf-8"))["devices"] == []


def test_two_devices_remove_one(bridge):
    b = bridge
    assert do(b, "hello", "  iPhone\x00\n" + "x" * 80) == "ok"
    first, link1 = b.ident, b.link
    assert "pairing" not in b.info()                                    # used: QR hidden, key never again
    assert b.add_device() == ""
    second = next(k for k in b._links if k != first)
    link2 = b._links[second]
    assert link2.topic != link1.topic and link2.k_in != link1.k_in
    assert b.receive(link2.topic + "/c", msg(b, "hello", "iPad", link=link2)) == "ok"
    b.clock.t += 400                                                    # confirmed devices do not expire
    devs = b.info()["devices"]
    assert [d["name"] for d in devs] == [("iPhone" + "x" * 80)[:30], "iPad"]
    assert "key" not in json.dumps(devs) and not any(d["online"] for d in devs)

    old = msg(b, "pause", link=link1)
    b.fake.sent.clear()
    b.remove(first)
    topic, blob = b.fake.sent[-1]
    assert topic == link1.topic + "/s" and R.open_(link1.k_out, topic, blob)["s"] == {"off": True, "removed": True}
    assert link1.topic + "/c" not in b.fake.topics
    assert b.handle(first, old) == "off" and b.receive(link1.topic + "/c", old) == "off" and names(b) == []
    assert b.handle(second, msg(b, "pause", link=link1)) == "bad"
    assert b.handle(second, msg(b, "pause", link=link2)) == "ok"
    b.remove()
    assert b._links == {} and b.info()["devices"] == []


def test_at_most_eight_devices(bridge):
    b = bridge
    for i in range(R.MAX_DEVICES):
        ident = b.info()["pairing"]["id"]
        assert b.handle(ident, msg(b, "hello", "d", link=b._links[ident])) == "ok"
        assert b.add_device() == ("" if i < R.MAX_DEVICES - 1 else "full")


def test_old_single_key_becomes_device_1(tmp_path):
    key = secrets.token_bytes(32)
    path = tmp_path / "remote.json"
    path.write_text(json.dumps({"enabled": True, "key": R.b64url(key)}), "utf-8")
    b = R.RemoteBridge(StatusBus(), path=path)
    info = b.info()
    assert info["enabled"] and [d["name"] for d in info["devices"]] == ["Gerät 1"]
    b.set_enabled(False)
    saved = json.loads(path.read_text("utf-8"))
    assert saved["devices"][0]["key"] == R.b64url(key) and "key" not in saved


def test_status_has_no_paths_or_names(bridge):
    b = bridge
    b.bus.set_session(status="error", message=r"C:\Users\someone\x.py failed")
    b.bus.set_mind({"now": r"Read C:\Users\someone\OneDrive\log.txt", "why": "climb"})
    b.bus.raise_alarm("x", "warn", "Error in /home/someone/a b/c.py")
    out = R.open_(b.link.k_out, b.link.topic + "/s", b.status_blob(b.link))
    assert "someone" not in json.dumps(out) and out["s"]["why"] == "climb" and out["n"] == b.link.session


def test_off_by_default(tmp_path):
    b = R.RemoteBridge(StatusBus(), path=tmp_path / "remote.json")
    assert b.info()["enabled"] is False and b.info()["devices"] == [] and b.add_device() == "off"
    assert b.start() is False and not (tmp_path / "remote.json").exists()
    (tmp_path / "remote.json").write_text('{"enabled": "yes"}', "utf-8")
    assert b.start() is False


def test_endpoint_is_local_only_and_toggles(tmp_path, monkeypatch):
    monkeypatch.setattr(R.RemoteBridge, "_connect", lambda self: FakeClient())
    bridge = R.RemoteBridge(StatusBus(), path=tmp_path / "remote.json")
    h = start_server(bridge.bus, port=0, remote=bridge)
    host = f"127.0.0.1:{h.port}"

    def post(action, ident=None, **headers):
        head = {"Content-Type": "application/json", "X-MFS-Local": "1", "Host": host, **headers}
        c = http.client.HTTPConnection("127.0.0.1", h.port, timeout=5)
        c.request("POST", "/api/remote", json.dumps({"action": action, "id": ident}),
                  {k: v for k, v in head.items() if v is not None})
        r = c.getresponse()
        return r.status, json.loads(r.read())

    try:
        for bad in ({"Origin": "https://evil.example"}, {"Origin": "http://localhost:1234"}, {"Origin": "null"},
                    {"Host": f"evil.example:{h.port}"}, {"X-MFS-Local": None},
                    {"Content-Type": "text/plain"}, {"Sec-Fetch-Site": "cross-site"}):
            code, body = post("on", **bad)
            assert code == 403 and "devices" not in body, bad
        assert not (tmp_path / "remote.json").exists()
        code, body = post("status", Origin=f"http://{host}")
        assert code == 200 and body["enabled"] is False and "pairing" not in body
        assert post("add")[0] == 409
        code, body = post("on")
        assert code == 200 and body["enabled"] and body["devices"] == [] and "pairing" not in body
        code, body = post("add")
        assert code == 200 and len(R.parse_key(body["pairing"]["key"])) == 32
        assert post("remove")[0] == 400
        assert "pairing" not in post("remove", body["pairing"]["id"])[1]
        post("add")
        assert "pairing" not in post("remove_all")[1]
        post("add")
        code, body = post("off")
        assert body["enabled"] is False and "pairing" not in body
        assert post("new_key")[0] == 400 and post("rm -rf")[0] == 400
    finally:
        h.stop()


def test_divert_is_on_the_bus_and_the_phone():
    from mfs_pilot.web.bus import COMMANDS
    from mfs_pilot.web.remote import SIMPLE, phone_status
    assert "divert" in COMMANDS and SIMPLE["divert"] == ("divert", None)
    snap = {"session": {"status": "running"}, "state": {"on_ground": False, "alt_msl_ft": 8360.0, "alt_ind_ft": 8800.0}}
    assert phone_status(snap)["divert_ok"] and phone_status(snap)["alt"] == 8800.0
