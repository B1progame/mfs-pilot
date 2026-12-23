import http.client
import json
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import pytest

from mfs_pilot.types import Phase, State
from mfs_pilot.ui import intercom
from mfs_pilot.web import extras
from mfs_pilot.web.bus import StatusBus
from mfs_pilot.web.server import start_server


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def served():
    bus = StatusBus()
    h = start_server(bus, port=free_port())
    yield bus, h
    h.stop()


def req(h, method, path, body=None, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", h.port, timeout=5)
    c.request(method, path, body=body, headers=headers or {})
    r = c.getresponse()
    data = r.read()
    c.close()
    return r.status, data


def test_ring_buffers():
    bus = StatusBus(sample_capacity=5, event_capacity=3, sample_interval_s=0.0)
    for i in range(10):
        bus.publish(State(t=i, alt_msl_ft=i), Phase.CLIMB, {"a": 1})
        bus.push_event("info", f"e{i}")
    snap = bus.get_snapshot()
    assert len(snap["samples"]) == 5 and snap["samples"][-1]["alt"] == 9
    assert [e["text"] for e in snap["events"]] == ["e7", "e8", "e9"]
    assert snap["phase"] == "climb" and snap["connected"]


def test_default_capacities():
    bus = StatusBus(sample_interval_s=0.0)
    for i in range(700):
        bus.publish(State(), Phase.CRUISE)
        bus.push_event("bogus", "x")
    s = bus.get_snapshot()
    assert len(s["samples"]) == 600 and len(s["events"]) == 200
    assert s["events"][0]["level"] == "info"


def test_commands():
    bus = StatusBus()
    bus.push_command("pause")
    bus.push_command("set_sim_rate_max", "4")
    bus.push_command("skip_to_phase", "none")
    assert bus.get_snapshot()["paused"]
    cmds = bus.pop_commands()
    assert [c["name"] for c in cmds] == ["pause", "set_sim_rate_max", "skip_to_phase"]
    assert cmds[1]["value"] == 4.0 and cmds[2]["value"] is None
    assert bus.pop_commands() == []
    with pytest.raises(ValueError):
        bus.push_command("explode")
    with pytest.raises(ValueError):
        bus.push_command("set_sim_rate_max", 0)


def test_offline_snapshot():
    s = StatusBus().get_snapshot()
    assert s["connected"] is False and s["state"] == {}


def test_serves_index(served):
    _, h = served
    st, body = req(h, "GET", "/")
    assert st == 200 and b"<canvas" in body and b"EventSource" in body
    assert req(h, "GET", "/nope")[0] == 404


def test_snapshot_schema(served):
    bus, h = served
    bus.publish(State(ias_kt=90.0, lat=47.1, lon=8.2), Phase.TAKEOFF, {"mode": "roll"}, {"capabilities": {"autopilot": True}})
    bus.set_career_stats(credits_session=1200, flights=1)
    st, body = req(h, "GET", "/api/snapshot")
    j = json.loads(body)
    assert st == 200
    for k in ("connected", "phase", "paused", "state", "controller", "setup", "career", "plan", "events", "samples", "sim_rate_max"):
        assert k in j
    assert j["state"]["ias_kt"] == 90.0 and "raw" not in j["state"]
    assert j["setup"]["capabilities"] == {"autopilot": True}
    assert j["career"]["history"][0][1] == 1200.0


def test_post_command(served):
    bus, h = served
    st, body = req(h, "POST", "/api/command", json.dumps({"name": "stop"}), {"Content-Type": "application/json"})
    assert st == 200 and json.loads(body)["ok"]
    assert bus.pop_commands()[0]["name"] == "stop"
    assert req(h, "POST", "/api/command", json.dumps({"name": "bad"}), {"Content-Type": "application/json"})[0] == 400
    assert req(h, "POST", "/api/command", "{}", {"Origin": "http://evil.example"})[0] == 403


def test_sse_demo():
    bus = StatusBus()
    h = start_server(bus, port=free_port(), demo=True)
    try:
        c = http.client.HTTPConnection("127.0.0.1", h.port, timeout=5)
        c.request("GET", "/api/stream")
        r = c.getresponse()
        assert r.status == 200 and "text/event-stream" in r.getheader("Content-Type")
        msgs = []
        deadline = time.time() + 5
        while len(msgs) < 3 and time.time() < deadline:
            line = r.fp.readline().decode()
            if line.startswith("data: "):
                msgs.append(json.loads(line[6:]))
        c.close()
        assert len(msgs) >= 3
        assert all("snap" in m for m in msgs)
        assert any(m["snap"]["connected"] and m["snap"]["phase"] for m in msgs)
        assert any(m.get("plan") for m in msgs)
    finally:
        h.stop()


def test_passenger_fields_over_http(served):
    bus, h = served
    for body in ({"name": "set_sim_rate", "value": 0.5}, {"name": "rate_mode", "value": "auto"},
                 {"name": "start_flight"}):
        st, _ = req(h, "POST", "/api/command", json.dumps(body), {"Content-Type": "application/json"})
        assert st == 200
    assert req(h, "POST", "/api/command", json.dumps({"name": "set_sim_rate", "value": 0.01}),
               {"Content-Type": "application/json"})[0] == 400
    bus.raise_alarm("x", "warn", "careful")
    j = json.loads(req(h, "GET", "/api/snapshot")[1])
    for k in ("rate", "alarms", "session", "scan", "progress"):
        assert k in j
    assert j["alarms"][0]["text"] == "careful" and j["rate"]["mode"] == "auto"
    assert [c["name"] for c in bus.pop_commands()] == ["set_sim_rate", "rate_mode", "start_flight"]


# ---- dashboard pages: flights, aircraft, logs, manual actions ----------------------
def _write_run(d, name, records):
    (d / name).write_text("\n".join(json.dumps(r) for r in records), encoding="utf-8")


def test_recent_flights_reads_logs_and_skips_demo(tmp_path):
    meta = {"k": "meta", "wall": 1.0, "origin": "AAAA", "destination": "BBBB", "aircraft": "C172"}
    _write_run(tmp_path, "auto.jsonl", [meta, {"k": "sample", "t": 10.0}, {"k": "sample", "t": 70.0},
                                        {"k": "touchdown", "t": 69.0, "sink_fpm": 120.0},
                                        {"k": "end", "t": 70.0, "result": "ok"}])
    _write_run(tmp_path, "demo_c172.jsonl", [meta])
    rows = extras.recent_flights(tmp_path)
    assert len(rows) == 1
    assert rows[0]["origin"] == "AAAA" and rows[0]["duration_s"] == 60 and rows[0]["grade"] == "A"
    assert rows[0]["result"] == "ok" and rows[0]["running"] is False


def test_overview_paths_totals_and_earnings(tmp_path):
    def sample(t, lat):
        return {"k": "sample", "t": t, "phase": "cruise", "lat": lat, "lon": 11.0}
    meta = {"k": "meta", "wall": 1.0, "origin": "AAAA", "destination": "BBBB", "aircraft": "C172"}
    # 300 samples of 0.001 deg north (0.06 nm each) and one reposition that must not count
    _write_run(tmp_path, "auto.jsonl", [meta] + [sample(i, 50 + i / 1000) for i in range(300)] + [sample(300, 60.0)])
    _write_run(tmp_path, "auto_1.jsonl", [meta, sample(0, 50.0)])      # never moved
    o = extras.overview(tmp_path)
    assert o["totals"] == {"flights": 1, "seconds": 300, "distance_nm": 17.9}
    assert len(o["flights"]) == 2 and "path" not in o["flights"][0]
    assert len(o["routes"]) == 1 and len(o["routes"][0]["path"]) == 100 and o["routes"][0]["path"][0] == [50.0, 11.0]
    assert o["earned"] is None
    _write_run(tmp_path, "career_log.jsonl", [{"ok": True, "reward": 1200}, {"ok": False, "reward": 9},
                                              {"ok": True, "reward": None}, {"ok": True, "reward": 300}])
    assert extras.overview(tmp_path)["earned"] == 1500


def test_radio_logs_readable(tmp_path):
    (tmp_path / "intercom.log").write_text("10:00:00 Enter sent to X\n", encoding="utf-8")
    (tmp_path / "atc.log").write_text(
        "10:00:01 []\n10:00:02 [AtcOption(index=1, text='Request taxi'), AtcOption(index=2, text=\"Say again's\")]\n",
        encoding="utf-8")
    j = extras.radio_logs(tmp_path)
    assert j["intercom"] == [{"t": "10:00:00", "text": "Enter sent to X"}]
    assert j["atc"] == [{"t": "10:00:02", "text": "1  Request taxi   2  Say again's"}]


def test_extra_routes(served):
    bus, h = served
    bus.set_setup(aircraft="Cessna 172 Skyhawk")
    assert "flights" in json.loads(req(h, "GET", "/api/flights")[1])
    assert set(json.loads(req(h, "GET", "/api/logs")[1])) == {"intercom", "atc"}
    a = json.loads(req(h, "GET", "/api/aircraft")[1])
    assert a["profile"]["vr"] == 55 and a["generic"] is False and "start_sequence" not in a["profile"]
    assert req(h, "GET", "/api/live.jpg")[0] == 404        # the live view is gone
    assert req(h, "GET", "/api/logs", headers={"Host": "evil.example"})[0] == 403


def test_manual_flaps_run_on_the_publishing_side(served):
    bus, h = served
    post = lambda body: req(h, "POST", "/api/manual", json.dumps(body), {"Content-Type": "application/json"})
    assert post({"action": "flaps_down"})[0] == 409            # no simulator attached
    done = []
    bus.manual_handler = done.append
    assert post({"action": "flaps_down"})[0] == 200
    assert done == []
    bus.publish(State(), Phase.CRUISE, {}, {})
    assert done == ["flaps_down"]
    assert post({"action": "explode"})[0] == 400
    assert req(h, "POST", "/api/manual", json.dumps({"action": "enter"}), {"Origin": "http://evil.example"})[0] == 403


def test_manual_keys(served, monkeypatch):
    _, h = served
    pressed = []
    monkeypatch.setattr(intercom, "press_enter", lambda: pressed.append("enter"))
    monkeypatch.setattr(intercom, "open_atc_window", lambda: pressed.append("atc"))
    for action in ("enter", "atc_window"):
        st, _ = req(h, "POST", "/api/manual", json.dumps({"action": action}), {"Content-Type": "application/json"})
        assert st == 200
    assert pressed == ["enter", "atc"]


def test_demo_never_sends_keys(monkeypatch):
    monkeypatch.setattr(intercom, "press_enter", lambda: pytest.fail("the demo must not press keys"))
    h = start_server(StatusBus(), port=free_port(), demo=True)
    try:
        st, body = req(h, "POST", "/api/manual", json.dumps({"action": "enter"}), {"Content-Type": "application/json"})
        assert st == 409 and json.loads(body)["error"] == "demo"
    finally:
        h.stop()


def test_session_flaps_respect_the_speed_limit():
    from types import SimpleNamespace
    from mfs_pilot.session import AutoSession
    bus, events = StatusBus(), []
    s = AutoSession(bus, sim_factory=None, scan_fn=None, pilot_factory=None)
    s.sim = SimpleNamespace(event=events.append)
    s.scan = SimpleNamespace(aircraft=SimpleNamespace(v_flap_extend=110.0))
    bus.publish(State(ias_kt=140.0), Phase.CRUISE, {}, {})
    s._manual("flaps_down")
    assert events == []
    bus.publish(State(ias_kt=80.0), Phase.APPROACH, {}, {})
    s._manual("flaps_down")
    s._manual("flaps_up")
    assert events == ["FLAPS_INCR", "FLAPS_DECR"]
