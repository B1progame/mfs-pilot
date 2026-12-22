import sys, pathlib, json
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

import pytest

from mfs_pilot.atc.agent import AtcAgent
from mfs_pilot.atc.commbus import (CommBusAtcReader, FragmentAssembler, PayloadError, parse_payload,
                                   EVENT_CHOOSE)
from mfs_pilot.atc.menu import AtcMenu, AtcOption


def payload(seq=1, session="s1", labels=("Request Taxi", "Cancel"), active=None, **kw):
    active = active or [True] * len(labels)
    opts, rank = [], 0
    for i, (t, a) in enumerate(zip(labels, active)):
        mn = None
        if a:
            rank += 1
            mn = rank
        opts.append({"index": i + 1, "text": t, "active": a, "menu_number": mn})
    d = {"schema": "MFS_PILOT.ATC", "v": 1, "session": session, "seq": seq, "ts": 1, "kind": "atc",
         "prompt": "Ground", "options": opts, "radio_on": True}
    d.update(kw)
    return d


class Clock:
    t = 0.0
    def __call__(self): return self.t


def test_parse_and_ingest():
    r = CommBusAtcReader(clock=Clock())
    assert r.ingest(json.dumps(payload()).encode() + b"\0")
    assert r() == [AtcOption(1, "Request Taxi"), AtcOption(2, "Cancel")]
    assert r.snapshot().prompt == "Ground"


def test_inactive_options_renumbered():
    r = CommBusAtcReader(clock=Clock())
    r.ingest(payload(labels=("A x", "B y", "C z"), active=[False, True, True]))
    assert [(o.index, o.text) for o in r()] == [(1, "B y"), (2, "C z")]


@pytest.mark.parametrize("bad", [
    "nope", "[1]", {"schema": "X", "v": 1, "seq": 1, "session": "s", "kind": "atc", "options": []},
    {**payload(), "v": 2}, {**payload(), "seq": "1"}, {**payload(), "kind": "zzz"},
    {**payload(), "options": "x"}, {**payload(), "options": [{"text": 1, "active": True}]},
    '{"schema":"MFS_PILOT.ATC","v":1,"seq":NaN,"session":"s","kind":"atc","options":[]}',
])
def test_rejects_bad(bad):
    with pytest.raises(PayloadError):
        parse_payload(bad)
    r = CommBusAtcReader(clock=Clock())
    assert not r.ingest(bad) and r.rejected == 1 and r.snapshot() is None


def test_stale_seq_dropped_but_new_session_accepted():
    r = CommBusAtcReader(clock=Clock())
    assert r.ingest(payload(seq=5, labels=("One a",)))
    assert not r.ingest(payload(seq=4, labels=("Old a",)))
    assert not r.ingest(payload(seq=5, labels=("Dup a",)))
    assert r.stale_dropped == 2 and r()[0].text == "One a"
    assert r.ingest(payload(seq=1, session="s2", labels=("Reloaded",)))   # sim/panel restarted
    assert r()[0].text == "Reloaded"


def test_staleness_falls_back_to_ocr():
    clk = Clock()
    calls = []
    r = CommBusAtcReader(fallback=lambda img: calls.append(img) or [AtcOption(1, "OCR taxi")],
                         stale_after=5, clock=clk)
    assert [o.text for o in r("img")] == ["OCR taxi"] and r.used_fallback == 1   # no data yet
    r.ingest(payload())
    assert r("img")[0].text == "Request Taxi"
    clk.t = 6.0
    assert r("img")[0].text == "OCR taxi" and calls == ["img", "img"]


def test_no_fallback_returns_empty():
    assert CommBusAtcReader(clock=Clock())() == []


def test_fragments_and_errors():
    raw = json.dumps(payload()).encode()
    a, b = raw[:40], raw[40:]
    r = CommBusAtcReader(clock=Clock())
    assert not r.ingest_fragment(0, 2, a)
    assert r.ingest_fragment(1, 2, b)
    asm = FragmentAssembler()
    asm.add(0, 3, b"x")
    with pytest.raises(PayloadError):
        asm.add(2, 3, b"y")                      # skipped fragment 1
    assert not r.ingest_fragment(5, 2, b"x") and r.rejected == 1


def test_choose_via_commbus_else_fallback():
    sent = []
    r = CommBusAtcReader(send=lambda ev, body: sent.append((ev, json.loads(body))), clock=Clock())
    with pytest.raises(RuntimeError):
        r.choose(1)
    r.ingest(payload(seq=7))
    r.choose(2)
    assert sent == [(EVENT_CHOOSE, {"seq": 7, "index": 2})]
    pressed = []
    r2 = CommBusAtcReader(fallback_choose=pressed.append, clock=Clock())
    r2.choose(3)
    assert pressed == [3]


def test_choose_ack_recorded():
    r = CommBusAtcReader(clock=Clock())
    r.ingest({"schema": "MFS_PILOT.ATC", "v": 1, "session": "s", "seq": 1, "kind": "choose_ack", "handled": False})
    assert r.last_ack["handled"] is False and r.snapshot() is None


def test_atcmenu_uses_reader():
    r = CommBusAtcReader(clock=Clock())
    r.ingest(payload(labels=("Request Taxi", "Cancel")))
    chosen = []
    m = AtcMenu(grab=lambda: object(), ocr=None, reader=r, simconnect_choose=chosen.append, sleep=lambda s: None)
    assert [o.text for o in m.read_options()] == ["Request Taxi", "Cancel"]
    m.choose(1)
    assert chosen == [1]


class FakeSleepClock:
    def __init__(self): self.t = 0.0
    def sleep(self, s): self.t += s
    def now(self): return self.t


def make_agent(reader, choose, **kw):
    fc = FakeSleepClock()
    return AtcAgent(reader, choose, sleep=fc.sleep, clock=fc.now, **kw)


def test_agent_picks_goal_and_logs():
    r = CommBusAtcReader(clock=Clock())
    r.ingest(payload(labels=("Request IFR Clearance", "Request Taxi", "Request Pushback")))
    chosen, logs = [], []
    ag = make_agent(r, chosen.append, log=logs.append)
    ag.request("taxi", None)
    assert chosen == [2] and any("choose 2" in l for l in logs)


def test_agent_dry_run_and_no_match_and_no_options():
    r = CommBusAtcReader(clock=Clock())
    r.ingest(payload(labels=("Request Taxi", "Cancel")))
    chosen = []
    assert make_agent(r, chosen.append, dry_run=True).request("taxi", None) is None
    assert chosen == []
    ag = make_agent(r, chosen.append)
    ag.request("approach", None)
    assert chosen == [] and "no option matches" in ag.history[-1]
    empty = make_agent(lambda: [], chosen.append, wait=1.0)
    assert empty.request("taxi", None) is None and "no options" in empty.history[-1]


def test_agent_custom_goal_supplier_and_ack_followup():
    from mfs_pilot.atc.policy import AtcGoal
    seq = [[AtcOption(1, "Request Taxi")], [AtcOption(1, "Roger")]]
    state = {"i": 0}
    def reader():
        return seq[min(state["i"], 1)]
    chosen = []
    def choose(n):
        chosen.append(n); state["i"] += 1
    ag = make_agent(reader, choose, goal_supplier=lambda g, p: [AtcGoal.REQUEST_TAXI], max_acks=1)
    ag.request("whatever", None)
    assert chosen[0] == 1
