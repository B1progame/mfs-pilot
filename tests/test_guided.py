import json
import os
import time
import zipfile

from mfs_pilot import guided as g


def probes(**over):
    base = dict(python=lambda: True, packages=lambda: True, dll=lambda: None, msfs=lambda: False,
                simconnect=lambda: (False, ""), ocr=lambda: True, window=lambda: False,
                me_admin=lambda: False, msfs_admin=lambda: None)
    base.update(over)
    return base


def by_key(rows):
    return {r["key"]: r for r in rows}


def test_msfs_off_is_warn_not_fail():
    rows = by_key(g.run_checks(probes()))
    assert rows["msfs"]["status"] == g.WARN
    assert rows["simconnect"]["status"] == g.WARN
    assert rows["window"]["status"] == g.WARN
    assert rows["python"]["status"] == g.OK
    assert "WARN" in g.format_table(list(rows.values()))


def test_missing_packages_and_python_fail():
    rows = by_key(g.run_checks(probes(python=lambda: False, packages=lambda: False)))
    assert rows["python"]["status"] == g.FAIL and rows["packages"]["status"] == g.FAIL


def test_probe_exception_does_not_crash():
    def boom():
        raise RuntimeError("x")
    rows = by_key(g.run_checks(probes(msfs=boom, dll=boom, ocr=boom)))
    assert rows["msfs"]["status"] == g.WARN and rows["ocr"]["status"] == g.WARN


def test_running_msfs_all_ok_and_privilege_mismatch():
    rows = by_key(g.run_checks(probes(msfs=lambda: True, simconnect=lambda: (True, ""), window=lambda: True,
                                      me_admin=lambda: False, msfs_admin=lambda: True)))
    assert rows["simconnect"]["status"] == g.OK and rows["window"]["status"] == g.OK
    assert rows["privileges"]["status"] == g.WARN
    rows = by_key(g.run_checks(probes(msfs=lambda: True, simconnect=lambda: (True, ""), me_admin=lambda: True,
                                      msfs_admin=lambda: True)))
    assert "privileges" not in rows


def test_state_resume(tmp_path):
    p = tmp_path / "s.json"
    assert g.load_state(p)["stage"] == "A"
    st = g.default_state()
    st["stage"] = "F"
    g.record_flight(st, "3", "gut", None)
    g.record_flight(st, "3", "schlecht", None)
    g.save_state(st, p)
    back = g.load_state(p)
    assert back["stage"] == "F" and back["successful_flights"] == 1 and len(back["flights"]) == 2
    p.write_text("{not json")
    assert g.load_state(p)["stage"] == "A"


def test_menu_argv_mapping():
    st = g.default_state()
    for k in "123456":
        a = g.menu_to_argv(k, st, py="py")
        assert a[:3] == ["py", "-m", "mfs_pilot.cli"]
        assert "--ui" in a and a[a.index("--port") + 1] == "8791" and "--open" in a
        assert a[a.index("--max-rate") + 1] == "1"
    assert g.menu_to_argv("3", st, py="py")[g.menu_to_argv("3", st, py="py").index("--takeover") + 1] == "pause"
    assert "--dry-run" in g.menu_to_argv("4", st, py="py")
    assert g.menu_to_argv("5", st, py="py")[4:] and "--max-flights" in g.menu_to_argv("5", st, py="py")
    assert "--max-flights" not in g.menu_to_argv("6", st, py="py")
    assert "--stop-after" in g.menu_to_argv("1", st, py="py", supports=lambda o: True)
    assert "--stop-after" not in g.menu_to_argv("1", st, py="py")
    a1 = g.menu_to_argv("1", st, py="py", supports=lambda o: True)
    a2 = g.menu_to_argv("2", st, py="py", supports=lambda o: True)
    assert a1[a1.index("--stop-after") + 1] == "engine_start"
    assert a2[a2.index("--stop-after") + 1] == "taxi_out"
    assert "--stop-after" not in g.menu_to_argv("3", st, py="py", supports=lambda o: True)
    from mfs_pilot import cli
    assert cli.build_parser().parse_args(["live", "--stop-after", "taxi_out"]).stop_after == "taxi_out" \
        if hasattr(cli, "build_parser") else True
    assert g.menu_to_argv("x", st) is None
    st["successful_flights"] = 3
    a = g.menu_to_argv("3", st, py="py")
    assert a[a.index("--takeover") + 1] == "yield"


def test_support_pack(tmp_path):
    runs = tmp_path / "runs"
    (runs / "notes").mkdir(parents=True)
    (runs / "ui").mkdir()
    (runs / "live_1.jsonl").write_text("{}\n")
    (runs / "notes" / "a.md").write_text("note")
    (runs / "ui" / "shot.png").write_bytes(b"x")
    (tmp_path / "profiles" / "auto").mkdir(parents=True)
    (tmp_path / "profiles" / "auto" / "c172.json").write_text("{}")
    sp = runs / "guided_state.json"
    g.save_state(g.default_state(), sp)
    dest, zp, copied = g.make_support_pack(runs=runs, root=tmp_path, state_path=sp, stamp="T1")
    assert dest == runs / "support" / "T1" and zp.exists()
    names = zipfile.ZipFile(zp).namelist()
    for want in ("live_1.jsonl", "guided_state.json", "environment.json"):
        assert want in names
    assert any(n.replace("\\", "/") == "notes/a.md" for n in names)
    assert any(n.replace("\\", "/") == "ui/shot.png" for n in names)
    assert any("c172.json" in n for n in names)


def test_latest_note_ignores_index(tmp_path):
    n = tmp_path / "notes"
    n.mkdir()
    (n / "old.md").write_text("o")
    time.sleep(0.02)
    (n / "new.md").write_text("n")
    os.utime(n / "old.md", (1, 1))
    (n / "INDEX.md").write_text("i")
    assert g.latest_note(tmp_path).name == "new.md"


def test_string_table_complete():
    langs = list(g.STR)
    ref = set(g.STR["de"])
    for lang in langs:
        assert set(g.STR[lang]) == ref
    for r in g.run_checks(probes(msfs=lambda: True)):
        if r["key"] != "privileges":
            assert "chk_" + r["key"] in ref and ("fix_" + r["key"]) in ref
    assert set(g.STR["de"]["menu"]) >= set("123456q")
    assert len(g.STR["de"]["checklist"]) >= 7


def _res(ok, code="OK", msg="m", hint="h"):
    return dict(ok=ok, code=code, message=msg, hint=hint, aircraft="C172" if ok else "", details={})


def test_connection_gate_retries_until_ok(capsys):
    results = iter([_res(False, "NOT_IN_FLIGHT", "Menue", "Freiflug starten"), _res(True)])
    answers = iter([""])
    assert g.connection_gate(lambda: next(results), lambda p: next(answers)) is True
    out = capsys.readouterr().out
    assert "Menue" in out and "Freiflug starten" in out


def test_connection_gate_quit(capsys):
    assert g.connection_gate(lambda: _res(False, "REFUSED"), lambda p: "q") is False


def test_stage_d_blocked_without_connection_and_runs_with_it(capsys):
    called = []
    state = {}
    assert g.stage_d(state, gate=lambda: False, runner=lambda c, t: called.append(c) or (0, "")) is False
    assert not called
    assert g.stage_d(state, gate=lambda: True, runner=lambda c, t: (called.append(t) or (0, "{}"))) is True
    assert state["profile_ok"] and called == [240]


def test_stage_a_prints_real_reason_when_simconnect_fails(capsys, monkeypatch):
    monkeypatch.setattr(g, "LAST_PROBE", _res(False, "NO_OPEN_REPLY", "MSFS antwortet nicht", "Cockpit abwarten"))
    gated = []
    g.stage_a({}, probes(msfs=lambda: True, simconnect=lambda: (False, "x")), retry=True,
              gate=lambda: gated.append(1))
    out = capsys.readouterr().out
    assert "MSFS antwortet nicht" in out and "Cockpit abwarten" in out and gated
