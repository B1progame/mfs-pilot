"""Guided one-click wizard for mfs-pilot (stdlib only, runs before packages are installed).

Start with Start-MFS-Pilot.cmd or ``python -m mfs_pilot.guided`` (``--check-only`` = stage A only).
It never clicks or types anything itself: all sim interaction goes through ``mfs_pilot.cli`` commands.
State is kept in runs/guided_state.json so the wizard resumes.
"""
from __future__ import annotations

import argparse
import ctypes
import datetime as _dt
import importlib.util
import json
import os
import platform
import shutil
import subprocess
import sys
import time
import zipfile
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / "runs"
STATE_PATH = RUNS / "guided_state.json"
PORT = 8791
LANG = "de"
OK, WARN, FAIL = "OK", "WARN", "FAIL"
MSFS_PROCESSES = ("flightsimulator2024.exe", "flightsimulator.exe", "fsx.exe")
SAFE_FLIGHTS_BEFORE_FAST = 3

# ---------------------------------------------------------------- string table (add languages here)
STR: Dict[str, Dict[str, str]] = {
    "de": {
        "title": "MFS-Pilot - gefuehrter Start",
        "resume": "Ich mache da weiter, wo wir aufgehoert haben (Schritt {stage}).",
        "stage_a": "Schritt A: Umgebung pruefen",
        "stage_b": "Schritt B: Selbsttest und kurzer Probeflug (ohne MSFS)",
        "stage_c": "Schritt C: Bitte mach MSFS bereit",
        "stage_d": "Schritt D: Flugzeug-Profil erkennen",
        "stage_e": "Schritt E: Steuerflaechen am Boden pruefen (Kalibrierung)",
        "stage_f": "Schritt F: Erster Flug",
        "col_check": "Pruefung", "col_status": "Status", "col_fix": "So behebst du es",
        "chk_python": "Python 3.11+", "chk_packages": "Pakete (numpy, SimConnect, mss)",
        "chk_dll": "MSFS-SDK SimConnect.dll", "chk_msfs": "MSFS laeuft", "chk_simconnect": "SimConnect erreichbar",
        "chk_ocr": "Texterkennung (OCR)", "chk_window": "MSFS-Fenster gefunden",
        "fix_python": "Python 3.11 oder neuer von python.org installieren (Haken bei 'Add to PATH').",
        "fix_packages": "Start-MFS-Pilot.cmd erneut starten, es installiert die Pakete.",
        "fix_dll": "Optional (nur fuer Flughafenkarten): MSFS SDK installieren oder MSFS_SIMCONNECT_DLL setzen.",
        "fix_msfs": "MSFS 2024 starten und in einen Freiflug gehen.",
        "fix_simconnect": "MSFS muss im Freiflug (nicht im Menue) sein. Gleiche Rechte wie dieses Fenster nutzen.",
        "fix_ocr": "Im Projektordner: .venv\\Scripts\\pip install -e .[ocr]",
        "fix_window": "MSFS im Fenster- oder Rahmenlos-Modus starten, nicht minimiert.",
        "msg_msfs_off": "MSFS laeuft gerade nicht - das ist ok fuer den Selbsttest. Fuer echte Fluege bitte starten.",
        "msg_fail_block": "Es gibt FAIL-Eintraege. Bitte zuerst beheben, dann nochmal starten.",
        "msg_need_live": "Fuer diesen Schritt muss MSFS im Freiflug laufen. Starte MSFS und druecke Enter.",
        "selftest_run": "Selbsttest laeuft (ca. 1 Minute) ...",
        "demo_run": "Probeflug im Simulator-Modell (ohne MSFS) ...",
        "step_ok": "Gut, das hat geklappt.",
        "step_fail": "Das hat nicht geklappt. Siehe Meldung oben.",
        "timeout": "Zeitlimit erreicht, Schritt abgebrochen.",
        "checklist_head": "Bitte in MSFS genau so vorbereiten:",
        "checklist": ["Freiflug (Free Flight) gestartet, Flugzeug steht am Boden",
                      "Cessna 172 gewaehlt (fuer den ersten Test)",
                      "Klares Wetter",
                      "Flugzeug geparkt: Motor aus, Parkbremse an",
                      "MSFS im Fenster- oder Rahmenlos-Modus (Windowed/Borderless), nicht Vollbild",
                      "UI-Skalierung 100 %",
                      "Nichts im Weg vor dem Flugzeug; Hand an der Maus/Tastatur"],
        "press_enter": "Wenn alles bereit ist, druecke Enter ... ",
        "profile_show": "Erkanntes Profil:",
        "calib_intro": ("Jetzt bewegt der Pilot kurz Hoehenruder, Querruder und Seitenruder. "
                        "Schau in der Aussenansicht zu und antworte mit j (ja), n (nein) oder s (weiter)."),
        "calib_ask": "Bereit zur Kalibrierung? (Flugzeug geparkt, Bremse an) [j/n] ",
        "menu_head": "Was soll der Pilot tun?",
        "menu": {"1": "Nur Motor starten", "2": "Rollen (Taxi)", "3": "Kompletter kurzer Flug",
                 "4": "Karriere Trockenlauf (ohne Klicks)", "5": "Karriere: 1 Auftrag", "6": "Karriere-Schleife",
                 "q": "Beenden"},
        "menu_ask": "Deine Wahl: ",
        "menu_bad": "Bitte eine Zahl aus dem Menue eingeben.",
        "menu_na": "Diese Option kennt die installierte Version noch nicht ({opt}). Es wird der volle Befehl genutzt.",
        "safe_mode": "Sicherheitsmodus: Zeitbeschleunigung aus (--max-rate 1), Eingreifen pausiert den Pilot.",
        "fast_mode": "Du hast {n} gute Fluege - Zeitbeschleunigung bleibt trotzdem vorsichtig bei 1.",
        "dash": "Dashboard: http://127.0.0.1:{port}  (oeffnet sich im Browser)",
        "flying": "Flug laeuft. Strg+C bricht sicher ab. Notstopp im Spiel: F12.",
        "stopping": "Stoppe sicher ...",
        "career_stop": "Zum Beenden der Karriere-Schleife nach dem aktuellen Flug: Datei 'STOP' im Projektordner anlegen.",
        "note_head": "Neueste Flugnotiz:",
        "note_none": "Keine Flugnotiz gefunden.",
        "rate_ask": "Wie war der Flug? (gut/schlecht) ",
        "rate_bad": "Bitte 'gut' oder 'schlecht' eingeben.",
        "support_ask": "Soll ich ein Support-Paket fuer die KI packen? [j/n] ",
        "support_done": "Support-Paket erstellt:",
        "support_send": "Schicke der KI bitte diese Datei: {zip}\n(oder den ganzen Ordner: {folder})",
        "again": "Noch einen Flug? [j/n] ",
        "bye": "Bis bald!",
        "ctrlc": "Abgebrochen. Die Steuerung wurde freigegeben.",
        "priv_warn": "Rechte passen nicht: {who}. Beides entweder normal oder beides als Administrator starten.",
        "priv_msfs_admin": "MSFS laeuft als Administrator, dieses Fenster nicht",
        "priv_me_admin": "Dieses Fenster laeuft als Administrator, MSFS nicht",
        "probe_run": "Pruefe die Verbindung zu MSFS ...",
        "probe_retry": "Druecke Enter zum erneuten Pruefen (oder tippe q zum Abbrechen): ",
        "probe_giveup": "Verbindung nicht hergestellt, Schritt abgebrochen.",
        "probe_still": "Noch nicht verbunden:",
        "profile_wait": "Lese das Flugzeug-Profil aus MSFS (kann bis zu 4 Minuten dauern, bitte warten) ",
    },
}


def t(key: str, **kw):
    table = STR.get(LANG) or STR["de"]
    val = table.get(key, STR["de"].get(key, key))
    if isinstance(val, str) and kw:
        return val.format(**kw)
    return val


# ---------------------------------------------------------------- state
def default_state() -> dict:
    return {"stage": "A", "flights": [], "successful_flights": 0, "profile_ok": False, "calibrated": False,
            "created": _dt.datetime.now().isoformat(timespec="seconds")}


def load_state(path: Path = None) -> dict:
    path = path or STATE_PATH
    try:
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        base = default_state()
        base.update(d)
        return base
    except (OSError, ValueError):
        return default_state()


def save_state(state: dict, path: Path = None) -> None:
    path = Path(path or STATE_PATH)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(state, indent=2), encoding="utf-8")
    os.replace(tmp, path)


def record_flight(state: dict, option: str, rating: str, note: Optional[str]) -> dict:
    state["flights"].append({"time": _dt.datetime.now().isoformat(timespec="seconds"), "option": option,
                             "rating": rating, "note": note})
    state["successful_flights"] = sum(1 for f in state["flights"] if f.get("rating") == "gut")
    return state


# ---------------------------------------------------------------- environment probes
def _running_processes() -> List[Tuple[str, bool]]:
    """(lowercase exe name, elevated?) is unknown cheaply; use tasklist for names only."""
    try:
        out = subprocess.run(["tasklist", "/fo", "csv", "/nh"], capture_output=True, text=True, timeout=15).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    names = []
    for line in out.splitlines():
        parts = line.split('","')
        if parts:
            names.append((parts[0].strip('"').lower(), False))
    return names


def probe_msfs_running() -> bool:
    return any(n in MSFS_PROCESSES for n, _ in _running_processes())


def probe_is_admin() -> bool:
    try:
        return bool(ctypes.windll.shell32.IsUserAnAdmin())
    except Exception:  # noqa: BLE001
        return False


def probe_msfs_admin() -> Optional[bool]:
    """True/False if determinable, None if unknown (needs PowerShell; access denied means elevated)."""
    ps = ("$p=Get-Process FlightSimulator2024,FlightSimulator -ErrorAction SilentlyContinue|Select -First 1;"
          "if(-not $p){'none'}else{try{$null=$p.Handle;try{$null=$p.MainModule;'normal'}catch{'admin'}}catch{'admin'}}")
    try:
        out = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True,
                             timeout=20).stdout.strip().lower()
    except (OSError, subprocess.SubprocessError):
        return None
    return {"admin": True, "normal": False}.get(out)


def probe_package(name: str) -> bool:
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError):
        return False


def probe_sdk_dll() -> Optional[str]:
    env = os.environ.get("MSFS_SIMCONNECT_DLL")
    if env and os.path.exists(env):
        return env
    try:
        from mfs_pilot.nav import facility
        return facility.find_sdk_dll()
    except Exception:  # noqa: BLE001
        return None


LAST_PROBE: Optional[dict] = None     # last structured result of probe_connection (dict, see sim/probe.py)


def probe_connection(timeout: float = 15.0) -> dict:
    """Structured MSFS connection diagnosis (ok/code/message/hint/aircraft/details), run in a child
    process so a misbehaving SimConnect.dll can never freeze or crash the wizard."""
    global LAST_PROBE
    try:
        r = subprocess.run([sys.executable, "-m", "mfs_pilot.sim.probe", "--json", "--timeout", str(timeout)],
                           capture_output=True, text=True, timeout=timeout + 30, cwd=ROOT)
        res = json.loads((r.stdout or "").strip().splitlines()[-1])
    except subprocess.TimeoutExpired:
        res = dict(ok=False, code="NO_OPEN_REPLY", aircraft="", details={},
                   message="MSFS antwortet nicht (Zeitlimit bei der Pruefung).",
                   hint="Warten, bis der Flug fertig geladen ist und du im Cockpit sitzt, dann erneut pruefen.")
    except (OSError, ValueError, IndexError) as e:
        res = dict(ok=False, code="ERROR", aircraft="", details={"detail": str(e)},
                   message="Verbindungspruefung konnte nicht laufen.", hint="Start-MFS-Pilot.cmd erneut starten.")
    LAST_PROBE = res
    return res


def probe_lines(res: dict) -> List[str]:
    try:
        from mfs_pilot.sim.probe import ProbeResult
        return ProbeResult(**{k: res.get(k) for k in ("ok", "code", "message", "hint", "aircraft", "details")
                              if res.get(k) is not None}).lines()
    except Exception:  # noqa: BLE001
        return [str(res.get("message", "")), str(res.get("hint", ""))]


def connection_gate(probe: Optional[Callable[[], dict]] = None, input_fn: Callable[[str], str] = input,
                    timeout: float = 15.0, max_tries: int = 50) -> bool:
    """Run the probe, print the REAL reason + fix, and loop on Enter until connected (q = give up)."""
    probe = probe or (lambda: probe_connection(timeout))
    for _ in range(max_tries):
        print(t("probe_run"))
        res = probe()
        print("\n".join(probe_lines(res)))
        if res.get("ok"):
            return True
        if input_fn(t("probe_retry")).strip().lower().startswith("q"):
            print(t("probe_giveup"))
            return False
    print(t("probe_giveup"))
    return False


def probe_simconnect(timeout: float = 20.0) -> Tuple[bool, str]:
    res = probe_connection(min(timeout, 15.0))
    return bool(res.get("ok")), (res.get("message") or "")[:200]


def probe_window() -> bool:
    try:
        from mfs_pilot.ui.window import find_msfs_window
        return find_msfs_window() is not None
    except Exception:  # noqa: BLE001
        return False


def run_checks(probes: Optional[dict] = None) -> List[dict]:
    """Stage A. ``probes`` allows tests to replace each probe. Returns rows {key,status,detail}."""
    p = {"python": lambda: sys.version_info >= (3, 11),
         "packages": lambda: all(probe_package(n) for n in ("numpy", "SimConnect", "mss")),
         "dll": probe_sdk_dll, "msfs": probe_msfs_running,
         "simconnect": probe_simconnect, "ocr": lambda: probe_package("rapidocr_onnxruntime"),
         "window": probe_window, "me_admin": probe_is_admin, "msfs_admin": probe_msfs_admin}
    p.update(probes or {})

    def safe(k, default=None):
        try:
            return p[k]()
        except Exception:  # noqa: BLE001
            return default
    rows = []
    py = bool(safe("python", False))
    rows.append(dict(key="python", status=OK if py else FAIL, detail=platform.python_version()))
    pk = bool(safe("packages", False))
    rows.append(dict(key="packages", status=OK if pk else FAIL, detail=""))
    dll = safe("dll")
    rows.append(dict(key="dll", status=OK if dll else WARN, detail=str(dll or "")))
    running = bool(safe("msfs", False))
    rows.append(dict(key="msfs", status=OK if running else WARN, detail=""))
    if running and pk:
        res = safe("simconnect", (False, "error"))
        ok, why = res if isinstance(res, tuple) else (bool(res), "")
        rows.append(dict(key="simconnect", status=OK if ok else WARN, detail=why))
    else:
        rows.append(dict(key="simconnect", status=WARN, detail="MSFS" if not running else "packages"))
    rows.append(dict(key="ocr", status=OK if safe("ocr", False) else WARN, detail=""))
    rows.append(dict(key="window", status=OK if (running and safe("window", False)) else WARN, detail=""))
    if running:
        me, ms = safe("me_admin", False), safe("msfs_admin")
        if ms is not None and bool(ms) != bool(me):
            rows.append(dict(key="privileges", status=WARN,
                             detail=t("priv_msfs_admin") if ms else t("priv_me_admin")))
    return rows


def format_table(rows: List[dict]) -> str:
    lines = [f"{t('col_check'):<34}{t('col_status'):<8}{t('col_fix')}"]
    for r in rows:
        key = r["key"]
        name = t("chk_" + key) if ("chk_" + key) in STR["de"] else ("Rechte (Admin)" if key == "privileges" else key)
        fix = "" if r["status"] == OK else (t("fix_" + key) if ("fix_" + key) in STR["de"] else
                                            t("priv_warn", who=r["detail"]))
        det = f" [{r['detail']}]" if r["detail"] and r["status"] == OK and len(r["detail"]) <= 12 else ""
        lines.append(f"{name + det:<34}{r['status']:<8}{fix}")
    return "\n".join(lines)


# ---------------------------------------------------------------- menu -> argv
def menu_to_argv(choice: str, state: dict, py: str = None, supports: Optional[Callable[[str], bool]] = None,
                 port: int = PORT) -> Optional[List[str]]:
    """Map a menu choice to the cli argv. First flights: --takeover pause and --max-rate 1.
    Until 3 good flights are recorded the rate stays 1 and takeover pauses; after that the rate is
    still 1 for a career dry-run safety (the user can raise it by hand)."""
    py = py or sys.executable
    base = [py, "-m", "mfs_pilot.cli"]
    ui = ["--ui", "--port", str(port), "--open"]
    first = state.get("successful_flights", 0) < SAFE_FLIGHTS_BEFORE_FAST
    rate = ["--max-rate", "1"]
    sup = supports or (lambda opt: False)
    if choice == "1":
        extra = ["--stop-after", "engine_start"] if sup("--stop-after") else []
        return base + ["live"] + ui + rate + ["--takeover", "pause"] + extra
    if choice == "2":
        extra = ["--stop-after", "taxi_out"] if sup("--stop-after") else []
        return base + ["live"] + ui + rate + ["--takeover", "pause", "--atc"] + extra
    if choice == "3":
        return base + ["live"] + ui + rate + ["--takeover", "pause" if first else "yield", "--atc"]
    if choice == "4":
        return base + ["career", "--dry-run", "--max-flights", "1"] + ui + rate + ["--debug-dir", str(RUNS / "ui")]
    if choice == "5":
        return base + ["career", "--max-flights", "1"] + ui + rate + ["--atc", "--debug-dir", str(RUNS / "ui")]
    if choice == "6":
        return base + ["career"] + ui + rate + ["--atc", "--debug-dir", str(RUNS / "ui")]
    return None


def cli_supports(opt: str) -> bool:
    try:
        r = subprocess.run([sys.executable, "-m", "mfs_pilot.cli", "live", "--help"], capture_output=True,
                           text=True, timeout=30, cwd=ROOT)
        return opt in r.stdout
    except (OSError, subprocess.SubprocessError):
        return False


# ---------------------------------------------------------------- subprocess helpers
def run_cli(args: List[str], timeout: float, interactive: bool = False) -> Tuple[int, str]:
    """Run ``python -m mfs_pilot.cli <args>`` with timeout. Output streams to the console when
    interactive, else is captured and printed. Returns (rc, text)."""
    cmd = [sys.executable, "-m", "mfs_pilot.cli"] + args
    return run_cmd(cmd, timeout, interactive)


def run_cmd(cmd: List[str], timeout: float, interactive: bool = False) -> Tuple[int, str]:
    try:
        if interactive:
            proc = subprocess.Popen(cmd, cwd=ROOT)
            try:
                rc = proc.wait(timeout=timeout)
            except KeyboardInterrupt:
                stop_process(proc)
                raise
            except subprocess.TimeoutExpired:
                stop_process(proc)
                print(t("timeout"))
                return 124, ""
            return rc, ""
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout)
        out = (r.stdout or "") + (r.stderr or "")
        print(out.rstrip())
        return r.returncode, out
    except subprocess.TimeoutExpired:
        print(t("timeout"))
        return 124, ""
    except OSError as e:
        print(f"Fehler beim Starten: {e}")
        return 127, str(e)


def stop_process(proc: subprocess.Popen, grace: float = 10.0) -> None:
    """Ctrl+C is safe: the cli handles KeyboardInterrupt itself (it has no separate kill command, its
    kill switch is F12 / the STOP file). Give it time to release controls, then terminate."""
    print(t("stopping"))
    if proc.poll() is None:
        try:
            proc.wait(timeout=grace)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            pass
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


# ---------------------------------------------------------------- notes & support pack
def newest(paths: List[Path]) -> Optional[Path]:
    paths = [p for p in paths if p.is_file()]
    return max(paths, key=lambda p: p.stat().st_mtime) if paths else None


def latest_note(runs: Path = None) -> Optional[Path]:
    runs = Path(runs or RUNS)
    return newest([p for p in (runs / "notes").glob("*.md") if p.name.upper() != "INDEX.MD"])


def latest_log(runs: Path = None) -> Optional[Path]:
    runs = Path(runs or RUNS)
    return newest([p for p in runs.glob("*.jsonl") if not p.name.startswith("demo_")] or list(runs.glob("*.jsonl")))


def environment_info() -> dict:
    return {"python": sys.version, "platform": platform.platform(), "cwd": str(ROOT),
            "time": _dt.datetime.now().isoformat(timespec="seconds"),
            "packages": {n: probe_package(n) for n in ("numpy", "SimConnect", "mss", "rapidocr_onnxruntime", "win32api")},
            "msfs_dll": os.environ.get("MSFS_SIMCONNECT_DLL", ""), "admin": probe_is_admin()}


def make_support_pack(runs: Path = None, root: Path = None, state_path: Path = None,
                      stamp: Optional[str] = None) -> Tuple[Path, Path, List[str]]:
    """Copy log, notes, debug screenshots, profile, state and env info into runs/support/<stamp>/ + zip."""
    root = Path(root or ROOT)
    runs = Path(runs or RUNS)
    state_path = Path(state_path or (runs / "guided_state.json"))
    stamp = stamp or time.strftime("%Y%m%d_%H%M%S")
    dest = runs / "support" / stamp
    dest.mkdir(parents=True, exist_ok=True)
    copied: List[str] = []

    def cp(src: Optional[Path], sub: str = ""):
        if src and Path(src).is_file():
            d = dest / sub if sub else dest
            d.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, d / Path(src).name)
            copied.append(str((Path(sub) / Path(src).name)) if sub else Path(src).name)
    cp(latest_log(runs))
    cp(runs / "career_log.jsonl")
    cp(runs / "atc_region.json")
    cp(state_path)
    note_dir = runs / "notes"
    if note_dir.is_dir():
        recent = sorted(note_dir.glob("*.md"), key=lambda p: p.stat().st_mtime, reverse=True)[:5]
        for n in recent:
            cp(n, "notes")
        cp(note_dir / "INDEX.md", "notes")
    ui_dir = runs / "ui"
    if ui_dir.is_dir():
        shots = sorted([p for p in ui_dir.rglob("*") if p.is_file()], key=lambda p: p.stat().st_mtime,
                       reverse=True)[:20]
        for s in shots:
            cp(s, "ui")
    auto = root / "profiles" / "auto"
    if auto.is_dir():
        for pf in sorted(auto.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)[:3]:
            cp(pf, "profiles")
    (dest / "environment.json").write_text(json.dumps(environment_info(), indent=2), encoding="utf-8")
    copied.append("environment.json")
    zip_path = dest.with_suffix(".zip")
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as z:
        for f in dest.rglob("*"):
            if f.is_file():
                z.write(f, f.relative_to(dest))
    return dest, zip_path, copied


# ---------------------------------------------------------------- interactive wizard
def ask(prompt: str, input_fn: Callable[[str], str] = input) -> str:
    return input_fn(prompt).strip().lower()


def yes(ans: str) -> bool:
    return ans[:1] in ("j", "y")


def stage_a(state: dict, probes: Optional[dict] = None, retry: bool = False,
            gate: Optional[Callable[[], bool]] = None) -> bool:
    print("\n=== " + t("stage_a") + " ===")
    rows = run_checks(probes)
    print(format_table(rows))
    sc = next((r for r in rows if r["key"] == "simconnect"), None)
    running = any(r["key"] == "msfs" and r["status"] == OK for r in rows)
    if running and sc and sc["status"] != OK and LAST_PROBE and not LAST_PROBE.get("ok"):
        print("\n" + t("probe_still"))
        print("\n".join(probe_lines(LAST_PROBE)))
        if retry:
            (gate or connection_gate)()
    if any(r["key"] == "msfs" and r["status"] != OK for r in rows):
        print("\n" + t("msg_msfs_off"))
    if any(r["status"] == FAIL for r in rows):
        print("\n" + t("msg_fail_block"))
        return False
    return True


def stage_b(state: dict) -> bool:
    print("\n=== " + t("stage_b") + " ===")
    print(t("selftest_run"))
    rc, _ = run_cli(["selftest"], 300)
    if rc != 0:
        print(t("step_fail"))
        return False
    print(t("demo_run"))
    rc, _ = run_cli(["demo", "--aircraft", "c172", "--no-ui", "--seed", "1", "--log-dir", str(RUNS)], 300)
    print(t("step_ok") if rc == 0 else t("step_fail"))
    return rc == 0


def stage_c(state: dict) -> None:
    print("\n=== " + t("stage_c") + " ===\n" + t("checklist_head"))
    for i, item in enumerate(t("checklist"), 1):
        print(f"  {i}. {item}")
    input(t("press_enter"))


def run_with_dots(cmd: List[str], timeout: float, interval: float = 2.0) -> Tuple[int, str]:
    """Run a command, capture its output, print a dot every ``interval`` s while waiting."""
    import threading
    try:
        proc = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                encoding="utf-8", errors="replace")
    except OSError as e:
        print(f"Fehler beim Starten: {e}")
        return 127, str(e)
    chunks: List[str] = []
    th = threading.Thread(target=lambda: chunks.append(proc.stdout.read()), daemon=True)
    th.start()
    end = time.time() + timeout
    while th.is_alive() and time.time() < end:
        th.join(interval)
        if th.is_alive():
            print(".", end="", flush=True)
    print()
    if th.is_alive():
        stop_process(proc)
        print(t("timeout"))
        return 124, "".join(chunks)
    rc = proc.wait()
    out = "".join(chunks)
    print(out.rstrip())
    return rc, out


def stage_d(state: dict, gate: Optional[Callable[[], bool]] = None,
            runner: Optional[Callable[[List[str], float], Tuple[int, str]]] = None) -> bool:
    print("\n=== " + t("stage_d") + " ===")
    if not (gate or connection_gate)():
        print(t("step_fail"))
        return False
    print(t("profile_wait"), end="", flush=True)
    rc, out = (runner or run_with_dots)([sys.executable, "-m", "mfs_pilot.cli", "profile"], 240)
    if rc == 0:
        print(t("profile_show"))
        state["profile_ok"] = True
    else:
        print(t("step_fail"))
    return rc == 0


def stage_e(state: dict) -> bool:
    print("\n=== " + t("stage_e") + " ===\n" + t("calib_intro"))
    if not yes(ask(t("calib_ask"))):
        return False
    rc, _ = run_cli(["calibrate", "--on-ground-confirmed"], 600, interactive=True)
    state["calibrated"] = rc == 0
    print(t("step_ok") if rc == 0 else t("step_fail"))
    return rc == 0


def after_flight(state: dict, option: str, started: float) -> None:
    note = latest_note()
    if note and note.stat().st_mtime >= started - 5:
        print("\n" + t("note_head") + " " + str(note))
        try:
            print(note.read_text(encoding="utf-8", errors="replace")[:3000])
        except OSError:
            pass
    else:
        note = None
        print("\n" + t("note_none"))
    rating = ""
    while rating not in ("gut", "schlecht"):
        rating = ask(t("rate_ask"))
        if rating not in ("gut", "schlecht"):
            print(t("rate_bad"))
    record_flight(state, option, rating, str(note) if note else None)
    save_state(state)
    if rating == "schlecht" and yes(ask(t("support_ask"))):
        dest, zp, _ = make_support_pack()
        print(t("support_done") + " " + str(dest))
        print(t("support_send", zip=zp, folder=dest))


def stage_f(state: dict) -> None:
    print("\n=== " + t("stage_f") + " ===")
    supports = cli_supports
    while True:
        print("\n" + t("menu_head"))
        for k, v in t("menu").items():
            print(f"  [{k}] {v}")
        ch = ask(t("menu_ask"))
        if ch == "q":
            return
        argv = menu_to_argv(ch, state, supports=supports)
        if argv is None:
            print(t("menu_bad"))
            continue
        if state.get("successful_flights", 0) < SAFE_FLIGHTS_BEFORE_FAST:
            print(t("safe_mode"))
        print(t("dash", port=PORT))
        print(t("flying"))
        if ch in ("5", "6"):
            print(t("career_stop"))
        started = time.time()
        try:
            run_cmd(argv, 6 * 3600, interactive=True)
        except KeyboardInterrupt:
            print("\n" + t("ctrlc"))
        after_flight(state, ch, started)
        if not yes(ask(t("again"))):
            return


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="mfs_pilot.guided")
    ap.add_argument("--check-only", action="store_true", help="stage A only")
    ap.add_argument("--reset", action="store_true", help="forget saved progress")
    a = ap.parse_args(argv)
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:  # noqa: BLE001
        pass
    print(t("title"))
    state = default_state() if a.reset else load_state()
    if a.check_only:
        return 0 if stage_a(state) else 1
    if state["stage"] != "A":
        print(t("resume", stage=state["stage"]))
    try:
        if not stage_a(state, retry=True):
            return 1
        if state["stage"] in ("A",):
            if not stage_b(state):
                return 1
            state["stage"] = "C"
            save_state(state)
        stage_c(state)
        # live stages need MSFS
        while not probe_msfs_running():
            input(t("msg_need_live"))
        if not state.get("profile_ok") or state["stage"] == "C":
            if not stage_d(state):
                return 1
        if not state.get("calibrated"):
            if not stage_e(state):
                return 1
        state["stage"] = "F"
        save_state(state)
        stage_f(state)
    except KeyboardInterrupt:
        print("\n" + t("ctrlc"))
    save_state(state)
    print(t("bye"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
