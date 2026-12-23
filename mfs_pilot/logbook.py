"""JSONL flight logs under ``runs/`` plus a text summary used for tuning.

One JSON object per line: ``{"k": kind, "t": sim_time, "wall": unix, ...}``.
Kinds: ``meta``, ``sample`` (1 Hz state), ``phase``, ``status`` (controller status, ~0.2 Hz),
``touchdown``, ``event``, ``error``, ``end``.
"""
from __future__ import annotations

import dataclasses
import json
import math
import time
import traceback
from pathlib import Path
from typing import Optional

RUNS_DIR = Path(__file__).resolve().parent.parent / "runs"

_SAMPLE_FIELDS = ("lat", "lon", "alt_msl_ft", "alt_agl_ft", "ias_kt", "gs_kt", "vs_fpm", "pitch_deg",
                  "bank_deg", "heading_true", "heading_mag", "on_ground", "gear_down", "flaps", "throttle",
                  "engine_running", "fuel_gal", "ap_master", "sim_rate")


def _clean(v):
    if isinstance(v, float):
        return None if (math.isnan(v) or math.isinf(v)) else round(v, 5)
    if isinstance(v, dict):
        return {str(k): _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    if dataclasses.is_dataclass(v) and not isinstance(v, type):
        return _clean(dataclasses.asdict(v))
    if isinstance(v, (str, int, bool)) or v is None:
        return v
    return str(v)


class Logbook:
    def __init__(self, directory=None, name: Optional[str] = None, enabled: bool = True,
                 sample_period: float = 1.0, status_period: float = 5.0):
        self.enabled = enabled
        self.sample_period = sample_period
        self.status_period = status_period
        self._last_sample = -1e18
        self._last_status: dict = {}
        self.path: Optional[Path] = None
        self._fh = None
        self.events: list = []        # in-memory mirror of the non-sample records (also when disabled)
        if enabled:
            d = Path(directory) if directory else RUNS_DIR
            d.mkdir(parents=True, exist_ok=True)
            stem = name or time.strftime("flight_%Y%m%d_%H%M%S")
            p = d / f"{stem}.jsonl"
            n = 1
            while p.exists():
                p = d / f"{stem}_{n}.jsonl"
                n += 1
            self.path = p
            self._fh = open(p, "w", encoding="utf-8")

    def _write(self, rec: dict) -> None:
        rec = _clean(rec)
        if rec.get("k") != "sample":
            self.events.append(rec)
        if self._fh is not None:
            self._fh.write(json.dumps(rec) + "\n")
            self._fh.flush()

    def meta(self, **kw) -> None:
        self._write({"k": "meta", "wall": time.time(), **kw})

    def sample(self, st, phase="", force: bool = False) -> None:
        if not force and st.t - self._last_sample < self.sample_period:
            return
        self._last_sample = st.t
        rec = {"k": "sample", "t": st.t, "phase": getattr(phase, "value", phase)}
        for f in _SAMPLE_FIELDS:
            rec[f] = getattr(st, f, None)
        self._write(rec)

    def phase(self, t: float, old, new, reason: str = "") -> None:
        self._write({"k": "phase", "t": t, "from": getattr(old, "value", old),
                     "to": getattr(new, "value", new), "reason": reason})

    def status(self, t: float, phase, status: dict) -> None:
        key = getattr(phase, "value", phase)
        if t - self._last_status.get(key, -1e18) < self.status_period:
            return
        self._last_status[key] = t
        self._write({"k": "status", "t": t, "phase": key, "status": status})

    def command(self, t: float, phase, st, cmd, ctl: dict) -> None:
        """What was commanded and what the aircraft did, 4x per second: enough to debug any drift."""
        if 0.0 <= t - getattr(self, "_last_cmd_t", -1e18) < 0.25:
            return
        self._last_cmd_t = t
        rec = {"k": "cmd", "t": t, "phase": getattr(phase, "value", phase)}
        for f in ("lat", "lon", "heading_true", "gs_kt", "ias_kt", "pitch_deg", "bank_deg", "vs_fpm", "on_ground"):
            rec[f] = getattr(st, f, None)
        for f in ("steering", "rudder", "elevator", "aileron", "throttle", "brake_left", "brake_right"):
            v = getattr(cmd, f, None)
            if v is not None:
                rec["c_" + f] = round(float(v), 3)
        for f in ("xtk_m", "heading_err_deg", "target_kt", "remaining_m"):
            if f in ctl:
                rec[f] = ctl[f]
        if self._fh is not None:                  # file only: never fills the in-memory event list
            self._fh.write(json.dumps(_clean(rec)) + "\n")
            self._fh.flush()

    def touchdown(self, t: float, stats: dict) -> None:
        self._write({"k": "touchdown", "t": t, **stats})

    def event(self, t: float, name: str, **kw) -> None:
        self._write({"k": "event", "t": t, "name": name, **kw})

    def error(self, t: float, msg: str, exc: Optional[BaseException] = None) -> None:
        tb = "".join(traceback.format_exception(type(exc), exc, exc.__traceback__)) if exc else ""
        self._write({"k": "error", "t": t, "msg": msg, "tb": tb})

    def end(self, t: float, result: str, **kw) -> None:
        self._write({"k": "end", "t": t, "result": result, **kw})

    def close(self) -> None:
        if self._fh is not None:
            self._fh.close()
            self._fh = None


def read(path) -> list:
    out = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line:
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                pass        # truncated last line after a crash
    return out


def grade_touchdown(sink_fpm: float, cross_m: Optional[float] = None, bounced: bool = False) -> str:
    s = abs(sink_fpm)
    g = "A" if s < 150 else "B" if s < 250 else "C" if s < 400 else "D" if s < 600 else "F"
    if cross_m is not None and abs(cross_m) > 12 and g in "AB":
        g = "C"
    if bounced and g in "AB":
        g = "C"
    return g


def summarize(path) -> str:
    """Human-readable report: duration, phase timeline, touchdown + grade, anomalies."""
    recs = read(path)
    if not recs:
        return f"{path}: empty log"
    meta = next((r for r in recs if r["k"] == "meta"), {})
    samples = [r for r in recs if r["k"] == "sample"]
    phases = [r for r in recs if r["k"] == "phase"]
    errors = [r for r in recs if r["k"] == "error"]
    events = [r for r in recs if r["k"] == "event"]
    tds = [r for r in recs if r["k"] == "touchdown"]
    end = next((r for r in reversed(recs) if r["k"] == "end"), None)
    lines = [f"Flight log {Path(path).name}"]
    if meta:
        lines.append("  aircraft: %s   route: %s -> %s" % (meta.get("aircraft"), meta.get("origin"),
                                                           meta.get("destination")))
    t0 = samples[0]["t"] if samples else 0.0
    t1 = max(samples[-1]["t"] if samples else 0.0, end["t"] if end else 0.0)
    lines.append(f"  sim time: {(t1 - t0) / 60:.1f} min   samples: {len(samples)}   "
                 f"result: {end['result'] if end else 'NO END RECORD (crash/kill?)'}")
    if phases:
        lines.append("  phases:")
        for i, p in enumerate(phases):
            nxt = phases[i + 1]["t"] if i + 1 < len(phases) else t1
            lines.append(f"    {p['to']:<12} t={p['t'] - t0:7.0f}s  dur={nxt - p['t']:6.0f}s"
                         + (f"  ({p['reason']})" if p.get("reason") else ""))
    if samples:
        lines.append("  max alt %.0f ft, max ias %.0f kt, min fuel %.1f gal" % (
            max(s["alt_msl_ft"] or 0 for s in samples), max(s["ias_kt"] or 0 for s in samples),
            min(s["fuel_gal"] or 0 for s in samples)))
    anomalies = []
    for td in tds:
        sink = td.get("sink_fpm", td.get("vs_fpm"))
        if sink is not None:
            g = grade_touchdown(sink, td.get("cross_m"), bool(td.get("bounced")))
            lines.append("  touchdown: sink %.0f fpm  ias %.0f kt  cross %s m  -> grade %s" % (
                abs(sink), td.get("ias_kt", float("nan")),
                "%.1f" % td["cross_m"] if td.get("cross_m") is not None else "?", g))
            if g in ("D", "F"):
                anomalies.append(f"hard landing ({abs(sink):.0f} fpm)")
    if not tds:
        lines.append("  touchdown: none recorded")
    for e in events:
        if e["name"] in ("go_around", "safety", "takeover", "engine_failure", "crash", "rate",
                         "timeout", "retry"):
            anomalies.append(f"{e['name']} @ {e['t'] - t0:.0f}s " + " ".join(
                f"{k}={v}" for k, v in e.items() if k not in ("k", "t", "name")))
    for e in errors:
        anomalies.append(f"error @ {e['t'] - t0:.0f}s: {e['msg']}")
    lines.append("  anomalies: " + ("none" if not anomalies else ""))
    lines += [f"    - {a}" for a in anomalies[:40]]
    if len(anomalies) > 40:
        lines.append(f"    ... {len(anomalies) - 40} more")
    return "\n".join(lines)


# ====================================================================================== flight notes
def _dur(sec: float) -> str:
    sec = max(0, int(sec))
    return f"{sec // 3600}h {sec % 3600 // 60:02d}m" if sec >= 3600 else f"{sec // 60}m {sec % 60:02d}s"


def build_flight_note(path, extra: Optional[dict] = None) -> tuple:
    """-> (markdown, verdict, info) from a JSONL run log. ``extra``: career data (credits,
    hourly_rate, ingame_grade, career=True)."""
    extra = extra or {}
    recs = read(path)
    meta = next((r for r in recs if r["k"] == "meta"), {})
    samples = [r for r in recs if r["k"] == "sample"]
    phases = [r for r in recs if r["k"] == "phase"]
    events = [r for r in recs if r["k"] == "event"]
    errors = [r for r in recs if r["k"] == "error"]
    stat = [r for r in recs if r["k"] == "status"]
    td = next((r for r in recs if r["k"] == "touchdown"), None)
    end = next((r for r in reversed(recs) if r["k"] == "end"), None)
    t0 = samples[0]["t"] if samples else 0.0
    t1 = max(samples[-1]["t"] if samples else 0.0, end["t"] if end else 0.0)
    ok = bool(end and end["result"] == "ok")
    reason = (end or {}).get("reason", "") if end else "no end record (crash/kill?)"
    gas = [e for e in events if e["name"] == "go_around"]
    safety = [e for e in events if e["name"] == "safety"]
    crashed = any(e["name"] == "crash" for e in events) or "crash" in str(reason)
    sink = (td or {}).get("sink_fpm")
    grade = grade_touchdown(sink, td.get("cross_m"), bool(td.get("bounced"))) if td and sink is not None else "-"
    if crashed:
        verdict = "Crashed"
    elif not ok:
        verdict = f"Aborted: {reason or 'unknown'}"
    elif gas:
        verdict = f"Go-around x{len(gas)}"
    elif grade in ("D", "F"):
        verdict = "Rough landing"
    elif safety or errors:
        verdict = "Flight OK with warnings"
    else:
        verdict = "Smooth flight"
    ig = str(extra.get("ingame_grade") or "unknown").upper() if extra.get("ingame_grade") else "unknown"
    when = time.localtime(meta.get("wall", time.time()))
    lines = [f"# Flight note: {meta.get('origin', '?')} -> {meta.get('destination', '?')}", "",
             f"- Date: {time.strftime('%Y-%m-%d %H:%M', when)}",
             f"- Aircraft: {meta.get('aircraft', '?')}",
             f"- Duration (sim): {_dur(t1 - t0)}",
             f"- Result: {'OK' if ok else 'FAILED'} ({reason or 'ok'})",
             f"- **Verdict: {verdict}**",
             f"- In-game grade: {ig}   |   our landing grade: {grade}"]
    if "credits" in extra or "hourly_rate" in extra:
        lines.append(f"- Credits earned: {extra.get('credits', 'unknown')}   per hour: "
                     f"{extra.get('hourly_rate', 'unknown')}")
    elif extra.get("career"):
        lines.append("- Credits earned: unknown")
    lines += ["", "## Phases", "", "| Phase | Start | Duration |", "|---|---|---|"]
    for i, p in enumerate(phases):
        nxt = phases[i + 1]["t"] if i + 1 < len(phases) else t1
        lines.append(f"| {p['to']} | {_dur(p['t'] - t0)} | {_dur(nxt - p['t'])} |")
    tips = []
    lines += ["", "## Details", ""]
    air = next((s for s in samples if s["phase"] in ("takeoff", "climb") and not s["on_ground"]), None)
    tk = [r["status"] for r in stat if r["phase"] == "takeoff"]
    cl = max((abs(s.get("cross_m") or 0) for s in tk), default=None)
    if air:
        lines.append(f"- Takeoff: liftoff at {air['ias_kt']:.0f} kt" + (
            f", max centreline error {cl:.1f} m" if cl is not None else ""))
    else:
        lines.append("- Takeoff: not reached")
    cr = [s for s in samples if s["phase"] == "cruise"]
    spread = 0.0
    if cr:
        alts = [s["alt_msl_ft"] for s in cr]
        spread = max(alts) - min(alts)
        ap = sum(1 for s in cr if s["ap_master"]) / len(cr)
        rates = sorted({s["sim_rate"] for s in cr})
        lines.append(f"- Cruise: alt {min(alts):.0f}-{max(alts):.0f} ft (spread {spread:.0f} ft), "
                     f"speed {sum(s['ias_kt'] for s in cr) / len(cr):.0f} kt avg, "
                     f"{'autopilot' if ap > 0.5 else 'hand-flown'} ({ap * 100:.0f}% AP), "
                     f"sim rate {'/'.join(f'{r:g}x' for r in rates)}")
    else:
        lines.append("- Cruise: none (short flight)")
    ap_st = [r["status"] for r in stat if r["phase"] == "approach"]
    gate = next((s.get("gate") for s in ap_st if s.get("gate")), None)
    gate_agl = next((s.get("agl_ft") for s in ap_st if s.get("gate")), None)
    stable = (gate == "stable") if gate else None
    lines.append("- Approach stabilised: " + (
        "unknown" if stable is None else ("yes" if stable else "NO (" + str(gate) + ")")) + (
        f" (gate checked at ~{gate_agl:.0f} ft AGL)" if gate_agl else ""))
    if gas:
        lines.append("- Go-arounds: " + "; ".join(f"{e.get('reason', '?')} @ {e['t'] - t0:.0f}s" for e in gas))
    along = cross = None
    if td:
        along, cross = td.get("along_m"), td.get("cross_m")
        lines.append(f"- Landing: sink {abs(sink):.0f} fpm, centreline {cross if cross is not None else '?'} m, "
                     f"{along if along is not None else '?'} m past threshold, "
                     f"bounce {'yes' if td.get('bounced') else 'no'}, grade **{grade}**")
    else:
        lines.append("- Landing: no touchdown recorded")
    ph = {p["to"] for p in phases}
    lines.append(f"- Taxi out: {'ok' if 'takeoff' in ph else 'not completed'}; "
                 f"taxi in/shutdown: {'ok' if 'done' in ph and ok else 'not completed'}")
    lines.append(f"- Safety watchdog interventions: {len(safety)}" + (
        " (" + "; ".join(sorted({str(e.get('alert', '')) for e in safety}))[:200] + ")" if safety else ""))
    anomalies = [f"{e['name']} @ {e['t'] - t0:.0f}s" for e in events
                 if e["name"] in ("timeout", "taxi_stuck", "retry", "takeover", "engine_failure", "divert",
                                  "disconnect")]
    anomalies += [f"error: {e['msg']}" for e in errors]
    lines.append("- Anomalies/errors: " + ("none" if not anomalies else "; ".join(anomalies[:10])))
    # ---- hints
    if spread > 300:
        tips.append("Cruise altitude wandered >300 ft: tune VS/altitude capture gains.")
    if gas:
        tips.append("Go-around flown: check approach speed/path gate tolerances for this aircraft.")
    if along is not None and along > 700:
        tips.append("Touchdown long: raise flare height or reduce approach speed margin.")
    if along is not None and along < 50:
        tips.append("Touchdown short: lower flare height / check glidepath aim point.")
    if sink is not None and abs(sink) > 300:
        tips.append("Firm landing: lengthen the flare (raise flare_height_ft / flare pitch).")
    if cross is not None and abs(cross) > 8:
        tips.append("Off centreline at touchdown: tune decrab or localizer tracking.")
    if td and td.get("bounced"):
        tips.append("Bounce: reduce touchdown speed or flare pitch rate.")
    if safety:
        tips.append("Safety watchdog fired: review the alerts above before the next flight.")
    if not ok:
        tips.append("Flight did not finish: read the log's error records first (" + str(reason) + ").")
    if ig not in ("S", "UNKNOWN"):
        cost = []
        if sink is not None and abs(sink) > 200:
            cost.append(f"landing sink rate ({abs(sink):.0f} fpm)")
        if cross is not None and abs(cross) > 5:
            cost.append(f"centreline offset ({cross:.1f} m)")
        if stable is False or gas:
            cost.append("approach stability / go-around")
        if safety:
            cost.append("hard manoeuvres (watchdog fired)")
        if spread > 300:
            cost.append("off-altitude / off-route cruise")
        tips.insert(0, f"In-game grade {ig}, below S. Likely cost: " + (", ".join(cost) or "none of our "
                    "metrics stands out") + ". The exact in-game scoring formula is not public; these "
                    "are guesses.")
    lines += ["", "## To improve", ""]
    lines += [f"{i}. {t}" for i, t in enumerate(tips[:3], 1)] if tips else ["1. Nothing obvious; keep these settings."]
    info = {"verdict": verdict, "grade": grade, "ok": ok, "origin": meta.get("origin", "?"),
            "destination": meta.get("destination", "?"), "aircraft": meta.get("aircraft", "?"),
            "when": when, "duration": _dur(t1 - t0), "ingame": ig}
    return "\n".join(lines) + "\n", verdict, info


def write_flight_note(run_path, notes_dir=None, extra: Optional[dict] = None,
                      rewrite=None) -> Optional[Path]:
    """Write runs/notes/<date>_<origin>-<dest>_<aircraft>.md and prepend a line to INDEX.md
    (with a trend of the last 10 in-game grades). Never raises; returns the note path or None."""
    try:
        import re
        run_path = Path(run_path)
        text, verdict, i = build_flight_note(run_path, extra)
        d = Path(notes_dir) if notes_dir else run_path.parent / "notes"
        d.mkdir(parents=True, exist_ok=True)
        ac = re.sub(r"[^A-Za-z0-9]+", "_", str(i["aircraft"])).strip("_")[:30] or "aircraft"
        stem = f"{time.strftime('%Y-%m-%d_%H%M', i['when'])}_{i['origin']}-{i['destination']}_{ac}"
        p = d / f"{stem}.md"
        n = 1
        if rewrite is not None and Path(rewrite).exists():
            p = Path(rewrite)
        while p.exists() and rewrite is None:
            p = d / f"{stem}_{n}.md"
            n += 1
        p.write_text(text, encoding="utf-8")
        line = (f"- {time.strftime('%Y-%m-%d %H:%M', i['when'])} | {i['origin']}->{i['destination']} | "
                f"{i['aircraft']} | {i['duration']} | {verdict} | landing {i['grade']} | "
                f"in-game {i['ingame']} | [{p.name}]({p.name})")
        idx = d / "INDEX.md"
        old = [l for l in idx.read_text(encoding="utf-8").splitlines() if l.startswith("- ")] if idx.exists() else []
        old = [l for l in old if f"[{p.name}]" not in l]
        rows = [line] + old
        trend = " ".join(re.search(r"in-game (\S+)", r).group(1) if re.search(r"in-game (\S+)", r) else "?"
                         for r in rows[:10])
        idx.write_text("# Flight notes (newest first)\n\nIn-game grade trend (last 10, newest first): "
                       + trend + "\n\n" + "\n".join(rows) + "\n", encoding="utf-8")
        return p
    except Exception:  # noqa: BLE001 - a note must never break a flight
        return None


def recent_notes(notes_dir, n: int = 5) -> list:
    try:
        idx = Path(notes_dir) / "INDEX.md"
        return [l[2:] for l in idx.read_text(encoding="utf-8").splitlines() if l.startswith("- ")][:n]
    except Exception:  # noqa: BLE001
        return []
