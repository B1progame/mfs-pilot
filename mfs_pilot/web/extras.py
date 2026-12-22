"""Read-only data for the dashboard pages: past flights, aircraft profile, radio/intercom logs."""
from __future__ import annotations

import dataclasses
import json
import re
import time
from pathlib import Path
from typing import Optional

from ..logbook import RUNS_DIR, grade_touchdown

_SKIP_PREFIX = ("demo", "test")
_RUNNING_S = 120.0          # a log without an end record that was written this recently is still flying
_cache: dict = {}


def _summarize(path: Path) -> Optional[dict]:
    meta = td = end = first = last = None
    with path.open(encoding="utf-8", errors="replace") as f:
        for line in f:
            if '"k": "sample"' in line:
                first = first or line
                last = line
                continue
            for kind in ("meta", "touchdown", "end"):
                if f'"k": "{kind}"' in line:
                    try:
                        rec = json.loads(line)
                    except json.JSONDecodeError:
                        break
                    if kind == "meta":
                        meta = rec
                    elif kind == "touchdown":
                        td = rec
                    else:
                        end = rec
                    break
    if not meta:
        return None
    dur = None
    try:
        dur = round(json.loads(last)["t"] - json.loads(first)["t"])
    except (TypeError, KeyError, json.JSONDecodeError):
        pass
    sink = (td or {}).get("sink_fpm")
    return {
        "file": path.name, "wall": meta.get("wall") or path.stat().st_mtime,
        "origin": meta.get("origin"), "destination": meta.get("destination"), "aircraft": meta.get("aircraft"),
        "duration_s": dur, "result": (end or {}).get("result"), "reason": (end or {}).get("reason"),
        "sink_fpm": sink,
        "grade": grade_touchdown(sink, td.get("cross_m"), bool(td.get("bounced"))) if sink is not None else None,
    }


def recent_flights(directory=None, limit: int = 12) -> list:
    d = Path(directory) if directory else RUNS_DIR
    files = []
    for p in d.glob("*.jsonl"):
        if p.name.lower().startswith(_SKIP_PREFIX):
            continue
        try:
            st = p.stat()
        except OSError:
            continue
        files.append((st.st_mtime, st.st_size, p))
    out = []
    for mtime, size, p in sorted(files, reverse=True, key=lambda x: x[0]):
        key = (str(p), mtime, size)
        if key not in _cache:
            try:
                _cache[key] = _summarize(p)
            except OSError:
                continue
        row = _cache[key]
        if row:
            row = dict(row)
            row["running"] = row["result"] is None and time.time() - mtime < _RUNNING_S
            out.append(row)
        if len(out) >= limit:
            break
    return out


def aircraft_info(title: str, directory=None) -> dict:
    """The profile the pilot would use for this aircraft title (start/shutdown sequences left out)."""
    from .. import profile as P
    if not title:
        return {"title": "", "profile": None, "generic": True}
    ac = P.load_for_title(title, directory)
    data = dataclasses.asdict(ac)
    for k in ("start_sequence", "shutdown_sequence", "title_match"):
        data.pop(k, None)
    extra = data.pop("extra", {}) or {}
    data["flap_detents"] = extra.get("flap_detents")
    data["max_crosswind_kt"] = extra.get("max_crosswind_kt")
    data["pattern_altitude_agl_ft"] = extra.get("pattern_altitude_agl_ft")
    data["has_spoilers"] = extra.get("has_spoilers")
    data["verified"] = extra.get("verified")
    return {"title": title, "profile": data, "generic": P.match_score(ac, title) == 0}


def _tail(path: Path, lines: int) -> list:
    try:
        with path.open("rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 32768))
            text = f.read().decode("utf-8", "replace")
    except OSError:
        return []
    return [ln for ln in text.splitlines() if ln.strip()][-lines:]


_OPTION = re.compile(r"""index=(\d+), text=(?:'((?:[^'\\]|\\.)*)'|"((?:[^"\\]|\\.)*)")""")


def radio_logs(directory=None, lines: int = 40) -> dict:
    d = Path(directory) if directory else RUNS_DIR

    def split(ln: str) -> dict:
        m = re.match(r"(\d\d:\d\d:\d\d)\s+(.*)", ln)
        return {"t": m.group(1), "text": m.group(2)} if m else {"t": "", "text": ln}

    atc = []
    for ln in _tail(d / "atc.log", lines):
        row = split(ln)
        opts = _OPTION.findall(row["text"])
        if opts:
            row["text"] = "   ".join(f"{i}  {(a or b)[:90]}" for i, a, b in opts)
        elif row["text"] == "[]":
            continue
        row["text"] = row["text"][:400]
        atc.append(row)
    return {"intercom": [split(x) for x in _tail(d / "intercom.log", lines)], "atc": atc}
