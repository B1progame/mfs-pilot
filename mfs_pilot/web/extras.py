"""Read-only data for the dashboard pages: past flights and their paths, totals, aircraft profile, logs."""
from __future__ import annotations

import dataclasses
import json
import math
import re
import time
from pathlib import Path
from typing import Optional

from ..logbook import RUNS_DIR, grade_touchdown

_SKIP_PREFIX = ("demo", "test")
_RUNNING_S = 120.0          # a log without an end record that was written this recently is still flying
_cache: dict = {}
_POS = re.compile(r'"lat": (-?\d+(?:\.\d+)?), "lon": (-?\d+(?:\.\d+)?)')
_PATH_POINTS = 100          # per flight, enough for a small outline
_JUMP_NM = 5.0              # further than this between two samples is a reposition, not flying
_MOVED_NM = 0.2             # below this a log is an attempt that never got going


def _leg_nm(a: tuple, b: tuple) -> float:
    dx = ((b[1] - a[1] + 180) % 360 - 180) * math.cos(math.radians((a[0] + b[0]) / 2))
    return math.hypot(dx, b[0] - a[0]) * 60


def _thin(points: list, n: int = _PATH_POINTS) -> list:
    if len(points) > n:
        step = (len(points) - 1) / (n - 1)
        points = [points[round(i * step)] for i in range(n)]
    return [[round(a, 4), round(b, 4)] for a, b in points]


def _summarize(path: Path) -> Optional[dict]:
    meta = td = end = first = last = prev = None
    points, dist = [], 0.0
    with path.open(encoding="utf-8", errors="replace") as f:
        for line in f:
            if '"k": "sample"' in line:
                first = first or line
                last = line
                m = _POS.search(line)
                if m:
                    pos = (float(m.group(1)), float(m.group(2)))
                    if abs(pos[0]) > 0.01 or abs(pos[1]) > 0.01:       # 0/0: the sim had no position yet
                        leg = _leg_nm(prev, pos) if prev else 0.0
                        if leg <= _JUMP_NM:
                            dist += leg
                        points.append(pos)
                        prev = pos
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
        "duration_s": dur, "distance_nm": round(dist, 1), "path": _thin(points), "result": (end or {}).get("result"), "reason": (end or {}).get("reason"),
        "sink_fpm": sink,
        "grade": grade_touchdown(sink, td.get("cross_m"), bool(td.get("bounced"))) if sink is not None else None,
    }


def recent_flights(directory=None, limit: Optional[int] = 12) -> list:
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
        if limit and len(out) >= limit:
            break
    return out


def _earned(directory: Path) -> Optional[int]:
    """Credits the career loop really recorded (runs/career_log.jsonl); None when there is no record."""
    total = None
    try:
        lines = (directory / "career_log.jsonl").read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return None
    for line in lines:
        try:
            rec = json.loads(line)
            if rec.get("ok") and isinstance(rec.get("reward"), int):
                total = (total or 0) + rec["reward"]
        except (ValueError, AttributeError):
            continue
    return total


def app_version() -> str:
    try:
        text = (RUNS_DIR.parent / "pyproject.toml").read_text(encoding="utf-8")
        return re.search(r'^version\s*=\s*"([^"]+)"', text, re.M).group(1)
    except (OSError, AttributeError):
        try:
            from importlib.metadata import version
            return version("mfs-pilot")
        except Exception:  # noqa: BLE001 - the version is decoration only
            return ""


def overview(directory=None, recent: int = 8, routes: int = 12) -> dict:
    """Everything the home screen shows. Totals count only flights that actually moved."""
    d = Path(directory) if directory else RUNS_DIR
    rows = recent_flights(d, limit=None)
    flown = [r for r in rows if r["distance_nm"] >= _MOVED_NM]
    bare = lambda r: {k: v for k, v in r.items() if k != "path"}
    return {"flights": [bare(r) for r in rows[:recent]], "routes": flown[:routes],
            "totals": {"flights": len(flown), "seconds": sum(r["duration_s"] or 0 for r in flown),
                       "distance_nm": round(sum(r["distance_nm"] for r in flown), 1)},
            "earned": _earned(d), "version": app_version()}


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
