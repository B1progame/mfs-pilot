"""Thread-safe status bus between the pilot (producer) and the dashboard (consumer).

Pilot side:   bus.publish(state, phase, controller_status, extra)
              bus.push_event("info", "text")
              bus.set_career_stats(credits_session=..., flights=...)
              bus.set_plan(plan)
              for cmd in bus.pop_commands(): ...
Server side:  bus.get_snapshot(), bus.events_since(seq), bus.push_command(name, value)
"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import fields, is_dataclass
from typing import Any, Callable, Optional

COMMANDS = ("pause", "resume", "stop", "kill", "skip_to_phase", "set_sim_rate_max",
            "start_flight", "set_sim_rate", "rate_mode", "ack_alarm", "rescan", "divert")
RATE_MIN, RATE_MAX = 0.25, 128.0
MANUAL_ACTIONS = ("flaps_up", "flaps_down")   # sim actions, run on the thread that owns the sim
MANUAL_TTL_S = 3.0
LEVELS = ("debug", "info", "warn", "error")
CONNECTED_TIMEOUT_S = 3.0

_STATE_SKIP = {"raw"}


def _num(v: Any, nd: int = 4) -> Any:
    if isinstance(v, float):
        if math.isnan(v) or math.isinf(v):
            return 0.0
        return round(v, nd)
    return v


def state_to_dict(state: Any) -> dict:
    """Shallow, JSON-safe dict of a State dataclass (or plain dict)."""
    if isinstance(state, dict):
        return {k: _num(v, 5) for k, v in state.items() if k not in _STATE_SKIP}
    out = {}
    for f in fields(state):
        if f.name in _STATE_SKIP:
            continue
        v = getattr(state, f.name)
        out[f.name] = _num(v, 6 if f.name in ("lat", "lon") else 4)
    return out


def _phase_name(phase: Any) -> str:
    if phase is None:
        return ""
    return str(getattr(phase, "value", phase))


def _clean(obj: Any, depth: int = 0) -> Any:
    """Make arbitrary dict content JSON-safe."""
    if depth > 6:
        return str(obj)
    if isinstance(obj, dict):
        return {str(k): _clean(v, depth + 1) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [_clean(v, depth + 1) for v in obj]
    if isinstance(obj, float):
        return _num(obj)
    if isinstance(obj, (int, str, bool)) or obj is None:
        return obj
    if hasattr(obj, "value"):
        return _clean(obj.value, depth + 1)
    return str(obj)


def _offset(lat: float, lon: float, heading_deg: float, dist_m: float) -> tuple:
    h = math.radians(heading_deg)
    dlat = dist_m * math.cos(h) / 111320.0
    dlon = dist_m * math.sin(h) / (111320.0 * max(0.05, math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


def _runway_dict(rw: Any) -> Optional[dict]:
    if rw is None:
        return None
    g = lambda n, d=0.0: getattr(rw, n, d)  # noqa: E731
    lat, lon = float(g("threshold_lat")), float(g("threshold_lon"))
    flat, flon = float(g("far_lat")), float(g("far_lon"))
    if not flat and not flon:
        flat, flon = _offset(lat, lon, float(g("heading_true")), float(g("length_m")))
    return {
        "icao": g("icao", ""), "ident": g("ident", ""),
        "lat": round(lat, 6), "lon": round(lon, 6),
        "far_lat": round(flat, 6), "far_lon": round(flon, 6),
        "heading": _num(float(g("heading_true"))), "length_m": _num(float(g("length_m"))),
    }


def plan_to_dict(plan: Any) -> Optional[dict]:
    if plan is None:
        return None
    wps = []
    for w in getattr(plan, "waypoints", None) or []:
        wps.append({"lat": round(float(w.lat), 6), "lon": round(float(w.lon), 6),
                    "alt_ft": _num(w.alt_ft), "name": getattr(w, "name", "")})
    return {
        "origin": getattr(plan, "origin", ""), "destination": getattr(plan, "destination", ""),
        "cruise_alt_ft": _num(float(getattr(plan, "cruise_alt_ft", 0.0))),
        "dep_runway": _runway_dict(getattr(plan, "dep_runway", None)),
        "arr_runway": _runway_dict(getattr(plan, "arr_runway", None)),
        "waypoints": wps,
        "parking": {"lat": getattr(plan, "parking_lat", 0.0), "lon": getattr(plan, "parking_lon", 0.0)},
    }


class StatusBus:
    def __init__(self, sample_capacity: int = 600, event_capacity: int = 200,
                 sample_interval_s: float = 0.5, income_capacity: int = 300,
                 track_capacity: int = 600, track_interval_s: float = 2.0, mind_log_capacity: int = 200,
                 clock: Callable[[], float] = time.time):
        self._lock = threading.RLock()
        self._clock = clock
        self._sample_interval = sample_interval_s
        self._samples: deque = deque(maxlen=sample_capacity)
        self._events: deque = deque(maxlen=event_capacity)
        self._income: deque = deque(maxlen=income_capacity)
        self._commands: deque = deque(maxlen=64)
        self._event_seq = 0
        self._sample_seq = 0
        self._last_sample_t = 0.0
        self._last_publish = 0.0
        self._state: dict = {}
        self._phase = ""
        self._controller: dict = {}
        self._extra: dict = {}
        self._setup: dict = {}
        self._career: dict = {}
        self._career_rev = 0
        self._plan: Optional[dict] = None
        self._plan_rev = 0
        self._paused_cmd = False
        self._sim_rate_max = 1.0
        self._rate: dict = {"mode": "auto", "user_rate": 1.0}
        self._alarms: dict = {}
        self._alarm_seq = 0
        self._session: dict = {"status": "waiting_sim", "message": "Waiting for MSFS"}
        self._scan: dict = {}
        self._progress: dict = {}
        self._mind: dict = {}
        self._mind_log: deque = deque(maxlen=mind_log_capacity)
        self._mind_seq = 0
        self._track: deque = deque(maxlen=track_capacity)       # [seq, lat, lon, alt_ft, ias_kt]
        self._track_interval = track_interval_s
        self._track_seq = 0
        self._last_track_t = -1e9
        self._route: Optional[dict] = None
        self._route_fixes: list = []
        self._route_rev = 0
        self.manual_handler: Optional[Callable[[str], None]] = None
        self._manual: deque = deque(maxlen=8)

    # ---- manual sim actions ----------------------------------------------
    def push_manual(self, name: str) -> bool:
        """Queue a manual sim action. False when nothing is there to carry it out."""
        if name not in MANUAL_ACTIONS:
            raise ValueError(f"unknown action: {name!r}")
        with self._lock:
            if self.manual_handler is None:
                return False
            self._manual.append((self._clock(), name))
        return True

    def _run_manual(self) -> None:
        """Called from publish(), i.e. on the sim thread, so the handler may talk to SimConnect."""
        with self._lock:
            todo = list(self._manual)
            self._manual.clear()
        for ts, name in todo:
            if self._clock() - ts > MANUAL_TTL_S:     # never fire a click late
                continue
            try:
                self.manual_handler(name)
            except Exception as e:  # noqa: BLE001 - a button must never break a flight
                self.push_event("warn", f"Manual action {name} failed: {e}")

    # ---- pilot side -------------------------------------------------------
    def publish(self, state: Any, phase: Any = None, controller_status: Optional[dict] = None,
                extra: Optional[dict] = None) -> None:
        if self._manual:
            self._run_manual()
        now = self._clock()
        sd = state_to_dict(state)
        with self._lock:
            self._state = sd
            self._phase = _phase_name(phase)
            self._controller = _clean(controller_status or {})
            if extra:
                ex = _clean(extra)
                self._extra = ex
                for k in ("connection", "aircraft", "profile", "capabilities", "calibration"):
                    if k in ex:
                        self._setup[k] = ex[k]
            self._last_publish = now
            if now - self._last_sample_t >= self._sample_interval:
                self._last_sample_t = now
                self._sample_seq += 1
                self._samples.append(self._make_sample(sd, now))
            if (now - self._last_track_t >= self._track_interval
                    and (sd.get("lat") or sd.get("lon"))):
                self._last_track_t = now
                self._track_seq += 1
                self._track.append([self._track_seq, sd.get("lat", 0.0), sd.get("lon", 0.0),
                                    round(sd.get("alt_msl_ft", 0.0)), round(sd.get("ias_kt", 0.0))])

    def _make_sample(self, sd: dict, now: float) -> dict:
        return {
            "seq": self._sample_seq, "ts": round(now, 2), "phase": self._phase,
            "lat": sd.get("lat", 0.0), "lon": sd.get("lon", 0.0),
            "alt": sd.get("alt_msl_ft", 0.0), "agl": sd.get("alt_agl_ft", 0.0),
            "ias": sd.get("ias_kt", 0.0), "gs": sd.get("gs_kt", 0.0),
            "vs": sd.get("vs_fpm", 0.0), "hdg": sd.get("heading_mag", sd.get("heading_true", 0.0)),    # as the cockpit shows it
        }

    def push_event(self, level: str, text: str) -> None:
        level = level if level in LEVELS else "info"
        with self._lock:
            self._event_seq += 1
            self._events.append({"seq": self._event_seq, "ts": round(self._clock(), 2),
                                 "level": level, "text": str(text)})

    def set_career_stats(self, **stats: Any) -> None:
        """Merge career stats. Known keys: credits_session, income_per_hour, flights,
        last_grade, job, next_action. Records an income point whenever credits_session is given."""
        now = self._clock()
        with self._lock:
            self._career.update(_clean(stats))
            if "credits_session" in stats:
                try:
                    self._income.append([round(now, 1), float(stats["credits_session"])])
                except (TypeError, ValueError):
                    pass
            self._career_rev += 1

    def set_plan(self, plan: Any) -> None:
        with self._lock:
            self._plan = plan_to_dict(plan)
            self._plan_rev += 1
            self._route_fixes = []
            self._route = self._build_route()
            self._route_rev += 1

    def set_route_fixes(self, fixes: list) -> None:
        """Extra fixes the pilot generated (arrival lead-in, final fix) so the map can draw them."""
        with self._lock:
            self._route_fixes = [{"lat": round(float(w.lat), 6), "lon": round(float(w.lon), 6),
                                  "alt_ft": _num(getattr(w, "alt_ft", None) or 0.0),
                                  "name": getattr(w, "name", "")} for w in fixes or []][:40]
            self._route = self._build_route()
            self._route_rev += 1

    def _build_route(self) -> Optional[dict]:
        p = self._plan
        if not p:
            return None
        airports = []
        for role, rw in (("departure", p.get("dep_runway")), ("arrival", p.get("arr_runway"))):
            if rw:
                airports.append({"role": role, "icao": rw.get("icao") or p.get(
                    "origin" if role == "departure" else "destination", ""),
                    "lat": round((rw["lat"] + rw["far_lat"]) / 2.0, 6),
                    "lon": round((rw["lon"] + rw["far_lon"]) / 2.0, 6)})
        return {"origin": p.get("origin"), "destination": p.get("destination"),
                "cruise_alt_ft": p.get("cruise_alt_ft"), "waypoints": p.get("waypoints", []),
                "fixes": list(self._route_fixes), "dep_runway": p.get("dep_runway"),
                "arr_runway": p.get("arr_runway"), "airports": airports, "parking": p.get("parking")}

    def set_mind(self, mind: dict) -> None:
        """Latest Mind snapshot. Its ``decisions`` are merged into the 200-entry ring buffer by seq."""
        m = _clean(mind or {})
        decs = m.pop("decisions", None) or []
        with self._lock:
            for d in decs:
                if d.get("seq", 0) > self._mind_seq:
                    self._mind_seq = d["seq"]
                    self._mind_log.append(d)
            self._mind = m

    def decisions_since(self, seq: int) -> list:
        with self._lock:
            return [d for d in self._mind_log if d["seq"] > seq]

    def track_since(self, seq: int) -> list:
        with self._lock:
            return [p for p in self._track if p[0] > seq]

    def route(self) -> Optional[dict]:
        with self._lock:
            return self._route

    def route_rev(self) -> int:
        with self._lock:
            return self._route_rev

    def set_rate_state(self, **kw: Any) -> None:
        """Sim-rate state: mode, user_rate, actual, target, cap, cap_reason, paused_reason ..."""
        with self._lock:
            self._rate.update(_clean(kw))

    def raise_alarm(self, key: str, level: str, text: str, sound: bool = False) -> bool:
        """Raise (or update) an alarm. Returns True when it is new or its text changed (UI may beep)."""
        level = level if level in ("info", "warn", "critical") else "warn"
        with self._lock:
            cur = self._alarms.get(key)
            if cur and cur["text"] == text and cur["level"] == level:
                return False
            self._alarm_seq += 1
            self._alarms[key] = {"key": key, "level": level, "text": str(text), "sound": bool(sound),
                                 "seq": self._alarm_seq, "ts": round(self._clock(), 2), "acked": False}
        self.push_event("error" if level == "critical" else "warn" if level == "warn" else "info",
                        f"Alarm: {text}")
        return True

    def clear_alarm(self, key: str) -> None:
        with self._lock:
            self._alarms.pop(key, None)

    def alarms(self) -> list:
        with self._lock:
            return sorted(self._alarms.values(), key=lambda a: a["seq"])

    def set_session(self, **kw: Any) -> None:
        """Session status: status (waiting_sim|connecting|scanning|ready|no_plan|running|complete|error),
        message, detail ..."""
        with self._lock:
            self._session.update(_clean(kw))

    def set_scan(self, **kw: Any) -> None:
        """Result of scanning the flight loaded in the sim: found, summary, problems."""
        with self._lock:
            self._scan = _clean(kw)

    def set_progress(self, progress: dict) -> None:
        with self._lock:
            self._progress = _clean(progress)

    def set_setup(self, **kw: Any) -> None:
        with self._lock:
            self._setup.update(_clean(kw))

    def pop_commands(self) -> list:
        with self._lock:
            out = list(self._commands)
            self._commands.clear()
            return out

    # ---- dashboard side ---------------------------------------------------
    def push_command(self, name: str, value: Any = None) -> dict:
        if name not in COMMANDS:
            raise ValueError(f"unknown command: {name!r}")
        if name == "set_sim_rate_max":
            try:
                value = float(value)
            except (TypeError, ValueError):
                raise ValueError("set_sim_rate_max needs a number") from None
            if not (0 < value <= 128):
                raise ValueError("sim rate must be in (0, 128]")
        elif name == "set_sim_rate":
            try:
                value = float(value)
            except (TypeError, ValueError):
                raise ValueError("set_sim_rate needs a number") from None
            if not (RATE_MIN <= value <= RATE_MAX):
                raise ValueError(f"sim rate must be in [{RATE_MIN}, {RATE_MAX}]")
        elif name == "rate_mode":
            value = str(value or "").lower()
            if value not in ("auto", "manual", "unlocked"):
                raise ValueError("rate_mode must be 'auto' or 'manual'")
        elif name == "start_flight":
            value = "force" if value == "force" else None
        elif name == "ack_alarm":
            value = None if value in (None, "", "all") else str(value)
        elif name == "skip_to_phase":
            if value is not None:
                value = str(value)
                if value.lower() in ("none", ""):
                    value = None
        else:
            value = None
        cmd = {"name": name, "value": value, "ts": round(self._clock(), 2)}
        with self._lock:
            self._commands.append(cmd)
            if name == "pause":
                self._paused_cmd = True
            elif name in ("resume", "stop", "kill"):
                self._paused_cmd = False
            elif name == "set_sim_rate_max":
                self._sim_rate_max = value
            elif name == "set_sim_rate":
                self._rate.update(mode="unlocked" if self._rate.get("mode") == "unlocked" else "manual", user_rate=value)
            elif name == "rate_mode":
                self._rate["mode"] = value
            elif name == "ack_alarm":
                for k, a in self._alarms.items():
                    if value is None or k == value:
                        a["acked"] = True
                self._commands.pop()            # handled here, the pilot does not need it
        label = name if value is None else f"{name} {value}"
        self.push_event("warn" if name in ("stop", "kill") else "info", f"Command: {label}")
        return cmd

    def events_since(self, seq: int) -> list:
        with self._lock:
            return [e for e in self._events if e["seq"] > seq]

    def samples_since(self, seq: int) -> list:
        with self._lock:
            return [s for s in self._samples if s["seq"] > seq]

    def get_snapshot(self, include_history: bool = True) -> dict:
        now = self._clock()
        with self._lock:
            age = (now - self._last_publish) if self._last_publish else None
            connected = age is not None and age < CONNECTED_TIMEOUT_S
            snap = {
                "ts": round(now, 2),
                "connected": connected,
                "age_s": None if age is None else round(age, 2),
                "phase": self._phase,
                "paused": bool(self._state.get("paused")) or self._paused_cmd,
                "state": dict(self._state),
                "controller": dict(self._controller),
                "extra": dict(self._extra),
                "setup": dict(self._setup),
                "career": dict(self._career),
                "career_rev": self._career_rev,
                "plan_rev": self._plan_rev,
                "sim_rate_max": self._sim_rate_max,
                "rate": dict(self._rate),
                "alarms": sorted(self._alarms.values(), key=lambda a: a["seq"]),
                "alarm_seq": self._alarm_seq,
                "session": dict(self._session),
                "scan": dict(self._scan),
                "progress": dict(self._progress),
                "mind": dict(self._mind, decision_seq=self._mind_seq),
                "track_seq": self._track_seq,
                "route_rev": self._route_rev,
                "event_seq": self._event_seq,
                "sample_seq": self._sample_seq,
                "pending_commands": len(self._commands),
            }
            snap["mind"]["decisions"] = list(self._mind_log)[-(200 if include_history else 8):]
            if include_history:
                snap["track"] = list(self._track)
                snap["route"] = self._route
                snap["plan"] = self._plan
                snap["career"]["history"] = list(self._income)
                snap["events"] = list(self._events)
                snap["samples"] = list(self._samples)
            return snap

    def plan(self) -> Optional[dict]:
        with self._lock:
            return self._plan

    def income_history(self) -> list:
        with self._lock:
            return list(self._income)
