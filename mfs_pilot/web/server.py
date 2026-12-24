"""Local dashboard server (stdlib only).

    python -m mfs_pilot.web.server --demo            # synthetic flight, http://127.0.0.1:8765
    handle = start_server(bus, port=8765, open_browser=False); ...; handle.stop()
"""
from __future__ import annotations

import argparse
import json
import os
import math
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional
from urllib.parse import parse_qs, urlparse

from . import extras
from .bus import MANUAL_ACTIONS, StatusBus

STATIC_DIR = Path(__file__).parent / "static"
HOST = "127.0.0.1"
STREAM_HZ = 10.0
_LOCAL_HOSTS = ("127.0.0.1", "localhost", "[::1]")


SHELL_COMMANDS = ("autoupdate:1", "autoupdate:0", "on_top:1", "on_top:0", "fullscreen")


def _shell_state() -> dict:
    """What the desktop shell told us about itself; {"shell": False} in a plain browser."""
    version = os.environ.get("MFS_SHELL_VERSION")
    if not version:
        return {"shell": False}
    try:
        with open(os.path.join(os.environ.get("MFS_SHELL_CONFIG", ""), "update.json"), encoding="utf-8") as f:
            saved = dict(json.load(f))
    except (OSError, ValueError, TypeError):
        saved = {}
    return {"shell": True, "version": version, "autoupdate": saved.get("enabled", True) is not False,
            "on_top": saved.get("on_top") is True}

class _Handler(BaseHTTPRequestHandler):
    server_version = "mfs-pilot-ui"
    protocol_version = "HTTP/1.1"

    bus: StatusBus
    stop_event: threading.Event
    keys_allowed: bool = True       # off for the demo: it must never type into a real game
    remote = None                   # phone control (web/remote.py), when the app offers it

    def log_message(self, fmt, *args):  # keep the console quiet
        pass

    # ---- helpers ----------------------------------------------------------
    def _send(self, code: int, body: bytes, ctype: str, extra: Optional[dict] = None) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code: int, obj) -> None:
        self._send(code, json.dumps(obj, separators=(",", ":")).encode("utf-8"),
                   "application/json; charset=utf-8")

    def _origin_ok(self) -> bool:
        origin = self.headers.get("Origin")
        if not origin:
            return True
        host = urlparse(origin).hostname or ""
        return host in ("127.0.0.1", "localhost", "::1")

    def _host_ok(self) -> bool:
        """Reject DNS rebinding: these routes show the flights and the logs."""
        host = (self.headers.get("Host") or "").rsplit(":", 1)[0]
        return host in _LOCAL_HOSTS

    def _extra_get(self, path: str) -> bool:
        if path not in ("/api/flights", "/api/aircraft", "/api/logs", "/api/shell"):
            return False
        if not self._host_ok() or not self._origin_ok():
            self._json(403, {"ok": False, "error": "forbidden"})
        elif path == "/api/shell":
            self._json(200, _shell_state())
        elif path == "/api/flights":
            self._json(200, extras.overview())
        elif path == "/api/logs":
            self._json(200, extras.radio_logs())
        elif path == "/api/aircraft":
            snap = self.bus.get_snapshot(False)
            title = snap["setup"].get("aircraft") or (snap["scan"].get("summary") or {}).get("aircraft") or ""
            try:
                self._json(200, extras.aircraft_info(str(title)))
            except (OSError, ValueError) as e:
                self._json(500, {"ok": False, "error": str(e)})
        return True

    def _manual(self, data: dict) -> None:
        self._json(*do_manual(self.bus, str(data.get("action")), self.keys_allowed))

    def _local_only(self) -> bool:
        """For the pairing key: stricter than the other routes. Only this very page on this PC: loopback
        Host, an Origin (if any) that is exactly it, and a header no other site can send without a
        preflight (which this server never answers)."""
        origin = self.headers.get("Origin")
        return (self._host_ok() and self.headers.get("X-MFS-Local") == "1"
                and (not origin or origin == "http://" + (self.headers.get("Host") or ""))
                and self.headers.get("Sec-Fetch-Site") in (None, "same-origin", "none")
                and (self.headers.get("Content-Type") or "").startswith("application/json"))

    def _phone(self) -> None:
        if not self._local_only():
            self.close_connection = True
            return self._json(403, {"ok": False, "error": "forbidden"})
        if self.remote is None:
            self.close_connection = True          # the body stays unread
            return self._json(404, {"ok": False, "error": "unavailable"})
        try:
            n = int(self.headers.get("Content-Length") or 0)
            data = json.loads(self.rfile.read(max(0, min(n, 1024))) or b"{}")
            action = data.get("action")
            if action in ("on", "off"):
                if action == "on" and not self.remote.available():
                    return self._json(409, {"ok": False, "error": "missing"})
                self.remote.set_enabled(action == "on")
            elif action == "add":
                err = self.remote.add_device()
                if err:
                    return self._json(409, {"ok": False, "error": err})
            elif action == "remove":
                ident = data.get("id")
                if not isinstance(ident, str) or not ident:
                    return self._json(400, {"ok": False, "error": "bad request"})
                self.remote.remove(ident)
            elif action == "remove_all":
                self.remote.remove()
            elif action != "status":
                return self._json(400, {"ok": False, "error": "unknown action"})
            self._json(200, dict(self.remote.info(), ok=True))
        except (ValueError, TypeError, AttributeError, OSError):
            self._json(400, {"ok": False, "error": "bad request"})

    # ---- routes -----------------------------------------------------------
    def do_GET(self):
        url = urlparse(self.path)
        if url.path in ("/", "/index.html"):
            try:
                body = (STATIC_DIR / "index.html").read_bytes()
            except OSError:
                return self._send(404, b"index.html missing", "text/plain")
            return self._send(200, body, "text/html; charset=utf-8")
        if url.path == "/api/snapshot":
            return self._json(200, self.bus.get_snapshot(True))
        if url.path == "/api/stream":
            return self._stream(parse_qs(url.query))
        if self._extra_get(url.path):
            return
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        path = urlparse(self.path).path
        if path == "/api/remote":
            return self._phone()
        if path in ("/api/update", "/api/shell"):
            if not (self._origin_ok() and self._host_ok()):
                return self._json(403, {"ok": False, "error": "forbidden origin"})
            cmd = "check_update"
            if path == "/api/shell":
                try:
                    n = int(self.headers.get("Content-Length") or 0)
                    cmd = str(json.loads(self.rfile.read(min(n, 1024)) or b"{}").get("cmd"))
                except (ValueError, TypeError, AttributeError):
                    cmd = ""
                if cmd not in SHELL_COMMANDS:
                    return self._json(400, {"ok": False, "error": "unknown command"})
            print(f"MFS_SHELL:{cmd}", flush=True)     # the desktop shell reads our output
            return self._json(200, {"ok": True})
        if path not in ("/api/command", "/api/manual"):
            return self._send(404, b"not found", "text/plain")
        if not self._origin_ok() or (path == "/api/manual" and not self._host_ok()):
            return self._json(403, {"ok": False, "error": "forbidden origin"})
        try:
            n = int(self.headers.get("Content-Length") or 0)
            data = json.loads(self.rfile.read(min(n, 65536)) or b"{}")
            if path == "/api/manual":
                return self._manual(data)
            name = data.get("name") or data.get("command")
            cmd = self.bus.push_command(str(name), data.get("value"))
        except (ValueError, TypeError, json.JSONDecodeError) as e:
            return self._json(400, {"ok": False, "error": str(e)})
        self._json(200, {"ok": True, "command": cmd})

    def _stream(self, q: dict) -> None:
        bus = self.bus
        try:
            ev_seq = int((q.get("since_event") or [bus.get_snapshot(False)["event_seq"]])[0])
            sa_seq = int((q.get("since_sample") or [bus.get_snapshot(False)["sample_seq"]])[0])
        except ValueError:
            ev_seq = sa_seq = 0
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        career_rev = plan_rev = route_rev = -1
        dec_seq = int((q.get("since_decision") or ["0"])[0] or 0)
        trk_seq = int((q.get("since_track") or ["0"])[0] or 0)
        period = 1.0 / STREAM_HZ
        try:
            while not self.stop_event.is_set():
                snap = bus.get_snapshot(False)
                msg = {"snap": snap}
                evs = bus.events_since(ev_seq)
                if evs:
                    ev_seq = evs[-1]["seq"]
                    msg["events"] = evs
                sams = bus.samples_since(sa_seq)
                if sams:
                    sa_seq = sams[-1]["seq"]
                    msg["samples"] = sams
                if snap["career_rev"] != career_rev:
                    career_rev = snap["career_rev"]
                    msg["income"] = bus.income_history()
                decs = bus.decisions_since(dec_seq)
                if decs:
                    dec_seq = decs[-1]["seq"]
                    msg["decisions"] = decs
                trk = bus.track_since(trk_seq)
                if trk:
                    trk_seq = trk[-1][0]
                    msg["track"] = trk
                if snap["route_rev"] != route_rev:
                    route_rev = snap["route_rev"]
                    msg["route"] = bus.route()
                if snap["plan_rev"] != plan_rev:
                    plan_rev = snap["plan_rev"]
                    msg["plan"] = bus.plan()
                self.wfile.write(b"data: " + json.dumps(msg, separators=(",", ":")).encode() + b"\n\n")
                self.wfile.flush()
                self.stop_event.wait(period)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass


def do_manual(bus: StatusBus, action: str, keys_allowed: bool) -> tuple:
    """The manual buttons, for the local page and for a paired phone. -> (http code, body)."""
    if action in MANUAL_ACTIONS:
        if not bus.push_manual(action):
            return 409, {"ok": False, "error": "no_sim"}
    elif action in ("enter", "atc_window"):
        if not keys_allowed:
            return 409, {"ok": False, "error": "demo"}
        from ..ui import intercom
        (intercom.press_enter if action == "enter" else intercom.open_atc_window)()
    else:
        return 400, {"ok": False, "error": f"unknown action: {action}"}
    return 200, {"ok": True}


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False  # on Windows SO_REUSEADDR would let us steal another app's port


class ServerHandle:
    def __init__(self, httpd: _Server, thread: threading.Thread, stop_event: threading.Event,
                 demo: Optional["DemoFeeder"] = None):
        self.httpd, self.thread, self._stop_event, self.demo = httpd, thread, stop_event, demo
        self.port = httpd.server_address[1]
        self.url = f"http://{HOST}:{self.port}/"
        self.remote = httpd.RequestHandlerClass.remote

    def stop(self) -> None:
        self._stop_event.set()
        if self.remote:
            self.remote.close()
        if self.demo:
            self.demo.stop()
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join(timeout=3)


def start_server(bus: StatusBus, port: int = 8765, open_browser: bool = False,
                 demo: bool = False, remote=None) -> ServerHandle:
    stop_event = threading.Event()
    handler = type("Handler", (_Handler,), {"bus": bus, "stop_event": stop_event, "keys_allowed": not demo,
                                        "remote": remote})
    httpd = _Server((HOST, port), handler)
    thread = threading.Thread(target=httpd.serve_forever, kwargs={"poll_interval": 0.2},
                              name="mfs-pilot-web", daemon=True)
    thread.start()
    feeder = None
    if demo:
        feeder = DemoFeeder(bus)
        feeder.start()
    handle = ServerHandle(httpd, thread, stop_event, feeder)
    if open_browser:
        webbrowser.open(handle.url)
    return handle


# --------------------------------------------------------------------------
# Demo feeder: a synthetic flight so the UI can be built and shown standalone.
# --------------------------------------------------------------------------
class DemoFeeder(threading.Thread):
    LAT0, LON0 = 47.4582, 8.5555
    ELEV0, ELEV1 = 1400.0, 1290.0
    # route in metres east/north from the departure threshold
    PTS = [(-700, 350), (0, 0), (1030, -2830), (6500, -14500), (-6000, -31000),
           (-17000, -37000), (-27500, -30000), (-37000, -30000), (-40200, -30000), (-40800, -29300)]
    NAMES = {3: "TOPEX", 4: "MIDAS", 5: "FINAL1"}
    # phase, seconds, path vertex from, to, ias0, ias1, agl0, agl1, flaps, gear
    TABLE = [
        ("preflight", 5, 0, 0, 0, 0, 0, 0, 0.0, 1), ("engine_start", 5, 0, 0, 0, 0, 0, 0, 0.0, 1),
        ("taxi_out", 12, 0, 1, 0, 14, 0, 0, 0.2, 1), ("takeoff", 9, 1, 2, 14, 82, 0, 60, 0.2, 1),
        ("climb", 16, 2, 3, 82, 110, 60, 3800, 0.0, 0), ("cruise", 20, 3, 4, 110, 118, 3800, 3800, 0.0, 0),
        ("descent", 14, 4, 5, 118, 96, 3800, 1800, 0.0, 0), ("approach", 10, 5, 6, 96, 78, 1800, 700, 0.5, 1),
        ("landing", 9, 6, 7, 78, 64, 700, 0, 1.0, 1), ("rollout", 6, 7, 8, 64, 8, 0, 0, 1.0, 1),
        ("taxi_in", 8, 8, 9, 8, 6, 0, 0, 0.0, 1), ("shutdown", 5, 9, 9, 0, 0, 0, 0, 0.0, 1),
    ]

    def __init__(self, bus: StatusBus, hz: float = 10.0):
        super().__init__(name="mfs-pilot-demo", daemon=True)
        self.bus, self.dt = bus, 1.0 / hz
        self._halt = threading.Event()
        self.credits = 0.0
        self.flights = 0
        self.t0 = time.time()

    def stop(self) -> None:
        self._halt.set()

    def _xy(self, vi: float):
        i = min(int(vi), len(self.PTS) - 2)
        f = vi - i
        (x0, y0), (x1, y1) = self.PTS[i], self.PTS[i + 1]
        return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, math.degrees(math.atan2(x1 - x0, y1 - y0)) % 360

    def _ll(self, x, y):
        lat = self.LAT0 + y / 111320.0
        return lat, self.LON0 + x / (111320.0 * math.cos(math.radians(self.LAT0)))

    def _plan(self):
        from ..types import Plan, Runway, Waypoint
        dep_h = math.degrees(math.atan2(self.PTS[2][0], self.PTS[2][1])) % 360
        a = self._ll(*self.PTS[7]); b = self._ll(*self.PTS[8])
        dep = Runway("LSZH", "16", self.LAT0, self.LON0, dep_h, 3000.0)
        arr = Runway("LSZR", "27", a[0], a[1], 270.0, 3200.0, far_lat=b[0], far_lon=b[1])
        wps = [Waypoint(*self._ll(*self.PTS[i]), alt_ft=3800, name=n) for i, n in self.NAMES.items()]
        p = self._ll(*self.PTS[9])
        return Plan("LSZH", "LSZR", dep, arr, 5200.0, wps, p[0], p[1])

    def run(self) -> None:
        from ..types import Phase, State
        bus = self.bus
        bus.set_setup(connection={"state": "demo", "detail": "Synthetic flight, no simulator attached"},
                      aircraft="Cessna 172 Skyhawk (demo)", profile="c172.json",
                      capabilities={"autopilot": True, "gps_nav": True, "ils_approach": True,
                                    "autothrottle": False, "retractable_gear": False, "atc_menu": True},
                      calibration=[{"name": "Elevator direction", "state": "done", "detail": "sign +1"},
                                   {"name": "Aileron direction", "state": "done", "detail": "sign +1"},
                                   {"name": "Nose wheel steering", "state": "done", "detail": "sign +1"},
                                   {"name": "Throttle response", "state": "running", "detail": "step 3 of 5"},
                                   {"name": "Brake authority", "state": "pending", "detail": ""}])
        bus.set_plan(self._plan())
        bus.push_event("info", "Demo flight started")
        bus.set_session(status="running", message="Demo flight")
        bus.set_scan(found=True, problems=[], fuel_gal=38.0, summary={
            "aircraft": "Cessna 172 Skyhawk (demo)", "origin": "LSZH", "destination": "LSZR",
            "dep_runway": "16", "arr_runway": "27", "distance_nm": 22.0, "cruise_alt_ft": 3800,
            "wind": "240 at 6 kt", "fuel": 38.0, "waypoints": [{"name": n} for n in self.NAMES.values()]})
        paused = False
        mode, user_rate, rate = "auto", 1.0, 1.0
        CAPS = {"cruise": 16.0, "climb": 4.0, "descent": 2.0}
        LEAD_S = 6.0
        while not self._halt.is_set():
            flight_t = 0.0
            total = sum(r[1] for r in self.TABLE)
            last_alt = self.ELEV0
            last_hdg = self._xy(0)[2]
            hdg_s = last_hdg
            bank = 0.0
            cur = None
            while flight_t < total and not self._halt.is_set():
                for cmd in bus.pop_commands():
                    n = cmd["name"]
                    if n == "pause": paused = True; bus.push_event("info", "Demo paused")
                    elif n == "resume": paused = False; bus.push_event("info", "Demo resumed")
                    elif n == "set_sim_rate": mode, user_rate = "manual", float(cmd["value"])
                    elif n == "rate_mode": mode = cmd["value"]
                    elif n == "kill": flight_t = total; bus.push_event("error", "Emergency stop received")
                    elif n == "stop": flight_t = total; bus.push_event("warn", "Stop received, ending flight")
                acc = 0.0
                row = self.TABLE[-1]
                for r in self.TABLE:
                    if flight_t < acc + r[1]:
                        row = r; break
                    acc += r[1]
                # sim-rate logic of the demo: same shape as the real pilot (cap per phase, lead time)
                cap, why = CAPS.get(row[0], 1.0), "ground, approach and landing need 1x" if row[0] not in CAPS else ""
                if row[0] in CAPS:
                    left = max(0.0, acc + row[1] - flight_t)
                    okr = [q for q in (1.0, 2.0, 4.0, 8.0, 16.0) if q <= cap and (row[0] != "cruise" or left >= LEAD_S * q)]
                    if row[0] == "cruise" and okr and okr[-1] < cap:
                        cap, why = okr[-1], "top of descent is close"
                    elif row[0] == "climb": why = "climbing"
                    elif row[0] == "descent": why = "descending"
                want = user_rate if mode == "manual" else (4.0 if row[0] == "cruise" else 1.0)
                forced = mode == "manual" and want > cap + 1e-6
                rate = min(want, cap) if mode == "manual" else min(want, cap)
                if forced:
                    bus.raise_alarm("rate_forced", "warn", f"Sim rate lowered from {want:g}x to {rate:g}x: {why}", sound=True)
                else:
                    bus.clear_alarm("rate_forced")
                bus.set_rate_state(mode=mode, user_rate=user_rate, actual=rate, target=rate, cap=cap,
                                   cap_reason=why, forced=forced, paused_reason="paused by you" if paused else "")
                if not paused:
                    flight_t += self.dt * rate
                ph, dur, v0, v1, i0, i1, g0, g1, flaps, gear = row
                f = min(1.0, max(0.0, (flight_t - acc) / dur))
                e = f * f * (3 - 2 * f) if ph in ("taxi_out", "rollout") else f
                x, y, hdg = self._xy(v0 + (v1 - v0) * e)
                if v0 == v1:
                    hdg = last_hdg
                ias = i0 + (i1 - i0) * f
                agl = g0 + (g1 - g0) * f
                elev = self.ELEV0 + (self.ELEV1 - self.ELEV0) * min(1, max(0, (flight_t - 60) / 60))
                alt = elev + agl
                vs = (alt - last_alt) / self.dt * 60 if not paused else 0.0
                last_alt = alt
                dh = ((hdg - hdg_s + 540) % 360) - 180
                hdg_s += dh * 0.12
                bank += (max(-25, min(25, dh * 2.2)) - bank) * 0.1
                gamma = math.degrees(math.atan2(vs / 60.0, max(1.0, ias * 1.688)))
                pitch = gamma + (2.5 if agl > 1 or ph == "takeoff" else 0.0)
                lat, lon = self._ll(x, y)
                airborne = agl > 5
                s = State(t=flight_t, lat=lat, lon=lon, alt_msl_ft=alt, alt_agl_ft=agl, ias_kt=ias,
                          gs_kt=ias * 1.03, vs_fpm=vs, pitch_deg=pitch, bank_deg=bank,
                          heading_true=hdg_s % 360, heading_mag=(hdg_s - 3) % 360, track_true=hdg_s % 360,
                          on_ground=not airborne, gear_down=bool(gear), flaps=flaps,
                          throttle=0.0 if ph in ("preflight", "shutdown") else 0.3 + 0.5 * (ias > 20),
                          engine_running=ph not in ("preflight", "shutdown"), rpm=2300 if ias > 20 else 900,
                          fuel_gal=38 - flight_t * 0.05, paused=paused, sim_rate=rate,
                          ap_master=ph in ("climb", "cruise", "descent", "approach"),
                          ap_hdg=ph in ("climb", "cruise", "descent"), ap_alt=ph == "cruise",
                          ap_vs=ph in ("climb", "descent"), ap_nav=ph == "approach", ap_apr=ph == "approach",
                          ap_alt_target_ft=3800, gps_wp_dist_m=max(0.0, 9000 - 300 * f),
                          gps_xtk_m=8 * math.sin(flight_t), nav_loc_valid=ph in ("approach", "landing"),
                          nav_loc_err_deg=0.4 * math.sin(flight_t / 3), nav_gs_valid=ph in ("approach", "landing"),
                          nav_gs_err_deg=0.2 * math.cos(flight_t / 3), surface_is_runway=ph in ("takeoff", "rollout"),
                          com1_mhz=118.1, transponder=1200)
                bus.set_progress({"overall_pct": round(min(99.0, flight_t / total * 100.0), 1), "phase": ph,
                                  "phase_pct": round(f * 100.0, 1), "dist_to_go_nm": round(22.0 * (1 - flight_t / total), 1),
                                  "route_pct": round(flight_t / total * 100.0, 1),
                                  "eta_wall_s": round((total - flight_t) / max(rate, 0.25)),
                                  "phases": {r[0]: (100.0 if flight_t >= sum(x[1] for x in self.TABLE[:i + 1]) else
                                                    (round(f * 100.0, 1) if r[0] == ph else 0.0))
                                             for i, r in enumerate(self.TABLE)}})
                if ph != cur:
                    cur = ph
                    bus.push_event("info", f"Phase: {ph.replace('_', ' ')}")
                    if ph == "landing":
                        bus.push_event("info", "Cleared to land runway 27")
                bus.publish(s, Phase(ph), {
                    "mode": "hold" if ph == "cruise" else ph, "elevator": round(0.1 * math.sin(flight_t / 2), 3),
                    "aileron": round(bank / 60, 3), "throttle": round(s.throttle, 2),
                    "target_ias_kt": round(i1), "target_alt_ft": 3800, "xtk_m": round(s.gps_xtk_m, 1),
                    "stable": ph in ("cruise", "approach")}, {})
                self._halt.wait(self.dt)
            if self._halt.is_set():
                break
            self.flights += 1
            self.credits += 7400 + 300 * (self.flights % 3)
            bus.set_career_stats(credits_session=self.credits, flights=self.flights,
                                 income_per_hour=61000 + 900 * self.flights,
                                 last_grade=["Smooth", "Good", "Firm"][self.flights % 3],
                                 job="Charter, LSZH to LSZR", next_action="Accept the next job from the board")
            bus.push_event("info", f"Landing grade recorded, credits {int(self.credits)}")
            bus.set_progress({"overall_pct": 100.0, "phase": "done", "phase_pct": 100.0, "eta_wall_s": 0,
                              "phases": {r[0]: 100.0 for r in self.TABLE}})
            bus.set_session(status="complete", message="Flight complete, landing grade A",
                            result={"ok": True, "grade": "A", "reason": "demo"})
            self._halt.wait(4.0)
            bus.set_session(status="running", message="Demo flight", result=None)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="mfs-pilot dashboard")
    ap.add_argument("--demo", action="store_true", help="feed the dashboard with a synthetic flight")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--open", action="store_true", help="open the browser")
    a = ap.parse_args(argv)
    bus = StatusBus()
    h = start_server(bus, a.port, open_browser=a.open, demo=a.demo)
    print(f"Dashboard on {h.url}" + (" (demo)" if a.demo else ""))
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        h.stop()


if __name__ == "__main__":
    main()
