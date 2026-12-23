"""MSFS 2024 adapter (SimConnect).

Design
  * ``MsfsSim`` holds ALL conversion logic (units, signs, changed-only, pause/crash detection).
  * The raw SimConnect transport is a small injectable object (``backend``) so the logic is unit
    testable without the simulator. ``PackageBackend`` is the real one, built on the PyPI
    ``SimConnect`` package's ctypes layer (DLL, dispatch thread, event mapping) but NOT on its
    slow one-variable-at-a-time ``AircraftRequests`` cache.
  * Reads: one SimConnect data definition containing every variable, streamed every visual frame
    by a periodic request. ``read()`` just snapshots the newest sample (zero blocking calls).
  * Writes: key events by name (cached mapping). Only changed values are transmitted
    (plus an optional periodic re-send so a stray joystick/sim reset cannot leave us stale).

Everything marked "UNVERIFIED" below has to be confirmed live in MSFS 2024.

Backend protocol (what a fake must implement):
    open() -> None                       raises ConnectionError if sim not reachable
    close() -> None
    alive() -> bool
    define(vars: list[(name, unit)]) -> list[bool]   which vars are valid; starts the stream
    latest(after_seq: int, timeout: float) -> Optional[(seq, values: list[float|None])]
    send_event(name: str, value: int) -> bool        value already wrapped to 0..2^32-1
    set_var(name: str, unit: str, value: float) -> bool
    read_string(name: str) -> str
    read_var(name: str, unit: str) -> Optional[float]   one-shot static read
    set_input_event(name: str, value: float) -> bool
    list_input_events() -> list[str]
"""
from __future__ import annotations

import logging
import time
from typing import Callable, Optional

from ..geo import wrap180, wrap360
from ..profile import generic
from ..types import Aircraft, Controls, State

log = logging.getLogger("mfs_pilot.msfs")

AXIS = 16383
SIM_RATES = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0, 64.0, 128.0)

# SURFACE TYPE enum values that are paved/runway-like (used only if ON ANY RUNWAY is unavailable)
_PAVED_SURFACES = {0, 4, 17, 18, 19, 20, 23}


class SimDisconnected(ConnectionError):
    """Raised by read() when the sim connection is lost; call connect() again."""
    code = "disconnected"


class SimConnectError(ConnectionError):
    """Connection failure with a machine-readable reason.

    code: ``dll`` (library missing / wrong bitness / cannot load), ``refused`` (SimConnect_Open
    failed: MSFS not running or other privilege level), ``no_open_reply`` (Open accepted but MSFS
    never answered: main menu, loading, or DLL mismatch), ``not_in_flight`` (connected, but no
    aircraft SimVar answers).
    """

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


# Fatal reasons: retrying cannot help, so connect() stops at once instead of waiting out the timeout.
_FATAL_CODES = {"dll"}


def simconnect_dll_candidates() -> list:
    """SimConnect.dll paths to try, best first. ``None`` = the DLL bundled with the PyPI package.

    The package's bundled DLL predates MSFS 2024; the retail SDK DLL is preferred (old project's
    finding). Override with MSFS2024_SIMCONNECT_DLL / MSFS_SIMCONNECT_DLL."""
    import os
    out: list = []
    for env in ("MSFS2024_SIMCONNECT_DLL", "MSFS_SIMCONNECT_DLL"):
        v = os.environ.get(env)
        if v and os.path.isfile(v) and v not in out:
            out.append(v)
    for c in (r"C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll",
              r"C:\MSFS SDK\SimConnect SDK\lib\SimConnect.dll"):
        if os.path.isfile(c) and c not in out:
            out.append(c)
    out.append(None)
    return out


# key, SimVar name, unit
VARS = [
    ("abs_time", "ABSOLUTE TIME", "seconds"),
    ("lat", "PLANE LATITUDE", "degrees"),
    ("lon", "PLANE LONGITUDE", "degrees"),
    ("alt_msl", "PLANE ALTITUDE", "feet"),
    ("alt_ind", "INDICATED ALTITUDE", "feet"),
    ("alt_agl", "PLANE ALT ABOVE GROUND", "feet"),
    ("ias", "AIRSPEED INDICATED", "knots"),
    ("gs", "GROUND VELOCITY", "knots"),
    ("vs", "VERTICAL SPEED", "feet per minute"),
    ("pitch", "PLANE PITCH DEGREES", "degrees"),
    ("bank", "PLANE BANK DEGREES", "degrees"),
    ("hdg_true", "PLANE HEADING DEGREES TRUE", "degrees"),
    ("hdg_mag", "PLANE HEADING DEGREES MAGNETIC", "degrees"),
    ("track", "GPS GROUND TRUE TRACK", "degrees"),
    ("magvar", "MAGNETIC COMPASS", "degrees"),  # replaced below by MAGVAR (kept distinct key)
    ("on_ground", "SIM ON GROUND", "bool"),
    ("gear", "GEAR HANDLE POSITION", "bool"),
    ("flaps", "FLAPS HANDLE PERCENT", "percent over 100"),
    ("throttle", "GENERAL ENG THROTTLE LEVER POSITION:1", "percent over 100"),
    ("combustion", "GENERAL ENG COMBUSTION:1", "bool"),
    ("rpm", "GENERAL ENG RPM:1", "rpm"),
    ("fuel", "FUEL TOTAL QUANTITY", "gallons"),
    ("crash_flag", "CRASH FLAG", "number"),
    ("crash_seq", "CRASH SEQUENCE", "number"),
    ("sim_rate", "SIMULATION RATE", "number"),
    ("ap_master", "AUTOPILOT MASTER", "bool"),
    ("ap_hdg", "AUTOPILOT HEADING LOCK", "bool"),
    ("ap_alt", "AUTOPILOT ALTITUDE LOCK", "bool"),
    ("ap_vs", "AUTOPILOT VERTICAL HOLD", "bool"),
    ("ap_nav", "AUTOPILOT NAV1 LOCK", "bool"),
    ("ap_apr", "AUTOPILOT APPROACH HOLD", "bool"),
    ("ap_alt_tgt", "AUTOPILOT ALTITUDE LOCK VAR:1", "feet"),
    ("ap_vs_tgt", "AUTOPILOT VERTICAL HOLD VAR:1", "feet per minute"),
    ("ap_hdg_tgt", "AUTOPILOT HEADING LOCK DIR:1", "degrees"),
    ("ap_spd_tgt", "AUTOPILOT AIRSPEED HOLD VAR", "knots"),
    ("wp_bearing", "GPS WP BEARING", "degrees"),
    ("gps_wp_lat", "GPS WP NEXT LAT", "degrees"),
    ("gps_wp_lon", "GPS WP NEXT LON", "degrees"),
    ("gps_plan", "GPS IS ACTIVE FLIGHT PLAN", "bool"),
    ("wp_dist", "GPS WP DISTANCE", "meters"),
    ("xtk", "GPS WP CROSS TRK", "meters"),
    ("loc_valid", "NAV HAS LOCALIZER:1", "bool"),
    ("cdi", "NAV CDI:1", "number"),
    ("gs_valid", "NAV HAS GLIDE SLOPE:1", "bool"),
    ("gs_err", "NAV GLIDE SLOPE ERROR:1", "degrees"),
    ("dme", "NAV DME:1", "meters"),
    ("on_runway", "ON ANY RUNWAY", "bool"),
    ("surface", "SURFACE TYPE", "enum"),
    ("com1", "COM ACTIVE FREQUENCY:1", "mhz"),
    ("xpdr", "TRANSPONDER CODE:1", "bco16"),
    ("parking", "BRAKE PARKING POSITION", "bool"),
    ("trim", "ELEVATOR TRIM POSITION", "degrees"),
    ("rot_x", "ROTATION VELOCITY BODY X", "degrees per second"),
    ("rot_y", "ROTATION VELOCITY BODY Y", "degrees per second"),
    ("rot_z", "ROTATION VELOCITY BODY Z", "degrees per second"),
    ("mixture", "GENERAL ENG MIXTURE LEVER POSITION:1", "percent over 100"),
    ("stall", "STALL WARNING", "bool"),
    ("tas", "AIRSPEED TRUE", "knots"),
    ("wind_dir", "AMBIENT WIND DIRECTION", "degrees"),
    ("wind_spd", "AMBIENT WIND VELOCITY", "knots"),
    ("slp", "SEA LEVEL PRESSURE", "millibars"),
    ("baro", "KOHLSMAN SETTING MB:1", "millibars"),
]
# MAGVAR is the real variable (not MAGNETIC COMPASS); fix the placeholder above.
VARS[[v[0] for v in VARS].index("magvar")] = ("magvar", "MAGVAR", "degrees")
_KEYS = [v[0] for v in VARS]


from .weather_vars import WeatherVarsMixin


class MsfsSim(WeatherVarsMixin):
    """Sim implementation for the real simulator. See module docstring."""

    def __init__(self, backend=None, profile: Optional[Aircraft] = None, *,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep,
                 resend_interval: float = 1.0,
                 connect_timeout: float = 60.0,
                 disconnect_timeout: float = 5.0,
                 ap_write_vars: bool = True):
        self.backend = backend if backend is not None else PackageBackend()
        self.profile = profile or generic()
        self._clock, self._sleep = clock, sleep
        self.resend_interval = resend_interval
        self.connect_timeout = connect_timeout
        self.disconnect_timeout = disconnect_timeout
        self.ap_write_vars = ap_write_vars
        self.ap_index = 1
        self.connected = False
        self._valid: list = []
        self._seq = -1
        self._last_state: Optional[State] = None
        self._last_sample_wall = 0.0
        self._abs_prev: Optional[float] = None
        self._frozen_since: Optional[float] = None
        self._rate_prev = None            # (t, pitch, bank, hdg)
        self._rates = (0.0, 0.0, 0.0)
        self._sent: dict = {}             # channel -> (value, wall time)
        self._parking_toggled_at = -1e9
        self._next_tick: Optional[float] = None
        self._caps: Optional[dict] = None

    # ------------------------------------------------------------------ profile helpers
    def set_profile(self, ac: Aircraft) -> None:
        self.profile = ac
        self._sent.clear()

    def _x(self, key: str, default):
        return self.profile.extra.get(key, default)

    # ------------------------------------------------------------------ connection
    def connect(self, timeout: Optional[float] = None) -> None:
        """Connect with exponential backoff (0.5 s -> 5 s). Raises SimDisconnected on timeout.

        The error text carries the real reason of the last attempt (``.code`` as well), never a
        silent hang. ``timeout`` overrides ``connect_timeout`` for this call."""
        limit = self.connect_timeout if timeout is None else timeout
        start = self._clock()
        delay = 0.5
        attempts = 0
        while True:
            attempts += 1
            try:
                self.backend.close()
            except Exception:
                pass
            try:
                self.backend.open()
                self._valid = list(self.backend.define([(n, u) for _, n, u in VARS]))
                self.connected = True
                break
            except Exception as e:  # noqa: BLE001 - any failure means "not yet"
                self.connected = False
                code = getattr(e, "code", "refused")
                waited = self._clock() - start
                if code in _FATAL_CODES or (limit and waited > limit):
                    err = SimDisconnected(
                        f"could not connect to MSFS [{code}] after {attempts} attempt(s), "
                        f"{waited:.0f} s: {e}")
                    err.code = code
                    raise err from e
                log.info("MSFS not reachable [%s] (%s); retrying in %.1fs", code, e, delay)
                self._sleep(delay)
                delay = min(5.0, delay * 1.6)
        bad = [VARS[i][1] for i, ok in enumerate(self._valid) if not ok]
        if bad:
            log.warning("SimVars not available (read as 0): %s", bad)
        self._reset_runtime()
        # wait for the first sample so read() can be called immediately
        t0 = self._clock()
        while self._clock() - t0 < 10.0:
            if self.backend.latest(-1, 0.25) is not None:
                return
        raise SimDisconnected("connected but no SimVar data arrived within 10 s")

    def reconnect(self) -> None:
        self.connected = False
        self.connect()

    def _reset_runtime(self) -> None:
        self._seq = -1
        self._sent.clear()
        self._abs_prev = None
        self._frozen_since = None
        self._rate_prev = None
        self._rates = (0.0, 0.0, 0.0)
        self._next_tick = None

    def close(self) -> None:
        self.connected = False
        try:
            self.backend.close()
        except Exception:
            pass

    # ------------------------------------------------------------------ reading
    def read(self) -> State:
        if not self.connected:
            raise SimDisconnected("not connected")
        now = self._clock()
        got = None
        try:
            got = self.backend.latest(self._seq, 0.25)
            if got is None:
                got = self.backend.latest(-1, 0.0)   # newest, even if stale
                fresh = False
            else:
                fresh = True
            alive = self.backend.alive()
        except Exception as e:  # noqa: BLE001
            self.connected = False
            raise SimDisconnected(str(e)) from e
        if not alive:
            self.connected = False
            raise SimDisconnected("SimConnect connection closed (sim quit?)")
        if got is None:
            if now - self._last_sample_wall > self.disconnect_timeout and self._last_sample_wall:
                self.connected = False
                raise SimDisconnected("no data from sim")
            if self._last_state is None:
                raise SimDisconnected("no data from sim yet")
            st = self._last_state
            st.paused = True
            return st
        seq, values = got
        if fresh:
            self._seq = seq
            self._last_sample_wall = now
        elif now - self._last_sample_wall > self.disconnect_timeout:
            self.connected = False
            raise SimDisconnected("sim data stream stalled")
        st = self._build_state(values, fresh, now)
        self._last_state = st
        return st

    def _v(self, values, key, default=0.0) -> float:
        i = _KEYS.index(key) if key not in _IDX else _IDX[key]
        if i >= len(values) or not (i < len(self._valid) and self._valid[i]):
            return default
        v = values[i]
        if v is None or v != v:
            return default
        return float(v)

    def _build_state(self, values, fresh: bool, wall: float) -> State:
        g = lambda k, d=0.0: self._v(values, k, d)  # noqa: E731
        prof = self.profile
        pitch = g("pitch") * self._x("pitch_sign", -1)
        bank = g("bank") * self._x("bank_sign", -1)
        hdg_true = wrap360(g("hdg_true"))
        magvar = g("magvar")
        t = g("abs_time")

        # pause detection: sim time frozen while samples keep arriving (or no samples at all)
        paused = not fresh
        if fresh and self._abs_prev is not None and t == self._abs_prev:
            if self._frozen_since is None:
                self._frozen_since = wall
            if wall - self._frozen_since > 0.3:
                paused = True
        elif fresh:
            self._frozen_since = None
        self._abs_prev = t if fresh else self._abs_prev

        # angular rates from attitude derivative on sim time (sign-safe, no body-axis ambiguity)
        p_rate, q_rate, r_rate = self._rates
        if fresh and not paused:
            prev = self._rate_prev
            if prev is not None and 0.0 < t - prev[0] < 1.0:
                dt = t - prev[0]
                a = 0.6
                p_rate += a * ((bank - prev[2]) / dt - p_rate)
                q_rate += a * ((pitch - prev[1]) / dt - q_rate)
                r_rate += a * (wrap180(hdg_true - prev[3]) / dt - r_rate)
            elif prev is None or t - prev[0] >= 1.0:
                p_rate = q_rate = r_rate = 0.0
            self._rates = (p_rate, q_rate, r_rate)
            self._rate_prev = (t, pitch, bank, hdg_true)

        gear_down = bool(g("gear")) if prof.retractable_gear else True
        crashed = g("crash_flag") > 0 or g("crash_seq") > 0
        on_runway = bool(g("on_runway"))
        loc_valid = bool(g("loc_valid"))
        cdi = g("cdi")
        fs = self._x("loc_fullscale_deg", 2.5)
        raw = {k: values[i] for i, k in enumerate(_KEYS) if i < len(values)
               and i < len(self._valid) and self._valid[i]}
        raw["parking_brake"] = bool(g("parking"))

        return State(
            t=t,
            lat=g("lat"), lon=g("lon"),
            alt_msl_ft=g("alt_msl"), alt_agl_ft=g("alt_agl"), alt_ind_ft=g("alt_ind"),
            ias_kt=g("ias"), gs_kt=g("gs"), vs_fpm=g("vs"),
            pitch_deg=pitch, bank_deg=bank,
            heading_true=hdg_true, heading_mag=wrap360(g("hdg_mag")),
            track_true=wrap360(g("track")),
            p_rate=p_rate, q_rate=q_rate, r_rate=r_rate,
            on_ground=bool(g("on_ground")),
            gear_down=gear_down,
            flaps=_clamp(g("flaps"), 0.0, 1.0),
            throttle=_clamp(g("throttle"), 0.0, 1.0),
            engine_running=bool(g("combustion")) or g("rpm") > 300,
            rpm=g("rpm"),
            fuel_gal=g("fuel"),
            crashed=crashed,
            paused=paused,
            sim_rate=g("sim_rate", 1.0) or 1.0,
            ap_master=bool(g("ap_master")), ap_hdg=bool(g("ap_hdg")), ap_alt=bool(g("ap_alt")),
            ap_vs=bool(g("ap_vs")), ap_nav=bool(g("ap_nav")), ap_apr=bool(g("ap_apr")),
            ap_alt_target_ft=g("ap_alt_tgt"),
            ap_vs_target_fpm=g("ap_vs_tgt"),
            ap_hdg_target=wrap360(g("ap_hdg_tgt") + magvar),   # bug is magnetic -> true
            gps_wp_bearing=wrap360(g("wp_bearing")),
            gps_wp_dist_m=g("wp_dist"),
            gps_xtk_m=g("xtk") * self._x("xtk_sign", 1),
            nav_loc_valid=loc_valid,
            nav_loc_err_deg=(-cdi / 127.0 * fs) if loc_valid else 0.0,   # CDI + = needle right = we are LEFT
            nav_gs_valid=bool(g("gs_valid")),
            nav_gs_err_deg=g("gs_err") * self._x("gs_err_sign", 1),
            nav_dme_m=g("dme"),
            surface_is_runway=on_runway,
            com1_mhz=g("com1"),
            transponder=int(round(g("xpdr"))),
            raw=raw,
        )

    # ------------------------------------------------------------------ writing
    def apply(self, c: Controls) -> int:
        """Send only changed control values. Returns number of events transmitted."""
        p = self.profile
        now = self._clock()
        sent = 0

        def axis(ch: str, ev: str, val: int, resend: bool = True) -> None:
            nonlocal sent
            last = self._sent.get(ch)
            stale = resend and self.resend_interval > 0 and last is not None \
                and now - last[1] >= self.resend_interval
            if last is None or last[0] != val or stale:
                if self._send(ev, val):
                    self._sent[ch] = (val, now)
                    sent += 1

        if c.elevator is not None:   # our +1 = back = nose up; sim axis negative = nose up
            axis("elevator", "AXIS_ELEVATOR_SET", _ax(-_clamp(c.elevator, -1, 1) * p.elevator_sign))
        if c.aileron is not None:
            axis("aileron", "AXIS_AILERONS_SET", _ax(-_clamp(c.aileron, -1, 1) * p.aileron_sign))   # mirrored like the rudder: positive = LEFT
        # measured in MSFS 2024 (2026-12-22): positive rudder/steering values turn LEFT, ours mean right
        if c.rudder is not None:
            axis("rudder", "AXIS_RUDDER_SET", _ax(-_clamp(c.rudder, -1, 1) * p.rudder_sign))
        if c.steering is not None:
            axis("steering", "STEERING_SET", _ax(-_clamp(c.steering, -1, 1) * p.steering_sign))
        if c.throttle is not None:
            axis("throttle", "THROTTLE_SET", int(round(_clamp(c.throttle, 0, 1) * AXIS)))
        if c.brake_left is not None:   # AXIS_*_BRAKE_SET: -16383 = released, +16383 = full
            axis("brake_l", "AXIS_LEFT_BRAKE_SET", _ax(_clamp(c.brake_left, 0, 1) * 2 - 1))
        if c.brake_right is not None:
            axis("brake_r", "AXIS_RIGHT_BRAKE_SET", _ax(_clamp(c.brake_right, 0, 1) * 2 - 1))
        if c.mixture is not None:
            axis("mixture", "MIXTURE_SET", int(round(_clamp(c.mixture, 0, 1) * AXIS)))
        if c.prop is not None:
            axis("prop", "PROP_PITCH_SET", int(round(_clamp(c.prop, 0, 1) * AXIS)))
        if c.trim is not None:         # UNVERIFIED sign: + = nose up assumed, flip via extra.trim_sign
            axis("trim", "AXIS_ELEV_TRIM_SET",
                 _ax(_clamp(c.trim, -1, 1) * self._x("trim_sign", 1)), resend=False)
        if c.flaps is not None:
            axis("flaps", "FLAPS_SET", int(round(_clamp(c.flaps, 0, 1) * AXIS)), resend=False)
        if c.gear is not None and p.retractable_gear:
            axis("gear", "GEAR_SET", 1 if c.gear else 0, resend=False)
        if c.parking_brake is not None:
            cur = self._last_state.raw.get("parking_brake") if self._last_state else None
            if (cur is None or bool(cur) != bool(c.parking_brake)) \
                    and now - self._parking_toggled_at > 1.0:
                if self._send("PARKING_BRAKES", 0):
                    self._parking_toggled_at = now
                    sent += 1
        return sent

    def _send(self, name: str, value: int) -> bool:
        try:
            return bool(self.backend.send_event(name, int(value) & 0xFFFFFFFF))
        except Exception as e:  # noqa: BLE001
            log.warning("event %s failed: %s", name, e)
            return False

    def event(self, name: str, value: Optional[int] = None) -> bool:
        return self._send(name, 0 if value is None else int(value))

    def set_var(self, name: str, value: float, unit: str = "number") -> bool:
        try:
            return bool(self.backend.set_var(name, unit, float(value)))
        except Exception as e:  # noqa: BLE001
            log.warning("set_var %s failed: %s", name, e)
            return False

    def input_event(self, name: str, value: float = 1) -> bool:
        """MSFS 2024 input event (cockpit switches). Best effort; False if unsupported."""
        try:
            return bool(self.backend.set_input_event(name, float(value)))
        except Exception as e:  # noqa: BLE001
            log.debug("input_event %s failed: %s", name, e)
            return False

    def list_input_events(self) -> list:
        try:
            return list(self.backend.list_input_events())
        except Exception as e:  # noqa: BLE001
            log.debug("list_input_events failed: %s", e)
            return []

    def set_ap_targets(self, heading: Optional[float] = None, altitude_ft: Optional[float] = None,
                       vs_fpm: Optional[float] = None, speed_kt: Optional[float] = None) -> None:
        """heading is TRUE degrees (converted to the magnetic heading bug)."""
        i = self.ap_index
        mv = self._last_state.raw.get("magvar", 0.0) if self._last_state else 0.0
        if heading is not None:
            mag = int(round(wrap360(heading - mv))) % 360
            self.event("HEADING_BUG_SET", mag)
            if self.ap_write_vars:
                self.set_var(f"AUTOPILOT HEADING LOCK DIR:{i}", mag, "degrees")
        if altitude_ft is not None:
            a = int(round(altitude_ft))
            self.event("AP_ALT_VAR_SET_ENGLISH", a)
            if self.ap_write_vars:
                self.set_var(f"AUTOPILOT ALTITUDE LOCK VAR:{i}", a, "feet")
        if vs_fpm is not None:
            v = int(round(vs_fpm))
            self.event("AP_VS_VAR_SET_ENGLISH", v)       # negative wrapped to DWORD by _send
            if self.ap_write_vars:
                self.set_var(f"AUTOPILOT VERTICAL HOLD VAR:{i}", v, "feet per minute")
        if speed_kt is not None:
            s = int(round(speed_kt))
            self.event("AP_SPD_VAR_SET", s)
            if self.ap_write_vars:
                self.set_var("AUTOPILOT AIRSPEED HOLD VAR", s, "knots")

    def set_sim_rate(self, rate: float) -> None:
        """Step SIM_RATE_INCR/DECR until SIMULATION RATE matches (verified by read-back)."""
        target = min(SIM_RATES, key=lambda r: abs(r - rate))
        for _ in range(12):
            cur = self._read_sim_rate()
            if cur is None or abs(cur - target) < 1e-6:
                return
            ci = min(range(len(SIM_RATES)), key=lambda k: abs(SIM_RATES[k] - cur))
            ti = SIM_RATES.index(target)
            if ci == ti:
                return
            self.event("SIM_RATE_INCR" if ti > ci else "SIM_RATE_DECR")
            self._sleep(0.3)

    def _read_sim_rate(self) -> Optional[float]:
        try:
            st = self.read()
        except SimDisconnected:
            return None
        return st.sim_rate

    def tick(self, dt: float) -> None:
        """Sleep so that consecutive tick() calls are dt wall-seconds apart (fixed cadence)."""
        now = self._clock()
        if self._next_tick is None or now - self._next_tick > 5 * dt:
            self._next_tick = now
        self._next_tick += dt
        wait = self._next_tick - now
        if wait > 0:
            self._sleep(wait)

    # ------------------------------------------------------------------ misc
    def detect_aircraft_title(self) -> str:
        """TITLE (aircraft.cfg title), falling back to ATC MODEL. '' if unreadable."""
        for name in ("TITLE", "ATC MODEL"):
            try:
                s = self.backend.read_string(name)
            except Exception:  # noqa: BLE001
                s = ""
            if s:
                return s
        return ""

    def read_var(self, name: str, unit: str = "number") -> Optional[float]:
        """One-shot read of any SimVar (static aircraft data etc.). None if unavailable/0-less."""
        try:
            v = self.backend.read_var(name, unit)
        except Exception:  # noqa: BLE001
            return None
        return None if v is None or v != v else float(v)

    def capabilities(self) -> dict:
        """What the loaded aircraft supports, so the pilot can pick built-in AP vs hand-flying.

        Probed live (cached until the aircraft changes); falls back to the profile when a var is
        unreadable. Keys: ap_available, gps_nav, apr, autothrottle, multi_engine, engines,
        retractable_gear, fms_like (has FMC/FMS-style VNAV/LNAV: heuristic), title.
        """
        title = self.detect_aircraft_title()
        if self._caps is not None and self._caps.get("title") == title:
            return dict(self._caps)
        p = self.profile
        def flag(name, default):
            v = self.read_var(name, "bool")
            return default if v is None else bool(v)
        n_eng = self.read_var("NUMBER OF ENGINES", "number")
        n_eng = int(n_eng) if n_eng else p.engines
        ap = flag("AUTOPILOT AVAILABLE", True)
        caps = {
            "title": title,
            "ap_available": ap,
            "gps_nav": ap and p.has_gps_ap,
            "apr": ap and p.has_gps_ap,
            "autothrottle": flag("AUTOPILOT THROTTLE ARM", p.has_autothrottle) or p.has_autothrottle,
            "engines": n_eng,
            "multi_engine": n_eng > 1,
            "retractable_gear": flag("IS GEAR RETRACTABLE", p.retractable_gear),
            "fms_like": bool(p.extra.get("fms_like", False)),
        }
        self._caps = caps
        return dict(caps)

    def derive_profile(self, directory=None, save: bool = True) -> Aircraft:
        """Hand-written profile if one matches, else auto-derive from live SimVars and cache."""
        from .. import profile as _p
        ac = _p.derive_profile(self, directory, cache_result=save)
        self.set_profile(ac)
        self._caps = None
        return ac

    def detect_profile(self, directory=None) -> Aircraft:
        from .. import profile as _p
        ac = _p.load_for_title(self.detect_aircraft_title(), directory)
        self.set_profile(ac)
        return ac


_IDX = {k: i for i, k in enumerate(_KEYS)}


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def _ax(v: float) -> int:
    """-1..1 -> -16383..16383"""
    return int(round(_clamp(v, -1.0, 1.0) * AXIS))


# ====================================================================== real backend
class PackageBackend:
    """Transport on top of the PyPI 'SimConnect' package (ctypes DLL + dispatch thread).

    UNVERIFIED live: periodic SIMOBJECT_DATA parsing, the input-event calls (MSFS 2024 only).
    """

    def __init__(self, app_name: str = "mfs-pilot", open_timeout: float = 8.0, dll_candidates=None):
        self.app_name = app_name
        self.open_timeout = open_timeout
        self.dll_candidates = dll_candidates      # None -> simconnect_dll_candidates()
        self.dll_path = None
        self.sm = None
        self._lock = None
        self._sample = None          # (seq, values)
        self._seq = 0
        self._probe: dict = {}
        self._events: dict = {}
        self._defs: dict = {}
        self._ar = None
        self._batch_req = None
        self._enum_req = None
        self._enum_names: dict = {}
        self._input_hashes: dict = {}

    # -- lifecycle
    def open(self, timeout: Optional[float] = None) -> None:
        """Open SimConnect. Tries each DLL candidate; every failure has a ``code`` (SimConnectError)."""
        wait = self.open_timeout if timeout is None else timeout
        last: Optional[Exception] = None
        for dll in (self.dll_candidates if self.dll_candidates is not None else simconnect_dll_candidates()):
            try:
                self._open_with(dll, wait)
                self.dll_path = dll
                return
            except SimConnectError as e:
                last = e
                if e.code == "refused":      # DLL is fine, MSFS refused: other DLLs will not help
                    raise
        raise last or SimConnectError("dll", "no SimConnect.dll candidate worked")

    def _open_with(self, dll_path: Optional[str], wait: float) -> None:
        import ctypes
        import threading
        from ctypes import byref
        from ctypes.wintypes import LPCSTR
        from SimConnect import SimConnect as _Base
        outer = self
        self._lock = threading.Condition()
        self._ctypes = ctypes   # the dispatch thread starts inside connect(): it needs this BEFORE the OPEN reply

        class _Client(_Base):
            def my_dispatch_proc(self, pData, cbData, pContext):  # noqa: N802
                try:
                    if not outer._dispatch(self, pData, cbData):
                        super().my_dispatch_proc(pData, cbData, pContext)
                except Exception:  # noqa: BLE001 - never raise into the DLL callback
                    log.exception("dispatch error")

            def connect(self):
                """Same as the package, but the wait for the OPEN reply is bounded (the original
                spins forever when MSFS never answers)."""
                err = self.dll.Open(byref(self.hSimConnect), LPCSTR(b"mfs-pilot"), None, 0, 0, 0)
                if not self.IsHR(err, 0):
                    raise SimConnectError("refused", f"SimConnect_Open failed: HRESULT {int(err) & 0xFFFFFFFF:#x}")
                for ev, nm in ((self.dll.EventID.EVENT_SIM_START, b"SimStart"),
                               (self.dll.EventID.EVENT_SIM_STOP, b"SimStop"),
                               (self.dll.EventID.EVENT_SIM_PAUSED, b"Paused"),
                               (self.dll.EventID.EVENT_SIM_UNPAUSED, b"Unpaused")):
                    self.dll.SubscribeToSystemEvent(self.hSimConnect, ev, nm)
                self.timerThread = threading.Thread(target=self._run)
                self.timerThread.daemon = True
                self.timerThread.start()
                end = time.monotonic() + wait
                while not self.ok and time.monotonic() < end:
                    time.sleep(0.02)
                if not self.ok:
                    self.quit = 1
                    self.timerThread.join(1.0)
                    try:
                        self.dll.Close(self.hSimConnect)
                    except Exception:  # noqa: BLE001
                        pass
                    raise SimConnectError(
                        "no_open_reply", f"MSFS did not answer SimConnect_Open within {wait:.0f} s "
                        "(main menu/loading, other privilege level or DLL mismatch)")

        try:
            sm = _Client(auto_connect=False, library_path=dll_path) if dll_path else _Client(auto_connect=False)
        except OSError as e:     # e.g. WinError 193 = wrong bitness, 126 = missing dependency
            raise SimConnectError("dll", f"cannot load SimConnect.dll {dll_path or '(bundled)'}: {e}") from e
        except Exception as e:  # noqa: BLE001
            raise SimConnectError("dll", f"SimConnect package problem: {e}") from e
        try:
            sm.connect()
        except SimConnectError:
            raise
        except OSError as e:
            raise SimConnectError("refused", f"SimConnect refused: {e}") from e
        self.sm = sm
        self._events.clear()
        self._defs.clear()
        self._ar = None
        self._ctypes = ctypes

    def close(self) -> None:
        sm, self.sm = self.sm, None
        if sm is not None:
            try:
                sm.exit()
            except Exception:  # noqa: BLE001
                pass

    def alive(self) -> bool:
        sm = self.sm
        return sm is not None and not sm.quit and sm.timerThread.is_alive()

    # -- dispatch (runs on the package's thread)
    def _dispatch(self, sm, pData, cbData) -> bool:
        from SimConnect.Enum import SIMCONNECT_RECV_SIMOBJECT_DATA
        ct = self._ctypes
        dwID = pData.contents.dwID
        if dwID == 8:    # SIMCONNECT_RECV_ID_SIMOBJECT_DATA (periodic / ONCE requests)
            obj = ct.cast(pData, ct.POINTER(SIMCONNECT_RECV_SIMOBJECT_DATA)).contents
            n = int(obj.dwDefineCount)
            buf = ct.string_at(ct.addressof(obj.dwData), n * 8)
            vals = list(ct.cast(buf, ct.POINTER(ct.c_double * n)).contents) if n else []
            rid = int(obj.dwRequestID)
            with self._lock:
                if rid == self._batch_req:
                    self._seq += 1
                    self._sample = (self._seq, vals)
                else:
                    self._probe[rid] = vals
                self._lock.notify_all()
            return True
        if dwID not in (1, 2, 3, 4, 9, 12, 15):
            # possibly MSFS-2024 ENUMERATE_INPUT_EVENTS: identify by request id at offset 12
            if self._enum_req is not None and cbData >= 28:
                raw = ct.string_at(pData, cbData)
                if int.from_bytes(raw[12:16], "little") == self._enum_req:
                    self._parse_enum_input_events(raw)
                    return True
        return False

    def _parse_enum_input_events(self, raw: bytes) -> None:
        # header(12) + requestId, arraySize, entryNumber, outOf (16) + descriptors (name[64], hash u64, type u32)
        size = int.from_bytes(raw[16:20], "little")
        off, dsz = 28, 76
        for k in range(size):
            d = raw[off + k * dsz: off + (k + 1) * dsz]
            if len(d) < dsz:
                break
            name = d[:64].split(b"\0", 1)[0].decode("ascii", "replace")
            h = int.from_bytes(d[64:72], "little")
            if name:
                self._input_hashes[name] = h

    # -- definitions
    def _add_def(self, vars_):
        sm = self.sm
        ct = self._ctypes
        from SimConnect.Enum import SIMCONNECT_DATATYPE
        from SimConnect.Constants import SIMCONNECT_UNUSED
        did = sm.new_def_id()
        for name, unit in vars_:
            err = sm.dll.AddToDataDefinition(sm.hSimConnect, did.value, name.encode(), unit.encode(),
                                             SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_FLOAT64, 0, SIMCONNECT_UNUSED)
            if not sm.IsHR(err, 0):
                raise OSError(f"AddToDataDefinition failed for {name}")
        return did

    def define(self, vars_):
        """Probe every var once (unknown names produce no data), then start the periodic batch."""
        from SimConnect.Enum import SIMCONNECT_PERIOD
        sm = self.sm
        probes = []
        for name, unit in vars_:
            try:
                did = self._add_def([(name, unit)])
                rid = sm.new_request_id()
                with self._lock:
                    self._probe.pop(rid.value, None)
                sm.dll.RequestDataOnSimObject(sm.hSimConnect, rid.value, did.value, 0,
                                              SIMCONNECT_PERIOD.SIMCONNECT_PERIOD_ONCE, 0, 0, 0, 0)
                probes.append(rid.value)
            except Exception:  # noqa: BLE001
                probes.append(None)
        deadline = time.monotonic() + 2.0
        with self._lock:
            while time.monotonic() < deadline and any(r is not None and r not in self._probe for r in probes):
                self._lock.wait(0.05)
            valid = [r is not None and r in self._probe for r in probes]
        good = [v for v, ok in zip(vars_, valid) if ok]
        if not good:
            raise SimConnectError("not_in_flight", "no SimVar answered (MSFS is in the menu / no aircraft loaded)")
        # batch definition holds only the valid vars; map back to full-length value lists
        did = self._add_def(good)
        rid = sm.new_request_id()
        self._batch_req = rid.value
        self._batch_valid = valid
        sm.dll.RequestDataOnSimObject(sm.hSimConnect, rid.value, did.value, 0,
                                      SIMCONNECT_PERIOD.SIMCONNECT_PERIOD_VISUAL_FRAME, 0, 0, 0, 0)
        return valid

    def latest(self, after_seq, timeout):
        end = time.monotonic() + timeout
        with self._lock:
            while True:
                s = self._sample
                if s is not None and s[0] > after_seq:
                    break
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self._lock.wait(left)
        seq, vals = s
        full, it = [], iter(vals)
        for ok in self._batch_valid:
            full.append(next(it, None) if ok else None)
        return seq, full

    # -- writes
    def send_event(self, name, value):
        sm = self.sm
        ev = self._events.get(name)
        if ev is None:
            ev = sm.map_to_sim_event(name.encode())
            if ev is None:
                return False
            self._events[name] = ev
        return sm.send_event(ev, _dword(value))

    def set_var(self, name, unit, value):
        sm, ct = self.sm, self._ctypes
        key = (name, unit)
        did = self._defs.get(key)
        if did is None:
            did = self._add_def([(name, unit)])
            self._defs[key] = did
        data = (ct.c_double * 1)(value)
        from SimConnect.Enum import SIMCONNECT_SIMOBJECT_TYPE  # noqa: F401
        err = sm.dll.SetDataOnSimObject(sm.hSimConnect, did.value, 0, 0, 0, 8, ct.cast(data, ct.c_void_p))
        return sm.IsHR(err, 0)

    def read_var(self, name, unit):
        """One-shot numeric read of a (static) SimVar; None if unavailable."""
        from SimConnect.Enum import SIMCONNECT_PERIOD
        sm = self.sm
        try:
            did = self._add_def([(name, unit)])
        except OSError:
            return None
        rid = sm.new_request_id()
        sm.dll.RequestDataOnSimObject(sm.hSimConnect, rid.value, did.value, 0,
                                      SIMCONNECT_PERIOD.SIMCONNECT_PERIOD_ONCE, 0, 0, 0, 0)
        end = time.monotonic() + 0.5
        with self._lock:
            while rid.value not in self._probe and time.monotonic() < end:
                self._lock.wait(0.05)
            vals = self._probe.pop(rid.value, None)
        return vals[0] if vals else None

    def read_string(self, name):
        from SimConnect import AircraftRequests
        if self._ar is None:
            self._ar = AircraftRequests(self.sm, _time=0)
        v = self._ar.get(name.replace(" ", "_"))
        if isinstance(v, bytes):
            v = v.decode("utf-8", "replace")
        return (v or "").strip("\0 ")

    # -- MSFS 2024 input events (best effort, UNVERIFIED)
    def list_input_events(self):
        sm, ct = self.sm, self._ctypes
        fn = sm.dll.SimConnect.SimConnect_EnumerateInputEvents
        fn.restype = ct.c_long
        fn.argtypes = [ct.c_void_p, ct.c_uint32]
        rid = sm.new_request_id()
        self._enum_req = rid.value
        self._input_hashes.clear()
        fn(sm.hSimConnect, rid.value)
        time.sleep(1.0)
        return sorted(self._input_hashes)

    def set_input_event(self, name, value):
        sm, ct = self.sm, self._ctypes
        if name not in self._input_hashes:
            self.list_input_events()
        h = self._input_hashes.get(name)
        if h is None:
            return False
        fn = sm.dll.SimConnect.SimConnect_SetInputEvent
        fn.restype = ct.c_long
        fn.argtypes = [ct.c_void_p, ct.c_uint64, ct.c_uint32, ct.c_void_p]
        data = ct.c_double(value)
        return fn(sm.hSimConnect, h, 8, ct.byref(data)) == 0


def _dword(v: int):
    from ctypes.wintypes import DWORD
    return DWORD(v)
