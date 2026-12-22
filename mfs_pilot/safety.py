"""Always-on independent watchdog. Runs every tick next to whichever controller is active.

Deliberately simple: a handful of envelope checks derived from the aircraft profile only (no
per-aircraft certification). It never plans; it only
  * vetoes obviously dangerous commands (minimal overrides merged on top of the controller output)
  * reports alerts (strings) for the logbook
  * can demand a go-around (``go_around=True``) which the pilot honours in APPROACH/LANDING.
Thresholds live in ``SafetyConfig`` and are derived from ``Aircraft`` fields; override through
``aircraft.extra['safety']`` (dict of SafetyConfig field names).
"""
from __future__ import annotations

from dataclasses import dataclass, field, fields
from typing import Optional

from .geo import wrap180
from .types import Aircraft, Controls, Phase, State

AIRBORNE_PHASES = (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT, Phase.APPROACH, Phase.LANDING)


@dataclass
class SafetyConfig:
    vne_kt: float = 0.0                 # 0 -> derive from profile
    flap_overspeed_margin: float = 1.15  # x v_flap_extend
    stall_margin: float = 1.06          # x stall speed (flap-adjusted)
    stall_min_agl_ft: float = 40.0      # below this the flare/takeoff is the controller's business
    stall_hold_s: float = 0.6
    max_bank_margin_deg: float = 20.0   # hand-flying: allowed over profile max_bank
    hard_bank_deg: float = 60.0         # any mode
    max_pitch_deg: float = 28.0
    min_pitch_deg: float = -22.0
    terrain_agl_ft: float = 400.0
    terrain_vs_fpm: float = -1800.0
    gear_down_agl_ft: float = 350.0     # retractable gear must be down below this when landing


@dataclass
class SafetyResult:
    controls: Controls = field(default_factory=Controls)   # merge on top of the controller output
    alerts: list = field(default_factory=list)
    go_around: bool = False
    override: bool = False

    def __bool__(self) -> bool:
        return self.override or bool(self.alerts) or self.go_around


class SafetyMonitor:
    def __init__(self, aircraft: Aircraft, config: Optional[SafetyConfig] = None):
        self.ac = aircraft
        cfg = config or SafetyConfig()
        for k, v in (aircraft.extra.get("safety") or {}).items():
            if hasattr(cfg, k):
                setattr(cfg, k, v)
        self.cfg = cfg
        self.vne = cfg.vne_kt or float(aircraft.extra.get("vne_kt", 0.0)) or max(
            1.2 * aircraft.v_cruise, aircraft.v_flap_extend + 40.0)
        self._stall_since: Optional[float] = None
        self._recovering = False
        self._last_alert: dict = {}
        self.history: list = []

    def reset(self) -> None:
        self._stall_since = None
        self._recovering = False

    # ------------------------------------------------------------------
    def stall_speed(self, st: State) -> float:
        return self.ac.v_stall_clean * (1.0 - 0.15 * min(1.0, max(0.0, st.flaps)))

    def check(self, st: State, phase: Phase, cmd: Optional[Controls] = None,
              hand_flying: bool = True) -> SafetyResult:
        """Evaluate one tick. ``cmd`` is the controller output of this tick (may be None)."""
        r = SafetyResult()
        c = r.controls
        cfg = self.cfg
        airborne = (not st.on_ground) and st.alt_agl_ft > 5.0

        def alert(key: str, text: str) -> None:
            if st.t - self._last_alert.get(key, -1e18) > 5.0:
                self._last_alert[key] = st.t
                r.alerts.append(text)
                self.history.append((st.t, key, text))

        if not airborne or phase in (Phase.PREFLIGHT, Phase.ENGINE_START, Phase.TAXI_OUT,
                                     Phase.TAXI_IN, Phase.SHUTDOWN, Phase.DONE):
            self._stall_since = None
            self._recovering = False
            if st.on_ground and phase in (Phase.TAXI_OUT, Phase.TAXI_IN) and st.gs_kt > 40.0:
                alert("taxi_speed", f"taxi speed {st.gs_kt:.0f} kt")
                c.throttle = 0.0
                c.brake_left = c.brake_right = 0.5
                r.override = True
            return r

        # -- overspeed
        if st.ias_kt > self.vne:
            alert("vne", f"overspeed {st.ias_kt:.0f} kt (limit {self.vne:.0f})")
            c.throttle = 0.0
            c.elevator = 0.15 if hand_flying else None
            r.override = True
        elif st.flaps > 0.1 and st.ias_kt > self.ac.v_flap_extend * cfg.flap_overspeed_margin:
            alert("flap_over", f"flap overspeed {st.ias_kt:.0f} kt")
            c.throttle = min(0.2, cmd.throttle) if cmd and cmd.throttle is not None else 0.2
            r.override = True

        # -- stall (hysteresis + only above the flare height)
        vs_ = self.stall_speed(st)
        if st.alt_agl_ft > cfg.stall_min_agl_ft and st.ias_kt < vs_ * cfg.stall_margin:
            if self._stall_since is None:
                self._stall_since = st.t
            if st.t - self._stall_since >= cfg.stall_hold_s:
                self._recovering = True
        else:
            self._stall_since = None
            if self._recovering and st.ias_kt > vs_ * (cfg.stall_margin + 0.12):
                self._recovering = False
        if self._recovering:
            alert("stall", f"stall margin lost ({st.ias_kt:.0f} kt < {vs_ * cfg.stall_margin:.0f})")
            c.elevator = -0.35 if st.pitch_deg > -5.0 else 0.0
            c.throttle = 1.0
            c.aileron = max(-0.5, min(0.5, -0.06 * st.bank_deg))
            c.rudder = 0.0
            r.override = True
            if phase in (Phase.APPROACH, Phase.LANDING) and st.alt_agl_ft > 100.0:
                r.go_around = True

        # -- attitude limits
        lim = self.ac.max_bank_deg + (cfg.max_bank_margin_deg if hand_flying else 0.5 * cfg.max_bank_margin_deg)
        lim = min(lim, cfg.hard_bank_deg)
        if abs(st.bank_deg) > max(lim, 1.0) and st.alt_agl_ft > 30.0:
            alert("bank", f"bank {st.bank_deg:.0f} deg exceeds {lim:.0f}")
            c.aileron = max(-0.8, min(0.8, -0.04 * st.bank_deg - 0.02 * st.p_rate))
            r.override = True
        if st.alt_agl_ft > 50.0:
            if st.pitch_deg > cfg.max_pitch_deg:
                alert("pitch_hi", f"pitch {st.pitch_deg:.0f} deg")
                c.elevator = -0.3
                c.throttle = 1.0
                r.override = True
            elif st.pitch_deg < cfg.min_pitch_deg:
                alert("pitch_lo", f"pitch {st.pitch_deg:.0f} deg")
                c.elevator = 0.35
                c.throttle = 0.3 if st.ias_kt > 0.9 * self.vne else None
                r.override = True

        # -- terrain proximity while descending
        if st.alt_agl_ft < cfg.terrain_agl_ft and st.vs_fpm < cfg.terrain_vs_fpm:
            if phase in (Phase.APPROACH, Phase.LANDING):
                alert("sink_low", f"sink {st.vs_fpm:.0f} fpm at {st.alt_agl_ft:.0f} ft AGL")
                r.go_around = True
            elif phase in (Phase.CLIMB, Phase.CRUISE, Phase.DESCENT):
                alert("terrain", f"terrain: {st.alt_agl_ft:.0f} ft AGL sinking {st.vs_fpm:.0f}")
                c.elevator = 0.3
                c.throttle = 1.0
                c.aileron = max(-0.5, min(0.5, -0.05 * st.bank_deg))
                r.override = True

        # -- configuration
        if (self.ac.retractable_gear and not st.gear_down and phase in (Phase.APPROACH, Phase.LANDING)
                and st.alt_agl_ft < cfg.gear_down_agl_ft):
            alert("gear", "gear up below %.0f ft on approach" % cfg.gear_down_agl_ft)
            c.gear = True
            r.override = True
        if self.ac.retractable_gear and st.gear_down and phase in (Phase.CLIMB, Phase.CRUISE) \
                and st.ias_kt > self.ac.v_flap_extend * 1.6:
            alert("gear_speed", "gear down at high speed")
            c.gear = False
            r.override = True
        return r

    @staticmethod
    def heading_error(st: State, target: float) -> float:
        return wrap180(target - st.heading_true)
