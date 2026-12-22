"""FakeSim: deterministic reduced-order flight model implementing the Sim protocol.

Purpose: close the loop for takeoff, climb, cruise, approach, flare, rollout and taxi so
controllers can be developed and regression tested without MSFS.  Not a replica of any
aircraft; behaviours (not exact numbers) are realistic.

MODEL (point mass in the vertical plane + pitch/roll/yaw attitude, 100 Hz substeps)
  State: u (horizontal speed relative to the air along the heading), vz (vertical speed),
  hgt (wheel height above ground, m; <0 means gear spring compressed), pitch, q, bank, p,
  heading, yaw rate.  Ground speed on the ground = u + along-heading wind.
  Lift   L = qbar*S*CL(alpha, flaps), CL = CL0 + CLA*alpha (+ flap shift), linear up to
         alpha_stall then drops; ground effect adds up to +10% CL near the ground.
  Drag   D = qbar*S*(CD0 + flap/gear drag + K*CL^2).
  Thrust prop: eta*P/max(V,vmin); jet: Tmax*(1-0.25*V/100).  Power lapses with density,
         throttle follows lever with a first order lag.
  Pitch  q' = KA*s^2*(alpha_eq - alpha) - KQ*s*q, s = V/Vref, where
         alpha_eq = a0 + KE*elevator + KT*trim + KFLAP*flaps.  a0 is chosen so elevator 0,
         trim 0, flaps 0 is level flight at the preset's `v_trim_kt`.  Gives a short period
         mode plus a lightly damped phugoid (period ~20-30 s).
  Roll   p' = (p_cmd - p)/0.4 with p_cmd = roll_dps*aileron*auth - 0.15*bank + rudder term;
         turn rate = g*tan(bank)/V (coordinated, no sideslip), mild adverse yaw.
  Ground gear = spring-damper (static compression 0.1 m, zeta~0.5); rolling resistance
         0.02 paved / 0.06 grass, brake mu 0.6 paved / 0.35 grass; static friction holds a
         parked aircraft; nosewheel+rudder steering via bicycle model (effectiveness falls
         with ground speed, replaced by aerodynamic rudder), differential braking yaws.
         Bank is held ~0 on the ground.  Nosewheel limits pitch >= 0, tail strike limit.
  Crash  on first contact: sink > 600 fpm, |bank| > 30 deg, pitch < -6 deg, or gear not
         down (retractable types) -> crashed=True and the sim freezes.
  Wind   constant wind (kt, from deg) + Ornstein-Uhlenbeck turbulence (seeded). Airborne the
         inertial velocity is preserved when wind changes (airspeed fluctuates). On the
         ground lateral wind is ignored (no weathervaning/drift).
  Reported agl_ft is wheel clearance relative to the resting (compressed) gear: 0 at rest on
  the ground, on_ground == True while any gear spring is loaded (agl <= ~0.33 ft).
  C172 constants: mass 1050 kg, S 16.2 m2, CL0 .30, CLa 5.2/rad, CLmax 1.65 (+0.8 flaps),
  CD0 .028 (+.06 flaps), K .065, P 120 kW * eta .62 -> stall ~48 KIAS clean / ~40 flaps,
  climb ~770 fpm @74 kt, ~106 kt at 75% power, Vr ~55, liftoff ~58-60 kt with 0.4 back stick.

LIMITS: no sideslip, no weathervane, no engine torque effects except small P-factor, flat
terrain at ground_elev_ft, autopilot has no envelope protection beyond a crude low-speed
check.  Presets: "c172" (default, precise), "c172_noap" (hand-flying), "turboprop", "jet".
"""
from __future__ import annotations

import math
from dataclasses import replace
from typing import Optional

import numpy as np

from .. import geo
from ..types import Aircraft, Controls, Runway, State

G = 9.80665
RHO0 = 1.225
KT = geo.KT_TO_MS
FPM = 196.8504           # m/s -> ft/min
M_PER_FT = geo.M_PER_FT
REST_COMPRESSION = 0.1   # m
FLAP_RATE = 1.0 / 6.0    # fraction per second
GEAR_RATE = 1.0 / 6.0

_BASE = dict(
    mass=1050.0, S=16.2, CL0=0.30, CLA=5.2, CLMAX0=1.65, DCL_FLAP=0.65, DCLMAX_FLAP=0.8,
    CD0=0.028, DCD_FLAP=0.06, K_IND=0.065, CD_GEAR=0.0,
    thrust="prop", power_w=120e3, eta=0.62, vmin_prop=35.0, thrust_n=0.0, lapse_k=1.132,
    spool_tau=0.8, vref=50.0, v_trim_kt=94.0, roll_dps=55.0, wheelbase=1.65, tail_deg=12.0,
    fuel_gal=40.0, burn_idle=1.5, burn_max=11.0, start_time=4.0, ap_available=True,
    ap_vs_up=600.0, ap_vs_down=-1000.0,
)

_PRESET_PHYS = {
    "c172": {},
    "c172_noap": {"ap_available": False},
    "turboprop": dict(mass=3200.0, S=18.0, CLA=5.5, CLMAX0=1.6, CD0=0.025, K_IND=0.05,
                      CD_GEAR=0.012, power_w=520e3, eta=0.72, vmin_prop=45.0, lapse_k=0.45,
                      spool_tau=1.5, vref=75.0, v_trim_kt=140.0, roll_dps=45.0,
                      wheelbase=2.8, tail_deg=11.0, fuel_gal=250.0, burn_idle=25.0,
                      burn_max=70.0, start_time=12.0, ap_vs_up=1200.0, ap_vs_down=-1500.0),
    "jet": dict(mass=6500.0, S=24.0, CL0=0.20, CLA=5.5, CLMAX0=1.5, DCL_FLAP=0.7,
                DCLMAX_FLAP=0.9, CD0=0.022, K_IND=0.045, CD_GEAR=0.015, thrust="jet",
                thrust_n=15000.0, lapse_k=0.9, spool_tau=2.0, vref=110.0, v_trim_kt=200.0,
                roll_dps=40.0, wheelbase=4.5, tail_deg=10.0, fuel_gal=450.0,
                burn_idle=60.0, burn_max=330.0, start_time=15.0, ap_vs_up=1500.0,
                ap_vs_down=-2000.0),
}

_PRESET_AC = {
    "c172": dict(name="Fake C172", title_match=["Cessna 172", "C172"], engines=1, vr=55.0,
                 v_climb=74.0, v_cruise=110.0, v_app=70.0, v_ref=62.0, v_flap_extend=100.0,
                 v_stall_clean=48.0, retractable_gear=False, has_autothrottle=False,
                 flaps_approach=0.5, flaps_landing=1.0),
    "turboprop": dict(name="Fake Turboprop", title_match=["TBM", "King Air"], engines=1,
                      vr=90.0, v_climb=120.0, v_cruise=240.0, v_app=95.0, v_ref=85.0,
                      v_flap_extend=170.0, v_taxi_kt=12.0, v_stall_clean=82.0,
                      retractable_gear=True, has_autothrottle=True, flaps_takeoff=0.3,
                      flaps_approach=0.5, flaps_landing=1.0, max_bank_deg=25.0),
    "jet": dict(name="Fake Jet", title_match=["Citation", "CJ4"], engines=2, vr=108.0,
                v_climb=190.0, v_cruise=340.0, v_app=125.0, v_ref=115.0,
                v_flap_extend=200.0, v_taxi_kt=15.0, v_stall_clean=104.0,
                retractable_gear=True, has_autothrottle=True, flaps_takeoff=0.3,
                flaps_approach=0.5, flaps_landing=1.0, max_bank_deg=30.0),
}
_PRESET_AC["c172_noap"] = dict(_PRESET_AC["c172"], name="Fake C172 (no AP)",
                               has_gps_ap=False)

PRESETS = {k: {"physics": {**_BASE, **_PRESET_PHYS[k]},
               "aircraft": Aircraft(**_PRESET_AC[k if k in _PRESET_AC else "c172"])}
           for k in _PRESET_PHYS}


def _clip(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


from .weather_vars import FakeWeatherMixin


class FakeSim(FakeWeatherMixin):
    def __init__(self, lat: float = 0.0, lon: float = 0.0, heading_true: float = 0.0, *,
                 aircraft="c172", ap_available: Optional[bool] = None,
                 ground_elev_ft: float = 0.0, seed: int = 0, wind_kt: float = 0.0,
                 wind_from_deg: float = 0.0, turbulence_kt: float = 0.0, noise: float = 0.0,
                 mag_var_deg: float = 0.0, fuel_gal: Optional[float] = None,
                 engine_running: bool = False, parking_brake: Optional[bool] = None,
                 record: bool = False, substep: float = 0.01, runways=None,
                 ils_runway: Optional[Runway] = None, ils_gs_deg: Optional[float] = None):
        if isinstance(aircraft, Aircraft):
            base = aircraft.extra.get("fake_preset", "c172")
            phys = {**PRESETS[base]["physics"], **aircraft.extra.get("fake_physics", {})}
            self.ac = aircraft
        else:
            preset = PRESETS[aircraft]
            phys = dict(preset["physics"])
            self.ac = replace(preset["aircraft"])
        self.preset = aircraft if isinstance(aircraft, str) else self.ac.name
        self.ph = phys
        if ap_available is not None:
            phys["ap_available"] = ap_available
        self.ap_available = bool(phys["ap_available"])
        P = phys
        self.W = P["mass"] * G
        self.k_gear = self.W / REST_COMPRESSION
        self.c_gear = 0.48 * 2.0 * math.sqrt(self.k_gear * P["mass"])
        self.thrust_max_prop = P["power_w"]
        # trim point: level flight at v_trim, clean
        v = P["v_trim_kt"] * KT
        cl = self.W / (0.5 * RHO0 * v * v * P["S"])
        self.a0 = (cl - P["CL0"]) / P["CLA"]
        self.k_flap = -0.85 * P["DCL_FLAP"] / P["CLA"]
        self.KE, self.KT_TRIM, self.KA, self.KQ = 0.30, 0.10, 16.0, 5.6

        self.rng = np.random.default_rng(seed)
        self.nrng = np.random.default_rng(seed + 7919)
        self.noise = noise
        self.substep = substep
        self.turb = turbulence_kt * KT
        self._wx = {"wind_kt": wind_kt, "wind_from": wind_from_deg, "turb_kt": turbulence_kt}
        self.wind_mean = self._wind_vec(wind_kt * KT, wind_from_deg)
        self.gust = np.zeros(3)
        self.mag_var = mag_var_deg
        self.elev_m = ground_elev_ft * M_PER_FT
        self.ground_elev_ft = ground_elev_ft

        self.lat, self.lon = lat, lon
        self.psi = math.radians(heading_true) % (2 * math.pi)
        self.theta = self.q = self.phi = self.p = self.r = 0.0
        self.u = 0.0
        self.vz = 0.0
        self.hgt = -REST_COMPRESSION
        self.t = 0.0
        self.crashed = False
        self.paused = False
        self.sim_rate = 1.0
        self.fuel = P["fuel_gal"] if fuel_gal is None else fuel_gal
        self.engine_running = engine_running
        self.rpm = 700.0 if engine_running else 0.0
        self.pw = 0.0
        self._start_left = 0.0
        self.flaps = 0.0
        self.gear_pos = 1.0
        self.flags: dict = {}
        self.cmd = dict(elevator=0.0, aileron=0.0, rudder=0.0, steering=0.0, throttle=0.0,
                        bl=0.0, br=0.0, flaps=0.0, trim=0.0, mixture=1.0, gear=True,
                        parking=(not engine_running) if parking_brake is None
                        else bool(parking_brake))
        self.events_log: list = []
        self._stall_dir = 1.0
        # autopilot
        self.ap_master = self.ap_hdg = self.ap_alt = self.ap_vs = False
        self.ap_nav = self.ap_apr = self.ap_spd = False
        self.ap_hdg_target = 0.0
        self.ap_alt_target = 0.0
        self.ap_vs_target = 0.0
        self.ap_spd_target = 0.0
        self._hdg_set = self._alt_set = self._vs_set = False
        self._pit_vs = 0.0
        self._ap_ie = 0.0
        self._at_i = 0.0
        # navigation
        self.waypoints: list = []
        self._wp_i = 0
        self._leg_from = (lat, lon)
        self.ils_runway = ils_runway
        self.ils_gs_deg = ils_gs_deg if ils_gs_deg is not None else self.ac.glide_deg
        self.paved: list = []
        for rw in runways or []:
            self.add_runway(rw)
        self.trace: Optional[list] = [] if record else None
        self._grass_mu_roll, self._paved_mu_roll = 0.06, 0.02

    # ------------------------------------------------------------------ factories
    @classmethod
    def at_runway(cls, runway: Runway, *, along_m: float = 0.0, cross_m: float = 0.0,
                  engine_running: bool = False, ils: bool = True, heading_offset: float = 0.0,
                  **kw) -> "FakeSim":
        lat, lon = geo.offset(runway.threshold_lat, runway.threshold_lon, runway.heading_true,
                              along_m)
        if cross_m:
            lat, lon = geo.offset(lat, lon, runway.heading_true + 90.0, cross_m)
        kw.setdefault("ground_elev_ft", runway.elevation_ft)
        sim = cls(lat, lon, runway.heading_true + heading_offset,
                  engine_running=engine_running, **kw)
        sim.add_runway(runway)
        if ils:
            sim.ils_runway = runway
        sim._settle_on_ground()
        return sim

    @classmethod
    def airborne(cls, lat: float, lon: float, alt_ft: float, heading: float, ias: float, *,
                 ground_elev_ft: float = 0.0, flaps: float = 0.0,
                 gear_down: Optional[bool] = None, **kw) -> "FakeSim":
        kw.setdefault("engine_running", True)
        sim = cls(lat, lon, heading, ground_elev_ft=ground_elev_ft, **kw)
        sim.engine_running = True
        sim.rpm = 2200.0
        sim.hgt = (alt_ft - ground_elev_ft) * M_PER_FT - REST_COMPRESSION
        sim.flaps = sim.cmd["flaps"] = flaps
        if gear_down is None:
            gear_down = (not sim.ac.retractable_gear) or (alt_ft - ground_elev_ft) < 300
        sim.cmd["gear"] = gear_down
        sim.gear_pos = 1.0 if gear_down else 0.0
        sim.cmd["parking"] = False
        sim._trim_level(ias)
        return sim

    def _settle_on_ground(self):
        self.hgt = -REST_COMPRESSION
        self.vz = 0.0
        self.u = -self._wind_along()

    def _trim_level(self, ias_kt: float):
        P = self.ph
        alt = self.elev_m + self.hgt + REST_COMPRESSION
        sig = self._sigma(alt)
        V = ias_kt * KT / math.sqrt(sig)
        qbar = 0.5 * RHO0 * sig * 0 + 0.5 * self._rho(alt) * V * V
        cl0 = P["CL0"] + P["DCL_FLAP"] * self.flaps
        cl = self.W / (qbar * P["S"])
        alpha = (cl - cl0) / P["CLA"]
        self.theta = alpha
        self.u = V
        self.vz = 0.0
        self.cmd["trim"] = _clip((alpha - self.a0 - self.k_flap * self.flaps) / self.KT_TRIM,
                                 -1.0, 1.0)
        cd = P["CD0"] + P["DCD_FLAP"] * self.flaps + P["CD_GEAR"] * self.gear_pos \
            + P["K_IND"] * cl * cl
        drag = qbar * P["S"] * cd
        frac = self._thrust_frac_needed(drag, V, sig)
        thr = _clip((frac - 0.04) / 0.96, 0.0, 1.0)
        self.pw = thr
        self.cmd["throttle"] = thr
        self.cmd["elevator"] = 0.0

    def _thrust_frac_needed(self, drag, V, sig):
        P = self.ph
        lapse = self._lapse(sig)
        if P["thrust"] == "prop":
            return drag * max(V, P["vmin_prop"]) / (P["eta"] * P["power_w"] * lapse)
        return drag / (P["thrust_n"] * (1 - 0.25 * V / 100.0) * lapse)

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _wind_vec(speed, from_deg):
        a = math.radians(from_deg)
        return np.array([-speed * math.sin(a), -speed * math.cos(a), 0.0])

    @staticmethod
    def _sigma(alt_m):
        return max(0.05, (1 - 2.25577e-5 * alt_m) ** 4.2559)

    def _rho(self, alt_m):
        return RHO0 * self._sigma(alt_m)

    def _lapse(self, sig):
        return _clip(1.0 - self.ph["lapse_k"] * (1.0 - sig), 0.1, 1.0)

    def _wind(self):
        return self.wind_mean + self.gust

    def _wind_along(self):
        w = self._wind()
        return w[0] * math.sin(self.psi) + w[1] * math.cos(self.psi)

    def add_paved_rect(self, lat: float, lon: float, heading: float, length_m: float,
                       width_m: float) -> None:
        """Rectangle whose origin is the centre of its start edge (taxiways, aprons)."""
        self.paved.append((lat, lon, heading, length_m, width_m))

    def add_runway(self, rw: Runway) -> None:
        self.paved.append((rw.threshold_lat, rw.threshold_lon, rw.heading_true,
                           rw.length_m, rw.width_m))

    def on_paved(self) -> bool:
        for lat0, lon0, hd, ln, wd in self.paved:
            al, cr = geo.along_cross(lat0, lon0, hd, self.lat, self.lon)
            if -5.0 <= al <= ln + 5.0 and abs(cr) <= wd / 2.0:
                return True
        return False

    def set_waypoints(self, wps, start: Optional[tuple] = None) -> None:
        """wps: list of (lat, lon) or objects with .lat/.lon (types.Waypoint)."""
        self.waypoints = [(w.lat, w.lon) if hasattr(w, "lat") else (w[0], w[1]) for w in wps]
        self._wp_i = 0
        self._leg_from = start or (self.lat, self.lon)

    def set_ils(self, runway: Optional[Runway]) -> None:
        self.ils_runway = runway

    def capabilities(self) -> dict:
        ap = self.ap_available
        return {"ap_available": ap, "gps_nav": ap and self.ac.has_gps_ap,
                "apr": ap and self.ac.has_gps_ap, "autothrottle": ap and self.ac.has_autothrottle,
                "retractable_gear": self.ac.retractable_gear, "engines": self.ac.engines}

    # ------------------------------------------------------------------ Sim protocol
    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def set_sim_rate(self, rate: float) -> None:
        self.sim_rate = _clip(float(rate), 0.25, 16.0)

    def apply(self, c: Controls) -> None:
        m = self.cmd
        if c.elevator is not None:
            m["elevator"] = _clip(c.elevator, -1, 1)
        if c.aileron is not None:
            m["aileron"] = _clip(c.aileron, -1, 1)
        if c.rudder is not None:
            m["rudder"] = _clip(c.rudder, -1, 1)
        if c.steering is not None:
            m["steering"] = _clip(c.steering, -1, 1)
        if c.throttle is not None:
            m["throttle"] = _clip(c.throttle, 0, 1)
        if c.brake_left is not None:
            m["bl"] = _clip(c.brake_left, 0, 1)
        if c.brake_right is not None:
            m["br"] = _clip(c.brake_right, 0, 1)
        if c.flaps is not None:
            m["flaps"] = _clip(c.flaps, 0, 1)
        if c.gear is not None and self.ac.retractable_gear:
            m["gear"] = bool(c.gear)
        if c.trim is not None:
            m["trim"] = _clip(c.trim, -1, 1)
        if c.mixture is not None:
            m["mixture"] = _clip(c.mixture, 0, 1)
        if c.parking_brake is not None:
            m["parking"] = bool(c.parking_brake)

    def set_ap_targets(self, heading=None, altitude_ft=None, vs_fpm=None, speed_kt=None):
        if heading is not None:
            self.ap_hdg_target = heading % 360.0
            self._hdg_set = True
        if altitude_ft is not None:
            self.ap_alt_target = altitude_ft
            self._alt_set = True
        if vs_fpm is not None:
            self.ap_vs_target = vs_fpm
            self._vs_set = True
        if speed_kt is not None:
            self.ap_spd_target = speed_kt

    def set_var(self, name: str, value: float, unit: str = "number") -> None:
        n = name.upper()
        if n.startswith("AUTOPILOT ALTITUDE LOCK VAR"):
            self.set_ap_targets(altitude_ft=value)
        elif n.startswith("AUTOPILOT HEADING LOCK DIR"):
            self.set_ap_targets(heading=value)
        elif n.startswith("AUTOPILOT VERTICAL HOLD VAR"):
            self.set_ap_targets(vs_fpm=value)
        elif n.startswith("AUTOPILOT AIRSPEED HOLD VAR"):
            self.set_ap_targets(speed_kt=value)
        elif n.startswith("GENERAL ENG THROTTLE LEVER POSITION"):
            self.cmd["throttle"] = _clip(value / 100.0, 0, 1)
        elif n.startswith("FLAPS HANDLE PERCENT"):
            self.cmd["flaps"] = _clip(value / 100.0, 0, 1)
        else:
            self.flags["VAR:" + n] = value

    def _alt_ft(self) -> float:
        return self.ground_elev_ft + max(0.0, self.hgt + REST_COMPRESSION) / M_PER_FT

    def event(self, name: str, value: Optional[int] = None) -> None:
        n = name.upper()
        self.events_log.append((self.t, n, value))
        if n.startswith("AP_") or n in ("HEADING_BUG_SET",):
            self._ap_event(n, value)
            return
        if n == "ENGINE_AUTO_START":
            self.flags["MASTER_BATTERY"] = True
            if not self.engine_running and self.fuel > 0:
                self._start_left = self.ph["start_time"]
            return
        if n == "ENGINE_AUTO_SHUTDOWN":
            self.engine_running = False
            self._start_left = 0.0
            return
        if n in ("PAUSE_SET", "PAUSE_ON", "PAUSE_OFF", "PAUSE_TOGGLE"):
            self.paused = (bool(value) if n == "PAUSE_SET" else n == "PAUSE_ON" if n != "PAUSE_TOGGLE"
                           else not self.paused)
            return
        v16 = (value or 0) / 16383.0
        simple = {"THROTTLE_FULL": ("throttle", 1.0), "THROTTLE_CUT": ("throttle", 0.0),
                  "FLAPS_UP": ("flaps", 0.0), "FLAPS_DOWN": ("flaps", 1.0),
                  "MIXTURE_RICH": ("mixture", 1.0)}
        if n in simple:
            self.cmd[simple[n][0]] = simple[n][1]
        elif n == "THROTTLE_SET":
            self.cmd["throttle"] = _clip(v16, 0, 1)
        elif n == "FLAPS_SET":
            self.cmd["flaps"] = _clip(v16, 0, 1)
        elif n in ("FLAPS_INCR", "FLAPS_DECR"):
            d = 0.25 if n == "FLAPS_INCR" else -0.25
            self.cmd["flaps"] = _clip(round((self.cmd["flaps"] + d) * 4) / 4, 0, 1)
        elif n == "PARKING_BRAKES":
            self.cmd["parking"] = not self.cmd["parking"]
        elif n in ("GEAR_UP", "GEAR_DOWN", "GEAR_TOGGLE"):
            if self.ac.retractable_gear:
                self.cmd["gear"] = (n == "GEAR_DOWN") if n != "GEAR_TOGGLE" \
                    else not self.cmd["gear"]
        else:
            self._flag_event(n, value)

    def _flag_event(self, n, value):
        if n.startswith("TOGGLE_"):
            b = n[7:]
            self.flags[b] = not self.flags.get(b, False)
        elif n.endswith("_TOGGLE"):
            b = n[:-7]
            self.flags[b] = not self.flags.get(b, False)
        elif n.endswith("_ON"):
            self.flags[n[:-3]] = True
        elif n.endswith("_OFF"):
            self.flags[n[:-4]] = False
        elif n.endswith("_SET"):
            self.flags[n[:-4]] = bool(value)
        else:
            self.flags[n] = True
        # canonical aliases
        for k in ("MASTER_BATTERY", "AVIONICS_MASTER"):
            if k in self.flags:
                self.flags[k] = bool(self.flags[k])

    # ---- autopilot events
    def _ap_event(self, n, value):
        if not self.ap_available:
            return
        vs_now = round(self.vz * FPM / 100.0) * 100.0
        if n in ("AP_MASTER", "AP_ON", "AP_OFF"):
            new = (not self.ap_master) if n == "AP_MASTER" else (n == "AP_ON")
            if new and not self.ap_master:
                self._pit_vs = vs_now
                self._ap_ie = 0.0
            self.ap_master = new
            if not new:
                self.ap_spd = False
            return
        if n.startswith("AP_HDG_HOLD") or n == "HEADING_BUG_SET":
            if n == "HEADING_BUG_SET":
                self.set_ap_targets(heading=float(value or 0))
                return
            on = n.endswith("_ON") or (not n.endswith("_OFF") and not self.ap_hdg)
            if on:
                if not self._hdg_set:
                    self.ap_hdg_target = math.degrees(self.psi)
                self.ap_hdg, self.ap_nav, self.ap_apr = True, False, False
            else:
                self.ap_hdg = False
        elif n.startswith("AP_ALT_HOLD"):
            on = n.endswith("_ON") or (not n.endswith("_OFF") and not self.ap_alt)
            if on:
                if not self._alt_set:
                    self.ap_alt_target = self._alt_ft()
                self.ap_alt, self.ap_vs = True, False
            else:
                self.ap_alt = False
                self._pit_vs = vs_now
        elif n.startswith("AP_VS_ON") or n in ("AP_VS_OFF", "AP_VS_HOLD"):
            on = n.endswith("_ON") or (n == "AP_VS_HOLD" and not self.ap_vs)
            if on:
                if not self._vs_set:
                    self.ap_vs_target = vs_now
                self.ap_vs, self.ap_alt = True, False
            else:
                self.ap_vs = False
                self._pit_vs = vs_now
        elif n.startswith("AP_NAV1_HOLD"):
            if not self.ac.has_gps_ap:
                return
            on = n.endswith("_ON") or (not n.endswith("_OFF") and not self.ap_nav)
            self.ap_nav = on
            if on:
                self.ap_hdg, self.ap_apr = False, False
        elif n.startswith("AP_APR_HOLD"):
            if not self.ac.has_gps_ap:
                return
            on = n.endswith("_ON") or (not n.endswith("_OFF") and not self.ap_apr)
            self.ap_apr = on
            if on:
                self.ap_hdg, self.ap_nav = False, False
        elif n == "AP_ALT_VAR_SET_ENGLISH":
            self.set_ap_targets(altitude_ft=float(value or 0))
        elif n == "AP_VS_VAR_SET_ENGLISH":
            self.set_ap_targets(vs_fpm=float(value or 0))
        elif n in ("AP_PANEL_SPEED_HOLD", "AP_AIRSPEED_ON", "AP_AIRSPEED_OFF"):
            if self.ac.has_autothrottle:
                self.ap_spd = (n != "AP_AIRSPEED_OFF") and (n == "AP_AIRSPEED_ON" or
                                                           not self.ap_spd)
                self._at_i = self.cmd["throttle"]
        elif n == "AP_SPD_VAR_SET":
            self.set_ap_targets(speed_kt=float(value or 0))

    # ------------------------------------------------------------------ tick
    def tick(self, dt: float) -> None:
        if self.paused:
            return
        total = dt * self.sim_rate
        n = max(1, int(math.ceil(total / self.substep - 1e-9)))
        h = total / n
        for _ in range(n):
            self._step(h)
        if self.trace is not None:
            self.trace.append(self._make_state(noisy=False))

    # ------------------------------------------------------------------ nav
    def _ils(self):
        """Return (loc_valid, loc_err, gs_valid, gs_err, dme_m)."""
        rw = self.ils_runway
        if rw is None:
            return False, 0.0, False, 0.0, 0.0
        far = (rw.far_lat, rw.far_lon)
        if far == (0.0, 0.0):
            far = geo.offset(rw.threshold_lat, rw.threshold_lon, rw.heading_true, rw.length_m)
        al, cr = geo.along_cross(far[0], far[1], rw.heading_true, self.lat, self.lon)
        back = -al
        dme = math.hypot(al, cr)
        if back <= 1.0:
            return False, 0.0, False, 0.0, dme
        err = math.degrees(math.atan2(cr, back))
        loc_valid = abs(err) <= 35.0 and dme < 45000.0
        gs_valid = False
        gs_err = 0.0
        if loc_valid:
            al_t, cr_t = geo.along_cross(rw.threshold_lat, rw.threshold_lon, rw.heading_true,
                                         self.lat, self.lon)
            dist = math.hypot(al_t - 300.0, cr_t)
            if al_t < 300.0 and dist > 20.0:
                h = self._alt_ft() * 0 + (self.ground_elev_ft - rw.elevation_ft) * 0
                height_m = (self._alt_ft() - rw.elevation_ft) * M_PER_FT + h
                ang = math.degrees(math.atan2(height_m, dist))
                gs_err = ang - self.ils_gs_deg
                gs_valid = ang < 3 * self.ils_gs_deg + 5 and dist < 30000.0
        return loc_valid, err, gs_valid, gs_err, dme

    def _gps(self):
        """Return (bearing, dist, xtk, course) for current leg; advances waypoints."""
        if not self.waypoints:
            return 0.0, 0.0, 0.0, 0.0
        while True:
            wl = self.waypoints[self._wp_i]
            dist = geo.distance_m(self.lat, self.lon, wl[0], wl[1])
            course = geo.bearing_deg(self._leg_from[0], self._leg_from[1], wl[0], wl[1])
            al, cr = geo.along_cross(self._leg_from[0], self._leg_from[1], course,
                                     self.lat, self.lon)
            leg_len = geo.distance_m(self._leg_from[0], self._leg_from[1], wl[0], wl[1])
            reached = dist < 300.0 or (al > leg_len and leg_len > 600.0)
            if reached and self._wp_i < len(self.waypoints) - 1:
                self._leg_from = wl
                self._wp_i += 1
                continue
            brg = geo.bearing_deg(self.lat, self.lon, wl[0], wl[1])
            return brg, dist, cr, course

    # ------------------------------------------------------------------ autopilot
    def _track_deg(self):
        w = self._wind()
        contact = self.hgt < 0
        gs = self.u + self._wind_along() if contact else None
        if contact:
            return math.degrees(self.psi) % 360
        vE = self.u * math.sin(self.psi) + w[0]
        vN = self.u * math.cos(self.psi) + w[1]
        return math.degrees(math.atan2(vE, vN)) % 360.0

    def _autopilot(self, h, sig):
        P = self.ph
        agl_ft = max(0.0, self.hgt + REST_COMPRESSION) / M_PER_FT
        if self.hgt < 0 or (self.ap_apr and agl_ft < 25.0):
            self.ap_master = False
            return None
        V = max(math.hypot(max(self.u, 0.0), self.vz), 20.0)
        hdg = math.degrees(self.psi) % 360.0
        bank = math.degrees(self.phi)
        max_bank = self.ac.max_bank_deg
        err = None
        loc_valid, loc_err, gs_valid, gs_err, _ = (False, 0, False, 0, 0)
        if self.ap_apr:
            loc_valid, loc_err, gs_valid, gs_err, _ = self._ils()
        if self.ap_apr and loc_valid:
            des = self.ils_runway.heading_true - _clip(4.0 * loc_err, -25.0, 25.0)
            err = geo.wrap180(des - self._track_deg())
        elif (self.ap_nav or self.ap_apr) and self.waypoints:
            _, _, xtk, course = self._gps()
            des = course - _clip(xtk / 30.0, -30.0, 30.0)
            err = geo.wrap180(des - self._track_deg())
        elif self.ap_hdg:
            err = geo.wrap180(self.ap_hdg_target - hdg)
        bank_cmd = 0.0 if err is None else _clip(1.2 * err, -max_bank, max_bank)
        p_des = _clip(1.8 * (bank_cmd - bank), -20.0, 20.0)
        auth = _clip(V / (0.6 * P["vref"]), 0.15, 1.5)
        ail = _clip((p_des + 0.15 * bank) / (P["roll_dps"] * auth), -1.0, 1.0)

        alt_ft = self._alt_ft()
        if self.ap_apr and gs_valid:
            gs_kt = V / KT
            nominal = -gs_kt * 101.27 * math.tan(math.radians(self.ils_gs_deg))
            vs_cmd = _clip(nominal - 500.0 * gs_err, -1000.0, 300.0)
        elif self.ap_alt:
            vs_cmd = _clip(4.0 * (self.ap_alt_target - alt_ft), P["ap_vs_down"], P["ap_vs_up"])
        elif self.ap_vs:
            vs_cmd = self.ap_vs_target
        else:
            vs_cmd = self._pit_vs
        ias = V * math.sqrt(sig) / KT
        if ias < 1.2 * self.ac.v_stall_clean * (1 - 0.15 * self.flaps) and vs_cmd > 0:
            vs_cmd = 0.0
        gamma_cmd = vs_cmd / FPM / V
        gamma = self.vz / V
        e = gamma_cmd - gamma
        self._ap_ie = _clip(self._ap_ie + 0.5 * e * h, -0.6, 0.6)
        elev = _clip(2.2 * e + self._ap_ie - 0.25 * self.q, -1.0, 1.0)
        return ail, elev

    # ------------------------------------------------------------------ physics step
    def _step(self, h: float) -> None:
        P = self.ph
        m = self.cmd
        self.t += h
        if self.crashed:
            return
        # gusts
        if self.turb > 0:
            tau = 3.0
            amp = self.turb * math.sqrt(2.0 / tau * h)
            nz = self.rng.normal(size=3) * np.array([1.0, 1.0, 0.5])
            old = self.gust.copy()
            self.gust += -self.gust / tau * h + amp * nz
            if self.hgt >= 0:
                d = self.gust - old
                self.u -= d[0] * math.sin(self.psi) + d[1] * math.cos(self.psi)
        # engine
        mixture_ok = m["mixture"] > 0.05
        if self._start_left > 0:
            self._start_left -= h
            self.rpm += (700.0 - self.rpm) * min(1.0, h * 1.5)
            if self._start_left <= 0 and mixture_ok and self.fuel > 0:
                self.engine_running = True
        if self.engine_running and (not mixture_ok or self.fuel <= 0):
            self.engine_running = False
        # flaps / gear
        df = FLAP_RATE * h
        self.flaps += _clip(m["flaps"] - self.flaps, -df, df)
        if self.ac.retractable_gear:
            dg = GEAR_RATE * h
            self.gear_pos += _clip((1.0 if m["gear"] else 0.0) - self.gear_pos, -dg, dg)
        # alt/atmosphere
        alt_m = self.elev_m + max(0.0, self.hgt + REST_COMPRESSION)
        sig = self._sigma(alt_m)
        rho = RHO0 * sig
        # autopilot / controls
        ail, elev, rud = m["aileron"], m["elevator"], m["rudder"]
        if self.ap_master and self.ap_available:
            ap = self._autopilot(h, sig)
            if ap:
                ail, elev = ap
        thr_lever = m["throttle"]
        if self.ap_master and self.ap_spd and self.ac.has_autothrottle:
            ias = max(self.u, 0.0) * math.sqrt(sig) / KT
            e = self.ap_spd_target - ias
            self._at_i = _clip(self._at_i + 0.004 * e * h * 10.0, 0.0, 1.0)
            thr_lever = _clip(self._at_i + 0.02 * e, 0.0, 1.0)
            m["throttle"] = thr_lever
        if self.engine_running:
            self.pw += (thr_lever - self.pw) * min(1.0, h / P["spool_tau"])
            self.rpm += ((700.0 + 2000.0 * self.pw) - self.rpm) * min(1.0, h * 2.0)
            frac = 0.04 + 0.96 * self.pw
            self.fuel = max(0.0, self.fuel - (P["burn_idle"] + (P["burn_max"] - P["burn_idle"])
                                              * self.pw) * h / 3600.0)
        else:
            self.pw += (0.0 - self.pw) * min(1.0, h / P["spool_tau"])
            frac = 0.0
            if self._start_left <= 0:
                self.rpm += (0.0 - self.rpm) * min(1.0, h * 1.0)
        # aerodynamics
        ua = max(self.u, 0.0)
        vz_rel = self.vz - self.gust[2]
        V = math.hypot(ua, vz_rel)
        gamma = math.atan2(vz_rel, max(ua, 1.0))
        alpha = self.theta - gamma
        qbar = 0.5 * rho * V * V
        flap = self.flaps
        cl0 = P["CL0"] + P["DCL_FLAP"] * flap
        clmax = P["CLMAX0"] + P["DCLMAX_FLAP"] * flap
        a_s = (clmax - cl0) / P["CLA"]
        if alpha <= a_s:
            cl = max(cl0 + P["CLA"] * alpha, -0.9)
        else:
            cl = max(clmax - 6.0 * (alpha - a_s), 0.55 * clmax)
        hw = max(self.hgt, 0.0) + 1.2
        ge = math.exp(-hw / 2.5)
        cl *= 1.0 + 0.10 * ge
        cd = P["CD0"] + P["DCD_FLAP"] * flap + P["CD_GEAR"] * self.gear_pos \
            + P["K_IND"] * (1.0 - 0.4 * ge) * cl * cl
        L = qbar * P["S"] * cl
        D = qbar * P["S"] * cd
        phi_c = _clip(self.phi, -1.4, 1.4)
        Lv = L * math.cos(phi_c)
        lapse = self._lapse(sig)
        if not self.engine_running:
            T = 0.0
        elif P["thrust"] == "prop":
            T = P["eta"] * P["power_w"] * frac * lapse / max(V, P["vmin_prop"])
        else:
            T = P["thrust_n"] * frac * lapse * max(0.3, 1.0 - 0.25 * V / 100.0)
        cg, sg = math.cos(gamma), math.sin(gamma)
        ct, st = math.cos(self.theta), math.sin(self.theta)
        Fx = T * ct - D * cg - Lv * sg
        Fz = T * st - D * sg + Lv * cg - self.W
        contact = self.hgt < 0.0
        N = 0.0
        if contact:
            N = max(0.0, self.k_gear * (-self.hgt) + self.c_gear * (-self.vz))
            Fz += N
        a_u = Fx / P["mass"]
        a_z = Fz / P["mass"]
        vz_before = self.vz
        w = self._wind()
        w_a = w[0] * math.sin(self.psi) + w[1] * math.cos(self.psi)
        gs = self.u + w_a
        if contact:
            paved = self.on_paved()
            mu_r = self._paved_mu_roll if paved else self._grass_mu_roll
            mu_b = 0.6 if paved else 0.35
            brake = 1.0 if m["parking"] else 0.5 * (m["bl"] + m["br"])
            gs_t = gs + a_u * h
            dv = (mu_r + mu_b * brake) * N / P["mass"] * h
            if abs(gs_t) <= dv:
                gs_t = 0.0
            else:
                gs_t -= math.copysign(dv, gs_t)
            self.u = gs_t - w_a
        else:
            self.u += a_u * h
        self.vz += a_z * h
        prev_hgt = self.hgt
        self.hgt += self.vz * h
        # touchdown / crash
        if prev_hgt >= 0.0 and self.hgt < 0.0:
            sink = -vz_before * FPM
            if (sink > 600.0 or abs(math.degrees(self.phi)) > 30.0
                    or math.degrees(self.theta) < -6.0
                    or (self.ac.retractable_gear and self.gear_pos < 0.9)):
                self._crash()
                return
        if self.hgt < -0.8:
            self._crash()
            return
        contact = self.hgt < 0.0
        # pitch
        s = _clip(V / P["vref"], 0.1, 2.5)
        a_eq = self.a0 + self.KE * elev + self.KT_TRIM * m["trim"] + self.k_flap * flap
        qd = self.KA * s * s * (a_eq - alpha) - self.KQ * s * self.q
        if alpha > a_s:
            qd -= 5.0 * (alpha - a_s)
        if contact and self.theta > 0.0:
            qd -= 0.25
        self.theta += self.q * h
        self.q += qd * h
        if contact:
            tail = math.radians(P["tail_deg"])
            if self.theta < 0.0:
                self.theta, self.q = 0.0, max(self.q, 0.0)
            elif self.theta > tail:
                self.theta, self.q = tail, min(self.q, 0.0)
        # roll / yaw
        if contact:
            self.phi *= math.exp(-6.0 * h)
            self.p = -6.0 * self.phi
            gs = self.u + w_a
            nose = _clip(1.0 - math.degrees(self.theta) / 3.0, 0.0, 1.0)
            eff = 1.0 / (1.0 + (abs(gs) / 12.0) ** 2)
            delta = (math.radians(25.0) * m["steering"] + math.radians(8.0) * rud) * nose * eff
            r_t = gs * math.tan(delta) / P["wheelbase"]
            r_t += math.radians(12.0) * rud * _clip((V / 30.0) ** 2, 0.0, 1.5) * (1 - nose * 0)
            r_t += (m["br"] - m["bl"]) * math.radians(15.0) * min(1.0, abs(gs) / 3.0)
            if gs > 1.0:
                r_t -= math.radians(1.5) * self.pw * _clip(1.0 - gs / 25.0, 0.0, 1.0) \
                    * (P["power_w"] > 0 and P["thrust"] == "prop")
            self.r += (r_t - self.r) * min(1.0, h / 0.25)
        else:
            auth = _clip(V / (0.6 * P["vref"]), 0.15, 1.5)
            p_cmd = math.radians(P["roll_dps"]) * ail * auth - 0.15 * self.phi \
                + math.radians(8.0) * rud
            if alpha > a_s:
                p_cmd += math.radians(20.0) * _clip((alpha - a_s) / 0.05, 0.0, 1.0) \
                    * self._stall_dir
            else:
                self._stall_dir = 1.0 if self.rng.random() < 0.5 else -1.0
            self.p += (p_cmd - self.p) * min(1.0, h / 0.4)
            self.phi = _clip(self.phi + self.p * h, -1.4, 1.4)
            self.r = G * math.tan(self.phi) / max(V, 15.0) + math.radians(3.0) * rud \
                - 0.05 * self.p
        self.psi = (self.psi + self.r * h) % (2 * math.pi)
        # position
        if contact:
            gs = self.u + w_a
            vE, vN = gs * math.sin(self.psi), gs * math.cos(self.psi)
        else:
            vE = self.u * math.sin(self.psi) + w[0]
            vN = self.u * math.cos(self.psi) + w[1]
        self.lat += math.degrees(vN * h / geo.R_EARTH_M)
        self.lon += math.degrees(vE * h / (geo.R_EARTH_M * math.cos(math.radians(self.lat))))
        self._vE, self._vN = vE, vN

    def _crash(self):
        self.crashed = True
        self.engine_running = False
        self.u = self.vz = self.q = self.p = self.r = 0.0
        self.hgt = _clip(self.hgt, -REST_COMPRESSION, 0.0)
        self._vE = self._vN = 0.0

    # ------------------------------------------------------------------ state
    def read(self) -> State:
        return self._make_state(noisy=self.noise > 0)

    def _make_state(self, noisy: bool) -> State:
        P = self.ph
        s = State()
        s.t = self.t
        s.lat, s.lon = self.lat, self.lon
        agl_ft = max(0.0, self.hgt + REST_COMPRESSION) / M_PER_FT
        alt_m = self.elev_m + max(0.0, self.hgt + REST_COMPRESSION)
        sig = self._sigma(alt_m)
        ua = max(self.u, 0.0)
        V = math.hypot(ua, self.vz - self.gust[2])
        contact = self.hgt <= 0.0
        vE = getattr(self, "_vE", 0.0)
        vN = getattr(self, "_vN", 0.0)
        gs = math.hypot(vE, vN) / KT
        s.alt_msl_ft = self.ground_elev_ft + agl_ft
        s.alt_agl_ft = agl_ft
        s.ias_kt = V * math.sqrt(sig) / KT
        s.gs_kt = gs
        s.vs_fpm = self.vz * FPM
        s.pitch_deg = math.degrees(self.theta)
        s.bank_deg = math.degrees(self.phi)
        s.heading_true = math.degrees(self.psi) % 360.0
        s.heading_mag = (s.heading_true - self.mag_var) % 360.0
        s.track_true = (math.degrees(math.atan2(vE, vN)) % 360.0) if gs > 0.5 \
            else s.heading_true
        s.p_rate, s.q_rate, s.r_rate = (math.degrees(self.p), math.degrees(self.q),
                                        math.degrees(self.r))
        s.on_ground = contact
        s.gear_down = self.gear_pos > 0.5
        s.flaps = self.flaps
        s.throttle = self.cmd["throttle"]
        s.engine_running = self.engine_running
        s.rpm = self.rpm
        s.fuel_gal = self.fuel
        s.crashed = self.crashed
        s.paused = self.paused
        s.sim_rate = self.sim_rate
        s.ap_master, s.ap_hdg, s.ap_alt, s.ap_vs = (self.ap_master, self.ap_hdg, self.ap_alt,
                                                    self.ap_vs)
        s.ap_nav, s.ap_apr = self.ap_nav, self.ap_apr
        s.ap_alt_target_ft = self.ap_alt_target
        s.ap_vs_target_fpm = self.ap_vs_target
        s.ap_hdg_target = self.ap_hdg_target
        brg, dist, xtk, _ = self._gps()
        s.gps_wp_bearing, s.gps_wp_dist_m, s.gps_xtk_m = brg, dist, xtk
        lv, le, gv, ge, dme = self._ils()
        s.nav_loc_valid, s.nav_loc_err_deg = lv, le
        s.nav_gs_valid, s.nav_gs_err_deg = gv, ge
        s.nav_dme_m = dme
        s.surface_is_runway = contact and self.on_paved()
        s.com1_mhz = 118.0
        s.raw = {"trim": self.cmd["trim"], "flags": dict(self.flags), "parking_brake":
                 self.cmd["parking"], "ap_spd": self.ap_spd, "ap_spd_target": self.ap_spd_target,
                 "gear_pos": self.gear_pos, "wind": self._wind().tolist()}
        if noisy and self.noise > 0:
            n, g = self.noise, self.nrng.normal
            s.ias_kt = max(0.0, s.ias_kt + g() * 0.3 * n)
            s.gs_kt = max(0.0, s.gs_kt + g() * 0.3 * n)
            s.pitch_deg += g() * 0.1 * n
            s.bank_deg += g() * 0.1 * n
            s.heading_true = (s.heading_true + g() * 0.2 * n) % 360.0
            s.heading_mag = (s.heading_true - self.mag_var) % 360.0
            s.vs_fpm += g() * 15.0 * n
            s.alt_msl_ft += g() * 1.5 * n
            if not contact:
                s.alt_agl_ft = max(0.0, s.alt_agl_ft + g() * 1.5 * n)
            s.gps_xtk_m += g() * 1.0 * n
        return s
