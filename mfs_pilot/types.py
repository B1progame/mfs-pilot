"""Shared data types and the Sim interface. Every module depends on this file only.

Conventions (ALL modules obey these; the MSFS adapter converts at the boundary):
  - Angles in degrees, headings 0..360 TRUE unless named *_mag. Bank + = right wing down.
    Pitch + = nose up.
  - Distances in metres, altitudes in feet, speeds in knots, vertical speed in ft/min.
  - Control outputs are normalised: elevator +1 = full BACK stick (nose up), -1 = forward.
    aileron +1 = roll right, rudder +1 = yaw right, steering +1 = nose wheel right,
    throttle 0..1, brakes 0..1, flaps 0..1 (fraction of travel), trim -1..+1 (+ = nose up).
  - Positions are WGS84 lat/lon degrees.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Protocol


class Phase(str, Enum):
    PREFLIGHT = "preflight"
    ENGINE_START = "engine_start"
    TAXI_OUT = "taxi_out"
    TAKEOFF = "takeoff"
    CLIMB = "climb"
    CRUISE = "cruise"
    DESCENT = "descent"
    APPROACH = "approach"
    LANDING = "landing"      # final + flare
    ROLLOUT = "rollout"
    TAXI_IN = "taxi_in"
    SHUTDOWN = "shutdown"
    DONE = "done"
    ABORT = "abort"          # go-around / reject handled inside phases; this is a hard stop


@dataclass
class State:
    """One snapshot of the sim. All fields always populated (0/False when unknown)."""
    t: float = 0.0                 # sim time seconds (monotonic)
    lat: float = 0.0
    lon: float = 0.0
    alt_msl_ft: float = 0.0
    alt_agl_ft: float = 0.0
    alt_ind_ft: float = 0.0        # what the altimeter shows (ATC and the autopilot use this); 0 = unknown
    ias_kt: float = 0.0
    gs_kt: float = 0.0
    vs_fpm: float = 0.0
    pitch_deg: float = 0.0
    bank_deg: float = 0.0
    heading_true: float = 0.0
    heading_mag: float = 0.0
    track_true: float = 0.0
    p_rate: float = 0.0            # deg/s roll rate
    q_rate: float = 0.0            # deg/s pitch rate
    r_rate: float = 0.0            # deg/s yaw rate
    on_ground: bool = True
    gear_down: bool = True
    flaps: float = 0.0             # 0..1 current
    throttle: float = 0.0          # 0..1 current lever
    engine_running: bool = False
    rpm: float = 0.0
    fuel_gal: float = 0.0
    crashed: bool = False
    paused: bool = False
    sim_rate: float = 1.0
    # autopilot readback
    ap_master: bool = False
    ap_hdg: bool = False
    ap_alt: bool = False
    ap_vs: bool = False
    ap_nav: bool = False
    ap_apr: bool = False
    ap_alt_target_ft: float = 0.0
    ap_vs_target_fpm: float = 0.0
    ap_hdg_target: float = 0.0
    # nav radios / GPS
    gps_wp_bearing: float = 0.0    # true bearing to next GPS waypoint
    gps_wp_dist_m: float = 0.0
    gps_xtk_m: float = 0.0         # + = right of course
    nav_loc_valid: bool = False
    nav_loc_err_deg: float = 0.0   # + = aircraft RIGHT of localiser (need to fly left)
    nav_gs_valid: bool = False
    nav_gs_err_deg: float = 0.0    # + = aircraft ABOVE glideslope
    nav_dme_m: float = 0.0
    # ground
    surface_is_runway: bool = False
    # ATC / mission hints read from SimVars where available
    com1_mhz: float = 0.0
    transponder: int = 0
    raw: dict = field(default_factory=dict)   # any extra SimVars the adapter chose to read


@dataclass
class Controls:
    """Command set. None = leave unchanged. Adapters must only send changed values."""
    elevator: Optional[float] = None
    aileron: Optional[float] = None
    rudder: Optional[float] = None
    steering: Optional[float] = None
    throttle: Optional[float] = None
    brake_left: Optional[float] = None
    brake_right: Optional[float] = None
    flaps: Optional[float] = None
    gear: Optional[bool] = None
    trim: Optional[float] = None
    mixture: Optional[float] = None
    prop: Optional[float] = None
    parking_brake: Optional[bool] = None

    def merged(self, other: "Controls") -> "Controls":
        """other wins where it is not None."""
        out = Controls()
        for f in self.__dataclass_fields__:
            v = getattr(other, f)
            setattr(out, f, v if v is not None else getattr(self, f))
        return out


class Sim(Protocol):
    """Implemented by mfs_pilot.sim.msfs.MsfsSim and mfs_pilot.sim.fake.FakeSim."""

    def connect(self) -> None: ...
    def read(self) -> State: ...
    def apply(self, c: Controls) -> None: ...
    def event(self, name: str, value: Optional[int] = None) -> None:
        """Send a SimConnect key event by name (e.g. 'AP_MASTER', 'AP_HDG_HOLD_ON')."""
    def set_var(self, name: str, value: float, unit: str = "number") -> None:
        """Write a SimVar (e.g. AUTOPILOT ALTITUDE LOCK VAR). Used for AP targets."""
    def set_ap_targets(self, heading: Optional[float] = None, altitude_ft: Optional[float] = None,
                       vs_fpm: Optional[float] = None, speed_kt: Optional[float] = None) -> None: ...
    def set_sim_rate(self, rate: float) -> None: ...
    def tick(self, dt: float) -> None:
        """Real sim: sleep until dt wall seconds passed. Fake sim: advance physics by dt."""
    def close(self) -> None: ...


@dataclass
class Runway:
    icao: str
    ident: str                 # e.g. "26L"
    threshold_lat: float
    threshold_lon: float
    heading_true: float
    length_m: float
    width_m: float = 30.0
    elevation_ft: float = 0.0
    far_lat: float = 0.0
    far_lon: float = 0.0
    ils_freq_mhz: Optional[float] = None


@dataclass
class Waypoint:
    lat: float
    lon: float
    alt_ft: Optional[float] = None
    name: str = ""


@dataclass
class Plan:
    origin: str
    destination: str
    dep_runway: Runway
    arr_runway: Runway
    cruise_alt_ft: float
    waypoints: list = field(default_factory=list)   # list[Waypoint] between departure and arrival
    parking_lat: float = 0.0       # destination parking target (optional)
    parking_lon: float = 0.0


@dataclass
class Aircraft:
    """Per-aircraft tuning. Loaded from profiles/*.json via mfs_pilot.profile.load()."""
    name: str
    title_match: list            # substrings of the sim aircraft title that select this profile
    engines: int = 1
    # speeds (KIAS)
    vr: float = 55.0
    v_climb: float = 74.0
    v_cruise: float = 110.0
    v_app: float = 70.0          # final approach speed (flaps landing)
    v_ref: float = 62.0          # threshold speed
    v_flap_extend: float = 100.0
    v_taxi_kt: float = 8.0
    v_stall_clean: float = 50.0
    # configuration
    flaps_takeoff: float = 0.0
    flaps_approach: float = 0.5
    flaps_landing: float = 1.0
    retractable_gear: bool = False
    # power
    climb_throttle: float = 1.0
    cruise_throttle: float = 0.75
    mixture_cruise: float = 1.0
    # geometry / performance
    flare_height_ft: float = 20.0
    flare_pitch_deg: float = 6.0
    approach_pitch_deg: float = -1.0
    max_bank_deg: float = 25.0
    glide_deg: float = 3.0
    has_gps_ap: bool = True      # AP can follow GPS (NAV mode on GPS) and APR
    has_autothrottle: bool = False
    # control sign flips if calibration shows the sim convention differs (-1 or +1)
    elevator_sign: int = 1
    aileron_sign: int = 1
    rudder_sign: int = 1
    steering_sign: int = 1
    # engine start: list of {"event": str, "value": int|None, "wait": seconds} or {"var":..}
    start_sequence: list = field(default_factory=list)
    shutdown_sequence: list = field(default_factory=list)
    extra: dict = field(default_factory=dict)
