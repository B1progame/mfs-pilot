//! Shared data types and the Sim interface (port of `mfs_pilot/types.py`).
//!
//! Conventions (all modules obey these; the MSFS adapter converts at the boundary):
//! - Angles in degrees, headings 0..360 TRUE unless named `*_mag`. Bank + = right wing down.
//!   Pitch + = nose up.
//! - Distances in metres, altitudes in feet, speeds in knots, vertical speed in ft/min.
//! - Control outputs are normalised: elevator +1 = full back stick (nose up), aileron +1 = roll
//!   right, rudder +1 = yaw right, steering +1 = nose wheel right, throttle 0..1, brakes 0..1,
//!   flaps 0..1 (fraction of travel), trim -1..+1 (+ = nose up).
//! - Positions are WGS84 lat/lon degrees.

use serde::{Deserialize, Deserializer, Serialize};
use serde_json::{Map, Value};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    Preflight,
    EngineStart,
    TaxiOut,
    Takeoff,
    Climb,
    Cruise,
    Descent,
    Approach,
    /// Final and flare.
    Landing,
    Rollout,
    TaxiIn,
    Shutdown,
    Done,
    /// Go-around / reject are handled inside phases; this is a hard stop.
    Abort,
}

impl Phase {
    /// Same strings as the Python enum values.
    pub fn as_str(self) -> &'static str {
        match self {
            Phase::Preflight => "preflight",
            Phase::EngineStart => "engine_start",
            Phase::TaxiOut => "taxi_out",
            Phase::Takeoff => "takeoff",
            Phase::Climb => "climb",
            Phase::Cruise => "cruise",
            Phase::Descent => "descent",
            Phase::Approach => "approach",
            Phase::Landing => "landing",
            Phase::Rollout => "rollout",
            Phase::TaxiIn => "taxi_in",
            Phase::Shutdown => "shutdown",
            Phase::Done => "done",
            Phase::Abort => "abort",
        }
    }
}

/// One snapshot of the sim. All fields always populated (0/false when unknown).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct State {
    /// Sim time in seconds (monotonic).
    pub t: f64,
    pub lat: f64,
    pub lon: f64,
    pub alt_msl_ft: f64,
    pub alt_agl_ft: f64,
    /// What the altimeter shows (ATC and the autopilot use this); 0 = unknown.
    pub alt_ind_ft: f64,
    pub ias_kt: f64,
    pub gs_kt: f64,
    pub vs_fpm: f64,
    pub pitch_deg: f64,
    pub bank_deg: f64,
    pub heading_true: f64,
    pub heading_mag: f64,
    pub track_true: f64,
    /// Roll rate, deg/s.
    pub p_rate: f64,
    /// Pitch rate, deg/s.
    pub q_rate: f64,
    /// Yaw rate, deg/s.
    pub r_rate: f64,
    pub on_ground: bool,
    pub gear_down: bool,
    /// 0..1, current.
    pub flaps: f64,
    /// 0..1, current lever.
    pub throttle: f64,
    pub engine_running: bool,
    pub rpm: f64,
    pub fuel_gal: f64,
    pub crashed: bool,
    pub paused: bool,
    pub sim_rate: f64,
    // autopilot readback
    pub ap_master: bool,
    pub ap_hdg: bool,
    pub ap_alt: bool,
    pub ap_vs: bool,
    pub ap_nav: bool,
    pub ap_apr: bool,
    pub ap_alt_target_ft: f64,
    pub ap_vs_target_fpm: f64,
    pub ap_hdg_target: f64,
    // nav radios / GPS
    /// True bearing to the next GPS waypoint.
    pub gps_wp_bearing: f64,
    pub gps_wp_dist_m: f64,
    /// + = right of course.
    pub gps_xtk_m: f64,
    pub nav_loc_valid: bool,
    /// + = aircraft right of the localiser (need to fly left).
    pub nav_loc_err_deg: f64,
    pub nav_gs_valid: bool,
    /// + = aircraft above the glideslope.
    pub nav_gs_err_deg: f64,
    pub nav_dme_m: f64,
    // ground
    pub surface_is_runway: bool,
    // ATC / mission hints read from SimVars where available
    pub com1_mhz: f64,
    pub transponder: i32,
    /// Any extra SimVars the adapter chose to read.
    pub raw: Map<String, Value>,
}

impl Default for State {
    fn default() -> Self {
        State {
            t: 0.0,
            lat: 0.0,
            lon: 0.0,
            alt_msl_ft: 0.0,
            alt_agl_ft: 0.0,
            alt_ind_ft: 0.0,
            ias_kt: 0.0,
            gs_kt: 0.0,
            vs_fpm: 0.0,
            pitch_deg: 0.0,
            bank_deg: 0.0,
            heading_true: 0.0,
            heading_mag: 0.0,
            track_true: 0.0,
            p_rate: 0.0,
            q_rate: 0.0,
            r_rate: 0.0,
            on_ground: true,
            gear_down: true,
            flaps: 0.0,
            throttle: 0.0,
            engine_running: false,
            rpm: 0.0,
            fuel_gal: 0.0,
            crashed: false,
            paused: false,
            sim_rate: 1.0,
            ap_master: false,
            ap_hdg: false,
            ap_alt: false,
            ap_vs: false,
            ap_nav: false,
            ap_apr: false,
            ap_alt_target_ft: 0.0,
            ap_vs_target_fpm: 0.0,
            ap_hdg_target: 0.0,
            gps_wp_bearing: 0.0,
            gps_wp_dist_m: 0.0,
            gps_xtk_m: 0.0,
            nav_loc_valid: false,
            nav_loc_err_deg: 0.0,
            nav_gs_valid: false,
            nav_gs_err_deg: 0.0,
            nav_dme_m: 0.0,
            surface_is_runway: false,
            com1_mhz: 0.0,
            transponder: 0,
            raw: Map::new(),
        }
    }
}

/// Command set. `None` = leave unchanged. Adapters must only send changed values.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Controls {
    pub elevator: Option<f64>,
    pub aileron: Option<f64>,
    pub rudder: Option<f64>,
    pub steering: Option<f64>,
    pub throttle: Option<f64>,
    pub brake_left: Option<f64>,
    pub brake_right: Option<f64>,
    pub flaps: Option<f64>,
    pub gear: Option<bool>,
    pub trim: Option<f64>,
    pub mixture: Option<f64>,
    pub prop: Option<f64>,
    pub parking_brake: Option<bool>,
}

impl Controls {
    /// `other` wins where it is not `None`.
    pub fn merged(&self, other: &Controls) -> Controls {
        Controls {
            elevator: other.elevator.or(self.elevator),
            aileron: other.aileron.or(self.aileron),
            rudder: other.rudder.or(self.rudder),
            steering: other.steering.or(self.steering),
            throttle: other.throttle.or(self.throttle),
            brake_left: other.brake_left.or(self.brake_left),
            brake_right: other.brake_right.or(self.brake_right),
            flaps: other.flaps.or(self.flaps),
            gear: other.gear.or(self.gear),
            trim: other.trim.or(self.trim),
            mixture: other.mixture.or(self.mixture),
            prop: other.prop.or(self.prop),
            parking_brake: other.parking_brake.or(self.parking_brake),
        }
    }
}

pub type SimError = Box<dyn std::error::Error + Send + Sync>;
pub type SimResult<T> = Result<T, SimError>;

/// Implemented by the MSFS adapter and the fake sim.
pub trait Sim {
    fn connect(&mut self) -> SimResult<()>;
    fn read(&mut self) -> SimResult<State>;
    fn apply(&mut self, c: &Controls) -> SimResult<()>;
    /// Send a SimConnect key event by name (e.g. "AP_MASTER", "AP_HDG_HOLD_ON").
    fn event(&mut self, name: &str, value: Option<i64>) -> SimResult<()>;
    /// Write a SimVar (e.g. AUTOPILOT ALTITUDE LOCK VAR). Python's default unit is "number".
    fn set_var(&mut self, name: &str, value: f64, unit: &str) -> SimResult<()>;
    fn set_ap_targets(
        &mut self,
        heading: Option<f64>,
        altitude_ft: Option<f64>,
        vs_fpm: Option<f64>,
        speed_kt: Option<f64>,
    ) -> SimResult<()>;
    fn set_sim_rate(&mut self, rate: f64) -> SimResult<()>;
    /// Real sim: sleep until `dt` wall seconds passed. Fake sim: advance physics by `dt`.
    fn tick(&mut self, dt: f64) -> SimResult<()>;
    fn close(&mut self) -> SimResult<()>;
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Runway {
    pub icao: String,
    /// e.g. "26L"
    pub ident: String,
    pub threshold_lat: f64,
    pub threshold_lon: f64,
    pub heading_true: f64,
    pub length_m: f64,
    #[serde(default = "default_width_m")]
    pub width_m: f64,
    #[serde(default)]
    pub elevation_ft: f64,
    #[serde(default)]
    pub far_lat: f64,
    #[serde(default)]
    pub far_lon: f64,
    #[serde(default)]
    pub ils_freq_mhz: Option<f64>,
}

fn default_width_m() -> f64 {
    30.0
}

impl Runway {
    pub fn new(
        icao: impl Into<String>,
        ident: impl Into<String>,
        threshold_lat: f64,
        threshold_lon: f64,
        heading_true: f64,
        length_m: f64,
    ) -> Self {
        Runway {
            icao: icao.into(),
            ident: ident.into(),
            threshold_lat,
            threshold_lon,
            heading_true,
            length_m,
            width_m: default_width_m(),
            elevation_ft: 0.0,
            far_lat: 0.0,
            far_lon: 0.0,
            ils_freq_mhz: None,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Waypoint {
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: Option<f64>,
    pub name: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Plan {
    pub origin: String,
    pub destination: String,
    pub dep_runway: Runway,
    pub arr_runway: Runway,
    pub cruise_alt_ft: f64,
    /// Waypoints between departure and arrival.
    #[serde(default)]
    pub waypoints: Vec<Waypoint>,
    /// Destination parking target (optional).
    #[serde(default)]
    pub parking_lat: f64,
    #[serde(default)]
    pub parking_lon: f64,
}

/// Per-aircraft tuning. Loaded from `profiles/*.json` via [`crate::profile::load`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Aircraft {
    pub name: String,
    /// Substrings of the sim aircraft title that select this profile.
    #[serde(deserialize_with = "string_or_list")]
    pub title_match: Vec<String>,
    #[serde(deserialize_with = "whole_number")]
    pub engines: i64,
    // speeds (KIAS)
    pub vr: f64,
    pub v_climb: f64,
    pub v_cruise: f64,
    /// Final approach speed (flaps landing).
    pub v_app: f64,
    /// Threshold speed.
    pub v_ref: f64,
    pub v_flap_extend: f64,
    pub v_taxi_kt: f64,
    pub v_stall_clean: f64,
    // configuration
    pub flaps_takeoff: f64,
    pub flaps_approach: f64,
    pub flaps_landing: f64,
    pub retractable_gear: bool,
    // power
    pub climb_throttle: f64,
    pub cruise_throttle: f64,
    pub mixture_cruise: f64,
    // geometry / performance
    pub flare_height_ft: f64,
    pub flare_pitch_deg: f64,
    pub approach_pitch_deg: f64,
    pub max_bank_deg: f64,
    pub glide_deg: f64,
    /// AP can follow GPS (NAV mode on GPS) and APR.
    pub has_gps_ap: bool,
    pub has_autothrottle: bool,
    // control sign flips if calibration shows the sim convention differs (-1 or +1)
    #[serde(deserialize_with = "whole_number")]
    pub elevator_sign: i64,
    #[serde(deserialize_with = "whole_number")]
    pub aileron_sign: i64,
    #[serde(deserialize_with = "whole_number")]
    pub rudder_sign: i64,
    #[serde(deserialize_with = "whole_number")]
    pub steering_sign: i64,
    /// Engine start steps: `{"event": str, "value": int|null, "wait": seconds}` or `{"var": ..}`.
    pub start_sequence: Vec<Value>,
    pub shutdown_sequence: Vec<Value>,
    pub extra: Map<String, Value>,
}

impl Default for Aircraft {
    /// Python's dataclass defaults; `name` and `title_match` are empty.
    fn default() -> Self {
        Aircraft {
            name: String::new(),
            title_match: Vec::new(),
            engines: 1,
            vr: 55.0,
            v_climb: 74.0,
            v_cruise: 110.0,
            v_app: 70.0,
            v_ref: 62.0,
            v_flap_extend: 100.0,
            v_taxi_kt: 8.0,
            v_stall_clean: 50.0,
            flaps_takeoff: 0.0,
            flaps_approach: 0.5,
            flaps_landing: 1.0,
            retractable_gear: false,
            climb_throttle: 1.0,
            cruise_throttle: 0.75,
            mixture_cruise: 1.0,
            flare_height_ft: 20.0,
            flare_pitch_deg: 6.0,
            approach_pitch_deg: -1.0,
            max_bank_deg: 25.0,
            glide_deg: 3.0,
            has_gps_ap: true,
            has_autothrottle: false,
            elevator_sign: 1,
            aileron_sign: 1,
            rudder_sign: 1,
            steering_sign: 1,
            start_sequence: Vec::new(),
            shutdown_sequence: Vec::new(),
            extra: Map::new(),
        }
    }
}

fn string_or_list<'de, D: Deserializer<'de>>(d: D) -> Result<Vec<String>, D::Error> {
    match Value::deserialize(d)? {
        Value::String(s) => Ok(vec![s]),
        v => serde_json::from_value(v)
            .map_err(|_| serde::de::Error::custom("title_match must be a list of strings")),
    }
}

/// Accepts `2` and `2.0`, as the untyped Python loader does.
fn whole_number<'de, D: Deserializer<'de>>(d: D) -> Result<i64, D::Error> {
    let x = f64::deserialize(d)?;
    if x.fract() == 0.0 {
        Ok(x as i64)
    } else {
        Err(serde::de::Error::custom(format!("expected a whole number, got {x}")))
    }
}
