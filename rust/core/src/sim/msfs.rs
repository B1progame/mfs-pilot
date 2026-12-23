//! MSFS 2024 adapter (port of `mfs_pilot/sim/msfs.py`).
//!
//! [`MsfsSim`] holds all conversion logic (units, signs, changed-only, pause/crash detection); the
//! raw transport is a [`Backend`]. The real one is [`crate::sim::simconnect::SimConnectBackend`].

use std::collections::HashMap;
use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

use serde_json::{json, Map, Value};

use super::{Capabilities, WeatherReadout, WEATHER_VARS};
use crate::geo::{wrap180, wrap360};
use crate::profile::{self, AircraftData, ProfileError};
use crate::types::{Aircraft, Controls, Sim, SimResult, State};

pub const AXIS: f64 = 16383.0;
pub const SIM_RATES: [f64; 10] = [0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0, 64.0, 128.0];

/// Connection lost, or a connection failure. `code`: `disconnected`, `dll` (library missing, wrong
/// bitness), `refused` (SimConnect_Open failed), `no_open_reply`, `not_in_flight`.
#[derive(Debug, Clone, PartialEq)]
pub struct SimConnectError {
    pub code: &'static str,
    pub message: String,
}

impl SimConnectError {
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        SimConnectError { code, message: message.into() }
    }
}

impl fmt::Display for SimConnectError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for SimConnectError {}

fn disconnected(message: impl Into<String>) -> SimConnectError {
    SimConnectError::new("disconnected", message)
}

/// Raw transport to the simulator.
pub trait Backend {
    fn open(&mut self) -> Result<(), SimConnectError>;
    fn close(&mut self);
    fn alive(&mut self) -> bool;
    /// Which vars are valid; starts the stream.
    fn define(&mut self, vars: &[(&str, &str)]) -> Result<Vec<bool>, SimConnectError>;
    /// The newest sample with a sequence number above `after_seq`, waiting up to `timeout` s.
    fn latest(&mut self, after_seq: i64, timeout: f64) -> SimResult<Option<(i64, Vec<Option<f64>>)>>;
    /// `value` is already wrapped to 0..2^32-1.
    fn send_event(&mut self, name: &str, value: u32) -> bool;
    fn set_var(&mut self, name: &str, unit: &str, value: f64) -> bool;
    fn read_string(&mut self, name: &str) -> String;
    /// One-shot static read.
    fn read_var(&mut self, name: &str, unit: &str) -> Option<f64>;
    fn set_input_event(&mut self, name: &str, value: f64) -> bool;
    fn list_input_events(&mut self) -> Vec<String>;
}

/// key, SimVar name, unit
pub const VARS: [(&str, &str, &str); 62] = [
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
    ("magvar", "MAGVAR", "degrees"),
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
];

fn var_index(key: &str) -> usize {
    static IDX: OnceLock<HashMap<&str, usize>> = OnceLock::new();
    IDX.get_or_init(|| VARS.iter().enumerate().map(|(i, v)| (v.0, i)).collect())[key]
}

fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

/// -1..1 -> -16383..16383
fn ax(v: f64) -> i64 {
    (clamp(v, -1.0, 1.0) * AXIS).round_ties_even() as i64
}

fn lever(v: f64) -> i64 {
    (clamp(v, 0.0, 1.0) * AXIS).round_ties_even() as i64
}

pub type Clock = Box<dyn Fn() -> f64 + Send>;
pub type Sleep = Box<dyn Fn(f64) + Send>;

/// Constructor options of Python's `MsfsSim`.
pub struct MsfsOptions {
    pub profile: Option<Aircraft>,
    /// Monotonic seconds.
    pub clock: Clock,
    pub sleep: Sleep,
    pub resend_interval: f64,
    pub connect_timeout: f64,
    pub disconnect_timeout: f64,
    pub ap_write_vars: bool,
}

impl Default for MsfsOptions {
    fn default() -> Self {
        let start = Instant::now();
        MsfsOptions {
            profile: None,
            clock: Box::new(move || start.elapsed().as_secs_f64()),
            sleep: Box::new(|s| std::thread::sleep(Duration::from_secs_f64(s.max(0.0)))),
            resend_interval: 1.0,
            connect_timeout: 60.0,
            disconnect_timeout: 5.0,
            ap_write_vars: true,
        }
    }
}

/// [`Sim`] implementation for the real simulator.
pub struct MsfsSim<B: Backend> {
    pub backend: B,
    pub profile: Aircraft,
    pub connected: bool,
    pub ap_index: u32,
    clock: Clock,
    sleep: Sleep,
    resend_interval: f64,
    connect_timeout: f64,
    disconnect_timeout: f64,
    ap_write_vars: bool,
    valid: Vec<bool>,
    seq: i64,
    last_state: Option<State>,
    last_sample_wall: f64,
    abs_prev: Option<f64>,
    frozen_since: Option<f64>,
    rate_prev: Option<(f64, f64, f64, f64)>, // (t, pitch, bank, hdg)
    rates: (f64, f64, f64),
    sent: HashMap<&'static str, (i64, f64)>, // channel -> (value, wall time)
    parking_toggled_at: f64,
    next_tick: Option<f64>,
    caps: Option<Capabilities>,
}

impl<B: Backend> MsfsSim<B> {
    pub fn new(backend: B, o: MsfsOptions) -> Self {
        MsfsSim {
            backend,
            profile: o.profile.unwrap_or_else(profile::generic),
            connected: false,
            ap_index: 1,
            clock: o.clock,
            sleep: o.sleep,
            resend_interval: o.resend_interval,
            connect_timeout: o.connect_timeout,
            disconnect_timeout: o.disconnect_timeout,
            ap_write_vars: o.ap_write_vars,
            valid: Vec::new(),
            seq: -1,
            last_state: None,
            last_sample_wall: 0.0,
            abs_prev: None,
            frozen_since: None,
            rate_prev: None,
            rates: (0.0, 0.0, 0.0),
            sent: HashMap::new(),
            parking_toggled_at: -1e9,
            next_tick: None,
            caps: None,
        }
    }

    pub fn set_profile(&mut self, ac: Aircraft) {
        self.profile = ac;
        self.sent.clear();
    }

    fn extra(&self, key: &str, default: f64) -> f64 {
        self.profile.extra.get(key).and_then(Value::as_f64).unwrap_or(default)
    }

    // ------------------------------------------------------------------ connection

    /// Connects with exponential backoff (0.5 s -> 5 s). The error carries the reason of the last
    /// attempt. `timeout` overrides `connect_timeout`; 0 means no limit.
    pub fn connect_within(&mut self, timeout: Option<f64>) -> Result<(), SimConnectError> {
        let limit = timeout.unwrap_or(self.connect_timeout);
        let start = (self.clock)();
        let mut delay: f64 = 0.5;
        let mut attempts = 0;
        loop {
            attempts += 1;
            self.backend.close();
            let vars: Vec<(&str, &str)> = VARS.iter().map(|v| (v.1, v.2)).collect();
            match self.backend.open().and_then(|()| self.backend.define(&vars)) {
                Ok(valid) => {
                    self.valid = valid;
                    self.connected = true;
                    break;
                }
                Err(e) => {
                    self.connected = false;
                    let waited = (self.clock)() - start;
                    if e.code == "dll" || (limit != 0.0 && waited > limit) {
                        return Err(SimConnectError::new(e.code, format!(
                            "could not connect to MSFS [{}] after {attempts} attempt(s), {waited:.0} s: {e}",
                            e.code)));
                    }
                    eprintln!("MSFS not reachable [{}] ({e}); retrying in {delay:.1}s", e.code);
                    (self.sleep)(delay);
                    delay = f64::min(5.0, delay * 1.6);
                }
            }
        }
        let bad: Vec<&str> = self.valid.iter().zip(&VARS).filter(|(ok, _)| !**ok).map(|(_, v)| v.1).collect();
        if !bad.is_empty() {
            eprintln!("SimVars not available (read as 0): {bad:?}");
        }
        self.reset_runtime();
        // wait for the first sample so read() can be called immediately
        let t0 = (self.clock)();
        while (self.clock)() - t0 < 10.0 {
            match self.backend.latest(-1, 0.25) {
                Ok(Some(_)) => return Ok(()),
                Ok(None) => {}
                Err(e) => return Err(disconnected(e.to_string())),
            }
        }
        Err(disconnected("connected but no SimVar data arrived within 10 s"))
    }

    pub fn reconnect(&mut self) -> Result<(), SimConnectError> {
        self.connected = false;
        self.connect_within(None)
    }

    fn reset_runtime(&mut self) {
        self.seq = -1;
        self.sent.clear();
        self.abs_prev = None;
        self.frozen_since = None;
        self.rate_prev = None;
        self.rates = (0.0, 0.0, 0.0);
        self.next_tick = None;
    }

    // ------------------------------------------------------------------ reading
    fn lost(&mut self, message: impl Into<String>) -> SimConnectError {
        self.connected = false;
        disconnected(message)
    }

    pub fn read_state(&mut self) -> Result<State, SimConnectError> {
        if !self.connected {
            return Err(disconnected("not connected"));
        }
        let now = (self.clock)();
        let got = match self.backend.latest(self.seq, 0.25) {
            Ok(Some(s)) => Ok(Some((s, true))),
            Ok(None) => self.backend.latest(-1, 0.0).map(|s| s.map(|s| (s, false))), // newest, even if stale
            Err(e) => Err(e),
        };
        let got = match got {
            Ok(g) => g,
            Err(e) => return Err(self.lost(e.to_string())),
        };
        if !self.backend.alive() {
            return Err(self.lost("SimConnect connection closed (sim quit?)"));
        }
        let Some(((seq, values), fresh)) = got else {
            if now - self.last_sample_wall > self.disconnect_timeout && self.last_sample_wall != 0.0 {
                return Err(self.lost("no data from sim"));
            }
            let Some(st) = &mut self.last_state else { return Err(disconnected("no data from sim yet")) };
            st.paused = true;
            return Ok(st.clone());
        };
        if fresh {
            self.seq = seq;
            self.last_sample_wall = now;
        } else if now - self.last_sample_wall > self.disconnect_timeout {
            return Err(self.lost("sim data stream stalled"));
        }
        let st = self.build_state(&values, fresh, now);
        self.last_state = Some(st.clone());
        Ok(st)
    }

    fn is_valid(&self, i: usize, values: &[Option<f64>]) -> bool {
        i < values.len() && self.valid.get(i) == Some(&true)
    }

    fn var(&self, values: &[Option<f64>], key: &str, default: f64) -> f64 {
        let i = var_index(key);
        match values.get(i) {
            Some(&Some(v)) if self.is_valid(i, values) && !v.is_nan() => v,
            _ => default,
        }
    }

    fn build_state(&mut self, values: &[Option<f64>], fresh: bool, wall: f64) -> State {
        let t = self.var(values, "abs_time", 0.0);
        let pitch = self.var(values, "pitch", 0.0) * self.extra("pitch_sign", -1.0);
        let bank = self.var(values, "bank", 0.0) * self.extra("bank_sign", -1.0);
        let hdg_true = wrap360(self.var(values, "hdg_true", 0.0));

        // pause detection: sim time frozen while samples keep arriving (or no samples at all)
        let mut paused = !fresh;
        if fresh && self.abs_prev == Some(t) {
            match self.frozen_since {
                None => self.frozen_since = Some(wall),
                Some(since) if wall - since > 0.3 => paused = true,
                Some(_) => {}
            }
        } else if fresh {
            self.frozen_since = None;
        }
        if fresh {
            self.abs_prev = Some(t);
        }

        // angular rates from attitude derivative on sim time (sign-safe, no body-axis ambiguity)
        let (mut p, mut q, mut r) = self.rates;
        if fresh && !paused {
            match self.rate_prev {
                Some(prev) if 0.0 < t - prev.0 && t - prev.0 < 1.0 => {
                    let (dt, a) = (t - prev.0, 0.6);
                    p += a * ((bank - prev.2) / dt - p);
                    q += a * ((pitch - prev.1) / dt - q);
                    r += a * (wrap180(hdg_true - prev.3) / dt - r);
                }
                Some(prev) if t - prev.0 < 1.0 => {}
                _ => (p, q, r) = (0.0, 0.0, 0.0),
            }
            self.rates = (p, q, r);
            self.rate_prev = Some((t, pitch, bank, hdg_true));
        }

        let g = |k: &str| self.var(values, k, 0.0);
        let on = |k: &str| g(k) != 0.0;
        let magvar = g("magvar");
        let loc_valid = on("loc_valid");
        let fullscale = self.extra("loc_fullscale_deg", 2.5);
        let mut raw: Map<String, Value> = VARS
            .iter()
            .enumerate()
            .filter(|(i, _)| self.is_valid(*i, values))
            .map(|(i, v)| (v.0.to_string(), json!(values[i])))
            .collect();
        raw.insert("parking_brake".into(), json!(on("parking")));
        let sim_rate = self.var(values, "sim_rate", 1.0);

        State {
            t,
            lat: g("lat"),
            lon: g("lon"),
            alt_msl_ft: g("alt_msl"),
            alt_agl_ft: g("alt_agl"),
            alt_ind_ft: g("alt_ind"),
            ias_kt: g("ias"),
            gs_kt: g("gs"),
            vs_fpm: g("vs"),
            pitch_deg: pitch,
            bank_deg: bank,
            heading_true: hdg_true,
            heading_mag: wrap360(g("hdg_mag")),
            track_true: wrap360(g("track")),
            p_rate: p,
            q_rate: q,
            r_rate: r,
            on_ground: on("on_ground"),
            gear_down: !self.profile.retractable_gear || on("gear"),
            flaps: clamp(g("flaps"), 0.0, 1.0),
            throttle: clamp(g("throttle"), 0.0, 1.0),
            engine_running: on("combustion") || g("rpm") > 300.0,
            rpm: g("rpm"),
            fuel_gal: g("fuel"),
            crashed: g("crash_flag") > 0.0 || g("crash_seq") > 0.0,
            paused,
            sim_rate: if sim_rate != 0.0 { sim_rate } else { 1.0 },
            ap_master: on("ap_master"),
            ap_hdg: on("ap_hdg"),
            ap_alt: on("ap_alt"),
            ap_vs: on("ap_vs"),
            ap_nav: on("ap_nav"),
            ap_apr: on("ap_apr"),
            ap_alt_target_ft: g("ap_alt_tgt"),
            ap_vs_target_fpm: g("ap_vs_tgt"),
            ap_hdg_target: wrap360(g("ap_hdg_tgt") + magvar), // bug is magnetic -> true
            gps_wp_bearing: wrap360(g("wp_bearing")),
            gps_wp_dist_m: g("wp_dist"),
            gps_xtk_m: g("xtk") * self.extra("xtk_sign", 1.0),
            nav_loc_valid: loc_valid,
            // CDI + = needle right = we are LEFT
            nav_loc_err_deg: if loc_valid { -g("cdi") / 127.0 * fullscale } else { 0.0 },
            nav_gs_valid: on("gs_valid"),
            nav_gs_err_deg: g("gs_err") * self.extra("gs_err_sign", 1.0),
            nav_dme_m: g("dme"),
            surface_is_runway: on("on_runway"),
            com1_mhz: g("com1"),
            transponder: g("xpdr").round_ties_even() as i32,
            raw,
        }
    }

    // ------------------------------------------------------------------ writing

    /// Sends only changed control values. Returns the number of events transmitted.
    pub fn send_controls(&mut self, c: &Controls) -> usize {
        let now = (self.clock)();
        let mut sent = 0;
        // our +1 elevator = back = nose up, the sim axis is negative for nose up; measured in MSFS
        // 2024 (2026-12-22): positive aileron/rudder/steering values turn LEFT, ours mean right
        let p = &self.profile;
        let axis = |v: Option<f64>, sign: i64| v.map(|v| ax(-clamp(v, -1.0, 1.0) * sign as f64));
        let brake = |v: Option<f64>| v.map(|v| ax(clamp(v, 0.0, 1.0) * 2.0 - 1.0)); // -16383 = released
        let trim_sign = self.extra("trim_sign", 1.0);
        // (channel, event, value, resend)
        let channels = [
            ("elevator", "AXIS_ELEVATOR_SET", axis(c.elevator, p.elevator_sign), true),
            ("aileron", "AXIS_AILERONS_SET", axis(c.aileron, p.aileron_sign), true),
            ("rudder", "AXIS_RUDDER_SET", axis(c.rudder, p.rudder_sign), true),
            ("steering", "STEERING_SET", axis(c.steering, p.steering_sign), true),
            ("throttle", "THROTTLE_SET", c.throttle.map(lever), true),
            ("brake_l", "AXIS_LEFT_BRAKE_SET", brake(c.brake_left), true),
            ("brake_r", "AXIS_RIGHT_BRAKE_SET", brake(c.brake_right), true),
            ("mixture", "MIXTURE_SET", c.mixture.map(lever), true),
            ("prop", "PROP_PITCH_SET", c.prop.map(lever), true),
            // UNVERIFIED sign: + = nose up assumed, flip via extra.trim_sign
            ("trim", "AXIS_ELEV_TRIM_SET", c.trim.map(|v| ax(clamp(v, -1.0, 1.0) * trim_sign)), false),
            ("flaps", "FLAPS_SET", c.flaps.map(lever), false),
            ("gear", "GEAR_SET", c.gear.filter(|_| p.retractable_gear).map(i64::from), false),
        ];
        for (ch, ev, val, resend) in channels {
            let Some(val) = val else { continue };
            let last = self.sent.get(ch).copied();
            let stale = resend
                && self.resend_interval > 0.0
                && last.is_some_and(|l| now - l.1 >= self.resend_interval);
            if (last.map(|l| l.0) != Some(val) || stale) && self.send(ev, val) {
                self.sent.insert(ch, (val, now));
                sent += 1;
            }
        }
        if let Some(want) = c.parking_brake {
            let cur = self.last_state.as_ref().and_then(|s| s.raw.get("parking_brake")?.as_bool());
            if cur != Some(want) && now - self.parking_toggled_at > 1.0 && self.send("PARKING_BRAKES", 0) {
                self.parking_toggled_at = now;
                sent += 1;
            }
        }
        sent
    }

    fn send(&mut self, name: &str, value: i64) -> bool {
        self.backend.send_event(name, value as u32) // two's complement, as `& 0xFFFFFFFF`
    }

    /// MSFS 2024 input event (cockpit switches). Best effort; false if unsupported.
    pub fn input_event(&mut self, name: &str, value: f64) -> bool {
        self.backend.set_input_event(name, value)
    }

    pub fn list_input_events(&mut self) -> Vec<String> {
        self.backend.list_input_events()
    }

    // ------------------------------------------------------------------ misc

    /// TITLE (aircraft.cfg title), falling back to ATC MODEL. Empty if unreadable.
    pub fn aircraft_title(&mut self) -> String {
        ["TITLE", "ATC MODEL"]
            .iter()
            .map(|n| self.backend.read_string(n))
            .find(|s| !s.is_empty())
            .unwrap_or_default()
    }

    /// One-shot read of any SimVar (static aircraft data etc.). `None` if unavailable.
    pub fn static_var(&mut self, name: &str, unit: &str) -> Option<f64> {
        self.backend.read_var(name, unit).filter(|v| !v.is_nan())
    }

    pub fn read_weather_vars(&mut self) -> WeatherReadout {
        WEATHER_VARS.iter().map(|(n, u)| (n.to_string(), json!(self.static_var(n, u)))).collect()
    }

    /// What the loaded aircraft supports. Probed live, cached until the aircraft changes; falls
    /// back to the profile when a var is unreadable.
    pub fn capabilities(&mut self) -> Capabilities {
        let title = self.aircraft_title();
        if let Some(c) = self.caps.as_ref().filter(|c| c.title.as_deref() == Some(&title)) {
            return c.clone();
        }
        let n_eng = match self.static_var("NUMBER OF ENGINES", "number") {
            Some(n) if n != 0.0 => n as i64,
            _ => self.profile.engines,
        };
        let ap = self.static_var("AUTOPILOT AVAILABLE", "bool").is_none_or(|v| v != 0.0);
        let throttle_arm = self.static_var("AUTOPILOT THROTTLE ARM", "bool").is_some_and(|v| v != 0.0);
        let retractable = self.static_var("IS GEAR RETRACTABLE", "bool");
        let p = &self.profile;
        let caps = Capabilities {
            title: Some(title),
            ap_available: ap,
            gps_nav: ap && p.has_gps_ap,
            apr: ap && p.has_gps_ap,
            autothrottle: throttle_arm || p.has_autothrottle,
            engines: n_eng,
            multi_engine: Some(n_eng > 1),
            retractable_gear: retractable.map_or(p.retractable_gear, |v| v != 0.0),
            fms_like: Some(p.extra.get("fms_like").is_some_and(|v| v.as_bool() == Some(true))),
        };
        self.caps = Some(caps.clone());
        caps
    }

    /// Hand-written profile if one matches, else auto-derived from live SimVars and cached.
    pub fn derive_profile(&mut self, directory: impl AsRef<Path>, save: bool) -> Result<Aircraft, ProfileError> {
        let ac = profile::derive_profile(self, directory, save, false)?;
        self.set_profile(ac.clone());
        self.caps = None;
        Ok(ac)
    }

    pub fn detect_profile(&mut self, directory: impl Into<PathBuf>) -> Aircraft {
        let ac = profile::load_for_title(&self.aircraft_title(), directory.into());
        self.set_profile(ac.clone());
        ac
    }
}

impl<B: Backend> AircraftData for MsfsSim<B> {
    fn detect_aircraft_title(&mut self) -> String {
        self.aircraft_title()
    }

    fn read_var(&mut self, name: &str, unit: &str) -> Option<f64> {
        self.static_var(name, unit)
    }
}

impl<B: Backend> Sim for MsfsSim<B> {
    fn connect(&mut self) -> SimResult<()> {
        Ok(self.connect_within(None)?)
    }

    fn read(&mut self) -> SimResult<State> {
        Ok(self.read_state()?)
    }

    fn apply(&mut self, c: &Controls) -> SimResult<()> {
        self.send_controls(c);
        Ok(())
    }

    fn event(&mut self, name: &str, value: Option<i64>) -> SimResult<()> {
        if !self.send(name, value.unwrap_or(0)) {
            eprintln!("event {name} failed");
        }
        Ok(())
    }

    fn set_var(&mut self, name: &str, value: f64, unit: &str) -> SimResult<()> {
        if !self.backend.set_var(name, unit, value) {
            eprintln!("set_var {name} failed");
        }
        Ok(())
    }

    /// `heading` is TRUE degrees (converted to the magnetic heading bug).
    fn set_ap_targets(&mut self, heading: Option<f64>, altitude_ft: Option<f64>, vs_fpm: Option<f64>,
                      speed_kt: Option<f64>) -> SimResult<()> {
        let i = self.ap_index;
        let mv = self.last_state.as_ref().and_then(|s| s.raw.get("magvar")?.as_f64()).unwrap_or(0.0);
        let mag = heading.map(|h| (wrap360(h - mv).round_ties_even() as i64).rem_euclid(360));
        let targets = [
            (mag, "HEADING_BUG_SET", format!("AUTOPILOT HEADING LOCK DIR:{i}"), "degrees"),
            (altitude_ft.map(|v| v.round_ties_even() as i64), "AP_ALT_VAR_SET_ENGLISH",
             format!("AUTOPILOT ALTITUDE LOCK VAR:{i}"), "feet"),
            (vs_fpm.map(|v| v.round_ties_even() as i64), "AP_VS_VAR_SET_ENGLISH",
             format!("AUTOPILOT VERTICAL HOLD VAR:{i}"), "feet per minute"),
            (speed_kt.map(|v| v.round_ties_even() as i64), "AP_SPD_VAR_SET",
             "AUTOPILOT AIRSPEED HOLD VAR".to_string(), "knots"),
        ];
        for (value, event, var, unit) in targets {
            let Some(value) = value else { continue };
            self.event(event, Some(value))?;
            if self.ap_write_vars {
                self.set_var(&var, value as f64, unit)?;
            }
        }
        Ok(())
    }

    /// Steps SIM_RATE_INCR/DECR until SIMULATION RATE matches (verified by read-back).
    fn set_sim_rate(&mut self, rate: f64) -> SimResult<()> {
        let mut ti = 0;
        for (k, r) in SIM_RATES.iter().enumerate() {
            if (r - rate).abs() < (SIM_RATES[ti] - rate).abs() {
                ti = k;
            }
        }
        for _ in 0..12 {
            let Ok(cur) = self.read_state().map(|s| s.sim_rate) else { break };
            if (cur - SIM_RATES[ti]).abs() < 1e-6 {
                break;
            }
            let mut ci = 0;
            for (k, r) in SIM_RATES.iter().enumerate() {
                if (r - cur).abs() < (SIM_RATES[ci] - cur).abs() {
                    ci = k;
                }
            }
            if ci == ti {
                break;
            }
            self.event(if ti > ci { "SIM_RATE_INCR" } else { "SIM_RATE_DECR" }, None)?;
            (self.sleep)(0.3);
        }
        Ok(())
    }

    /// Sleeps so that consecutive calls are `dt` wall seconds apart (fixed cadence).
    fn tick(&mut self, dt: f64) -> SimResult<()> {
        let now = (self.clock)();
        let next = match self.next_tick {
            Some(n) if now - n <= 5.0 * dt => n,
            _ => now,
        } + dt;
        self.next_tick = Some(next);
        if next - now > 0.0 {
            (self.sleep)(next - now);
        }
        Ok(())
    }

    fn close(&mut self) -> SimResult<()> {
        self.connected = false;
        self.backend.close();
        Ok(())
    }
}
