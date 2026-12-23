//! Shared hand-flying building blocks (port of `mfs_pilot/ctrl/common.py`).
//!
//! Gains are scaled with the aircraft's reference speeds so the same code flies a C172, a
//! turboprop and a jet. Conventions follow `types`.

use serde_json::{Map, Value};

use crate::geo;
use crate::pid::{clamp, slew, Pid};
use crate::types::{Aircraft, Runway, Sim, State};

pub const NM: f64 = 1852.0;
pub const FT: f64 = geo::M_PER_FT;
pub const G: f64 = 9.80665;
/// Vertical speed (ft/min) produced by 1 kt of speed on a 1 degree path.
pub const FPM_PER_KT_DEG: f64 = 101.2686 * std::f64::consts::PI / 180.0;

/// Status dictionaries keep the Python keys.
pub type Status = Map<String, Value>;

pub(crate) fn put(m: &mut Status, key: &str, value: impl Into<Value>) {
    m.insert(key.to_owned(), value.into());
}

/// A numeric tuning value from `aircraft.extra` (Python's `float(extra.get(key, default))`).
pub fn extra_f64(ac: &Aircraft, key: &str, default: f64) -> f64 {
    ac.extra.get(key).and_then(to_f64).unwrap_or(default)
}

/// Python truthiness of a JSON value.
pub(crate) fn truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(o) => !o.is_empty(),
    }
}

pub(crate) fn to_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse().ok(),
        Value::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
        _ => None,
    }
}

/// Lowest speed we are willing to fly (about 1.2 Vs, a bit lower with flaps).
pub fn ias_floor(ac: &Aircraft, flaps: f64) -> f64 {
    let base = 1.2 * ac.v_stall_clean * (1.0 - 0.15 * clamp(flaps, 0.0, 1.0));
    if flaps >= 0.5 {
        // landing config: v_ref is the authority
        base.min(0.93 * ac.v_ref)
    } else {
        base
    }
}

pub fn gamma_deg(vs_fpm: f64, ias_kt: f64) -> f64 {
    vs_fpm / (FPM_PER_KT_DEG * ias_kt.max(40.0))
}

pub fn vs_for_gamma(gamma: f64, speed_kt: f64) -> f64 {
    gamma * FPM_PER_KT_DEG * speed_kt.max(40.0)
}

/// Bank angle for a coordinated turn at `rate_dps` (signed).
pub fn bank_for_rate(rate_dps: f64, tas_kt: f64) -> f64 {
    let v = tas_kt.max(40.0) * geo::KT_TO_MS;
    (v * rate_dps.to_radians() / G).atan().to_degrees()
}

/// Bank command that turns toward a track/heading error (target - current).
/// Python's defaults: `gain` 0.30, `max_rate` 3.0.
pub fn bank_for_track(track_err_deg: f64, ias_kt: f64, max_bank: f64, gain: f64, max_rate: f64) -> f64 {
    let rate = clamp(gain * track_err_deg, -max_rate, max_rate);
    clamp(bank_for_rate(rate, ias_kt), -max_bank, max_bank)
}

/// Ground track when moving fast enough to be meaningful, else the heading.
pub fn track_for_state(st: &State) -> f64 {
    if st.gs_kt > 30.0 {
        st.track_true
    } else {
        st.heading_true
    }
}

/// Track to fly to converge on a course line; `xtk_m > 0` means right of the course.
/// Python's defaults: `lookahead_s` 18, `max_angle` 35, `min_look_m` 700.
pub fn intercept_track(course: f64, xtk_m: f64, gs_kt: f64, lookahead_s: f64, max_angle: f64, min_look_m: f64) -> f64 {
    let look = (gs_kt * geo::KT_TO_MS * lookahead_s).max(min_look_m);
    let ang = clamp(xtk_m.atan2(look).to_degrees(), -max_angle, max_angle);
    geo::wrap360(course - ang)
}

/// Distance before a waypoint at which to start a fly-by turn of `delta_deg`.
/// Python's default `bank_deg` is 20.
pub fn turn_lead_m(delta_deg: f64, ias_kt: f64, bank_deg: f64) -> f64 {
    let d = delta_deg.abs().min(120.0);
    let v = ias_kt.max(60.0) * geo::KT_TO_MS;
    let r = v * v / (G * bank_deg.max(5.0).to_radians().tan());
    r * (d.to_radians() / 2.0).tan()
}

/// Position relative to a runway: along (+ down the runway from threshold), cross (+ right).
#[derive(Debug, Clone)]
pub struct RunwayFrame {
    pub rw: Runway,
}

impl RunwayFrame {
    pub fn new(rw: Runway) -> Self {
        RunwayFrame { rw }
    }

    pub fn heading(&self) -> f64 {
        self.rw.heading_true
    }

    pub fn locate(&self, lat: f64, lon: f64) -> (f64, f64) {
        geo::along_cross(self.rw.threshold_lat, self.rw.threshold_lon, self.rw.heading_true, lat, lon)
    }

    pub fn point(&self, along_m: f64, cross_m: f64) -> (f64, f64) {
        let rw = &self.rw;
        let (lat, lon) = geo::offset(rw.threshold_lat, rw.threshold_lon, rw.heading_true, along_m);
        if cross_m != 0.0 {
            geo::offset(lat, lon, rw.heading_true + 90.0, cross_m)
        } else {
            (lat, lon)
        }
    }
}

/// Pitch and bank hold with speed-scaled gains and slow auto-trim.
pub struct AttitudeHold {
    pub reference: f64,
    pub pitch_pid: Pid,
    /// `None` until the sim told us the trim position.
    pub trim: Option<f64>,
    trim_ok: bool,
}

impl AttitudeHold {
    pub fn new(ac: &Aircraft) -> Self {
        AttitudeHold {
            reference: ac.v_app.max(1.3 * ac.v_stall_clean).max(30.0),
            pitch_pid: Pid::new(0.06, 0.02, 0.020, -1.0, 1.0).with_i_limit(0.6),
            trim: None,
            trim_ok: true,
        }
    }

    fn scale(&self, ias: f64) -> f64 {
        clamp(self.reference / ias.max(0.5 * self.reference), 0.55, 1.8)
    }

    pub fn elevator(&mut self, pitch_cmd: f64, st: &State, dt: f64) -> f64 {
        let k = self.scale(st.ias_kt);
        if self.trim.is_none() && self.trim_ok {
            match st.raw.get("trim").and_then(to_f64) {
                None => self.trim_ok = false,
                Some(t) => self.trim = Some(t),
            }
        }
        let err = pitch_cmd - st.pitch_deg;
        let out = clamp(k * self.pitch_pid.update_error(err, dt, Some(-st.q_rate)), -1.0, 1.0);
        if let Some(trim) = self.trim {
            if dt > 0.0 {
                // move the trim slowly so the integral term drains into it
                self.trim = Some(clamp(trim + 0.03 * self.pitch_pid.integral() * dt, -1.0, 1.0));
            }
        }
        out
    }

    pub fn aileron(&self, bank_cmd: f64, st: &State) -> f64 {
        let k = self.scale(st.ias_kt);
        clamp(k * (0.03 * (bank_cmd - st.bank_deg) - 0.015 * st.p_rate), -1.0, 1.0)
    }

    pub fn reset(&mut self) {
        self.pitch_pid.reset(0.0);
    }
}

/// Vertical-speed hold producing a pitch command (deg): `gamma_cmd` plus a learned offset.
pub struct VsPitch {
    pub pid: Pid,
    ready: bool,
}

impl VsPitch {
    pub fn new(ac: &Aircraft) -> Self {
        Self::with_gains(ac, 0.5, 0.12)
    }

    pub fn with_gains(_ac: &Aircraft, kp: f64, ki: f64) -> Self {
        VsPitch { pid: Pid::new(kp, ki, 0.0, -10.0, 18.0).with_i_limit(18.0), ready: false }
    }

    pub fn reset(&mut self, st: Option<&State>) {
        self.ready = false;
        self.pid.reset(0.0);
        if let Some(st) = st {
            self.preload(st);
        }
    }

    fn preload(&mut self, st: &State) {
        let g = gamma_deg(st.vs_fpm, st.ias_kt);
        self.pid.reset(clamp(st.pitch_deg - g, -10.0, 18.0));
        self.ready = true;
    }

    /// Python's defaults: `pmin` -10, `pmax` 15.
    pub fn update(&mut self, vs_cmd: f64, st: &State, dt: f64, pmin: f64, pmax: f64) -> f64 {
        if !self.ready {
            self.preload(st);
        }
        let k = 1.0 / (FPM_PER_KT_DEG * st.ias_kt.max(40.0));
        let g_cmd = vs_cmd * k;
        let g_now = st.vs_fpm * k;
        let o = self.pid.update_error(g_cmd - g_now, dt, Some(0.0));
        clamp(g_cmd + o, pmin, pmax)
    }
}

/// Hold an airspeed with pitch (power fixed, e.g. climb at full power).
pub struct SpeedPitch {
    kp0: f64,
    kd0: f64,
    pub pid: Pid,
    ready: bool,
    prev_ias: Option<f64>,
    acc: f64,
}

impl SpeedPitch {
    pub fn new(ac: &Aircraft) -> Self {
        Self::with_gains(ac, 0.6, 0.05, 1.5)
    }

    pub fn with_gains(_ac: &Aircraft, kp: f64, ki: f64, kd: f64) -> Self {
        SpeedPitch {
            kp0: kp,
            kd0: kd,
            pid: Pid::new(kp, ki, kd, -20.0, 25.0).with_i_limit(25.0),
            ready: false,
            prev_ias: None,
            acc: 0.0,
        }
    }

    pub fn reset(&mut self, st: Option<&State>) {
        self.ready = false;
        self.prev_ias = None;
        self.pid.reset(0.0);
        if let Some(st) = st {
            self.pid.reset(clamp(st.pitch_deg, -20.0, 25.0));
            self.ready = true;
        }
    }

    pub fn update(&mut self, target_kt: f64, st: &State, dt: f64, pmin: f64, pmax: f64) -> f64 {
        if !self.ready {
            self.pid.reset(clamp(st.pitch_deg, -20.0, 25.0));
            self.ready = true;
        }
        if let Some(prev) = self.prev_ias {
            if dt > 0.0 {
                let a = (st.ias_kt - prev) / dt;
                self.acc += 0.2 * (a - self.acc);
            }
        }
        self.prev_ias = Some(st.ias_kt);
        // kp/kd scaled so one knot matters less on a fast aircraft
        let s = clamp(100.0 / st.ias_kt.max(50.0), 0.35, 1.5);
        self.pid.kp = self.kp0 * s;
        self.pid.kd = self.kd0 * s;
        // fast -> pitch up: error = ias - target
        let out = self.pid.update_error(st.ias_kt - target_kt, dt, Some(self.acc));
        clamp(out, pmin, pmax)
    }
}

/// Hold an airspeed with the throttle (PI + feed-forward, slew limited).
pub struct SpeedThrottle {
    pub pid: Pid,
    pub slew_rate: f64,
    pub out: Option<f64>,
    ready: bool,
}

impl SpeedThrottle {
    pub fn new(ac: &Aircraft) -> Self {
        Self::with_slew(ac, 0.35)
    }

    pub fn with_slew(_ac: &Aircraft, slew_rate: f64) -> Self {
        SpeedThrottle {
            pid: Pid::new(0.05, 0.012, 0.0, -1.0, 1.0).with_i_limit(0.6),
            slew_rate,
            out: None,
            ready: false,
        }
    }

    pub fn reset(&mut self) {
        self.ready = false;
        self.out = None;
        self.pid.reset(0.0);
    }

    /// Python's defaults: `ff` 0.5, `tmin` 0, `tmax` 1.
    pub fn update(&mut self, target_kt: f64, st: &State, dt: f64, ff: f64, tmin: f64, tmax: f64) -> f64 {
        if !self.ready {
            self.pid.reset(clamp(st.throttle - ff, -0.6, 0.6));
            self.out = Some(clamp(st.throttle, tmin, tmax));
            self.ready = true;
        }
        let raw = ff + self.pid.update_error(target_kt - st.ias_kt, dt, None);
        let tgt = clamp(raw, tmin, tmax);
        let out = slew(self.out.unwrap_or(tgt), tgt, self.slew_rate, dt);
        self.out = Some(out);
        out
    }
}

/// Heading hold on the ground via rudder (+ nose wheel steering at low speed).
pub struct GroundTrack {
    vr: f64,
}

impl GroundTrack {
    pub fn new(ac: &Aircraft) -> Self {
        GroundTrack { vr: ac.vr }
    }

    /// Returns (rudder, steering). Python's defaults: `kp` 0.03, `kd` 0.02.
    pub fn update(&self, hdg_cmd: f64, st: &State, kp: f64, kd: f64) -> (f64, f64) {
        let err = geo::wrap180(hdg_cmd - st.heading_true);
        let u = clamp(kp * err - kd * st.r_rate, -1.0, 1.0);
        let steer = if st.ias_kt < 0.5 * self.vr && st.gs_kt < 40.0 {
            clamp(0.25 * u, -1.0, 1.0)
        } else {
            0.0
        };
        (u, steer)
    }
}

/// Disengage the built-in autopilot if it is on (AP_MASTER toggles). True if the event was sent.
pub fn ap_off(sim: Option<&mut dyn Sim>, st: &State) -> bool {
    match sim {
        Some(sim) if st.ap_master => sim.event("AP_MASTER", None).is_ok(),
        _ => false,
    }
}
