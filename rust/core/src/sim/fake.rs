//! FakeSim: deterministic reduced-order flight model implementing [`Sim`] (port of `sim/fake.py`;
//! the model is described there).

use std::f64::consts::PI;

use serde_json::{json, Map, Value};

use super::rng::Rng;
use super::{Capabilities, WeatherReadout, WEATHER_VARS};
use crate::geo::{self, KT_TO_MS as KT, M_PER_FT};
use crate::types::{Aircraft, Controls, Runway, Sim, SimResult, State, Waypoint};

const G: f64 = 9.80665;
const RHO0: f64 = 1.225;
const FPM: f64 = 196.8504; // m/s -> ft/min
const REST_COMPRESSION: f64 = 0.1; // m
const FLAP_RATE: f64 = 1.0 / 6.0; // fraction per second
const GEAR_RATE: f64 = 1.0 / 6.0;
const KE: f64 = 0.30;
const KT_TRIM: f64 = 0.10;
const KA: f64 = 16.0;
const KQ: f64 = 5.6;
const GRASS_MU_ROLL: f64 = 0.06;
const PAVED_MU_ROLL: f64 = 0.02;

macro_rules! physics {
    ($($f:ident: $v:expr,)*) => {
        /// Physics constants of a preset (Python's `phys` dict). Defaults are the C172.
        #[derive(Debug, Clone)]
        pub struct Physics {
            $(pub $f: f64,)*
            pub jet: bool,
            pub ap_available: bool,
        }
        impl Default for Physics {
            fn default() -> Self {
                Physics { $($f: $v,)* jet: false, ap_available: true }
            }
        }
        impl Physics {
            fn set(&mut self, key: &str, v: &Value) {
                match key {
                    $(stringify!($f) => self.$f = v.as_f64().unwrap_or(self.$f),)*
                    "thrust" => self.jet = v.as_str() != Some("prop"),
                    "ap_available" => self.ap_available = v.as_bool().unwrap_or(self.ap_available),
                    _ => {}
                }
            }
        }
    };
}

physics! {
    mass: 1050.0, s: 16.2, cl0: 0.30, cla: 5.2, clmax0: 1.65, dcl_flap: 0.65, dclmax_flap: 0.8,
    cd0: 0.028, dcd_flap: 0.06, k_ind: 0.065, cd_gear: 0.0,
    power_w: 120e3, eta: 0.62, vmin_prop: 35.0, thrust_n: 0.0, lapse_k: 1.132,
    spool_tau: 0.8, vref: 50.0, v_trim_kt: 94.0, roll_dps: 55.0, wheelbase: 1.65, tail_deg: 12.0,
    fuel_gal: 40.0, burn_idle: 1.5, burn_max: 11.0, start_time: 4.0,
    ap_vs_up: 600.0, ap_vs_down: -1000.0,
}

/// JSON keys in the Python dict differ from the field names only in capitalisation.
fn phys_key(k: &str) -> String {
    k.to_ascii_lowercase()
}

/// `PRESETS[name]["physics"]`.
pub fn preset_physics(name: &str) -> Option<Physics> {
    let base = Physics::default();
    Some(match name {
        "c172" => base,
        "c172_noap" => Physics { ap_available: false, ..base },
        "turboprop" => Physics {
            mass: 3200.0, s: 18.0, cla: 5.5, clmax0: 1.6, cd0: 0.025, k_ind: 0.05,
            cd_gear: 0.012, power_w: 520e3, eta: 0.72, vmin_prop: 45.0, lapse_k: 0.45,
            spool_tau: 1.5, vref: 75.0, v_trim_kt: 140.0, roll_dps: 45.0,
            wheelbase: 2.8, tail_deg: 11.0, fuel_gal: 250.0, burn_idle: 25.0,
            burn_max: 70.0, start_time: 12.0, ap_vs_up: 1200.0, ap_vs_down: -1500.0, ..base
        },
        "jet" => Physics {
            mass: 6500.0, s: 24.0, cl0: 0.20, cla: 5.5, clmax0: 1.5, dcl_flap: 0.7,
            dclmax_flap: 0.9, cd0: 0.022, k_ind: 0.045, cd_gear: 0.015, jet: true,
            thrust_n: 15000.0, lapse_k: 0.9, spool_tau: 2.0, vref: 110.0, v_trim_kt: 200.0,
            roll_dps: 40.0, wheelbase: 4.5, tail_deg: 10.0, fuel_gal: 450.0,
            burn_idle: 60.0, burn_max: 330.0, start_time: 15.0, ap_vs_up: 1500.0,
            ap_vs_down: -2000.0, ..base
        },
        _ => return None,
    })
}

/// `PRESETS[name]["aircraft"]`.
pub fn preset_aircraft(name: &str) -> Option<Aircraft> {
    let names = |v: [&str; 2]| v.map(String::from).to_vec();
    let c172 = Aircraft {
        name: "Fake C172".into(), title_match: names(["Cessna 172", "C172"]), engines: 1, vr: 55.0,
        v_climb: 74.0, v_cruise: 110.0, v_app: 70.0, v_ref: 62.0, v_flap_extend: 100.0,
        v_stall_clean: 48.0, retractable_gear: false, has_autothrottle: false,
        flaps_approach: 0.5, flaps_landing: 1.0, ..Aircraft::default()
    };
    Some(match name {
        "c172" => c172,
        "c172_noap" => Aircraft { name: "Fake C172 (no AP)".into(), has_gps_ap: false, ..c172 },
        "turboprop" => Aircraft {
            name: "Fake Turboprop".into(), title_match: names(["TBM", "King Air"]), engines: 1,
            vr: 90.0, v_climb: 120.0, v_cruise: 240.0, v_app: 95.0, v_ref: 85.0,
            v_flap_extend: 170.0, v_taxi_kt: 12.0, v_stall_clean: 82.0,
            retractable_gear: true, has_autothrottle: true, flaps_takeoff: 0.3,
            flaps_approach: 0.5, flaps_landing: 1.0, max_bank_deg: 25.0, ..Aircraft::default()
        },
        "jet" => Aircraft {
            name: "Fake Jet".into(), title_match: names(["Citation", "CJ4"]), engines: 2, vr: 108.0,
            v_climb: 190.0, v_cruise: 340.0, v_app: 125.0, v_ref: 115.0,
            v_flap_extend: 200.0, v_taxi_kt: 15.0, v_stall_clean: 104.0,
            retractable_gear: true, has_autothrottle: true, flaps_takeoff: 0.3,
            flaps_approach: 0.5, flaps_landing: 1.0, max_bank_deg: 30.0, ..Aircraft::default()
        },
        _ => return None,
    })
}

/// A preset by name, or a profile (its `extra.fake_preset` / `extra.fake_physics` pick the model).
#[derive(Debug, Clone)]
pub enum Model {
    Preset(String),
    Profile(Box<Aircraft>),
}

impl From<&str> for Model {
    fn from(s: &str) -> Model {
        Model::Preset(s.to_string())
    }
}

/// Keyword arguments of Python's `FakeSim(...)`.
#[derive(Debug, Clone)]
pub struct FakeOptions {
    pub aircraft: Model,
    pub ap_available: Option<bool>,
    pub ground_elev_ft: f64,
    pub seed: u64,
    pub wind_kt: f64,
    pub wind_from_deg: f64,
    pub turbulence_kt: f64,
    pub noise: f64,
    pub mag_var_deg: f64,
    pub fuel_gal: Option<f64>,
    pub engine_running: bool,
    pub parking_brake: Option<bool>,
    pub record: bool,
    pub substep: f64,
    pub runways: Vec<Runway>,
    pub ils_runway: Option<Runway>,
    pub ils_gs_deg: Option<f64>,
}

impl Default for FakeOptions {
    fn default() -> Self {
        FakeOptions {
            aircraft: "c172".into(), ap_available: None, ground_elev_ft: 0.0, seed: 0, wind_kt: 0.0,
            wind_from_deg: 0.0, turbulence_kt: 0.0, noise: 0.0, mag_var_deg: 0.0, fuel_gal: None,
            engine_running: false, parking_brake: None, record: false, substep: 0.01,
            runways: Vec::new(), ils_runway: None, ils_gs_deg: None,
        }
    }
}

/// Current control positions (Python's `cmd` dict).
#[derive(Debug, Clone)]
pub struct Cmd {
    pub elevator: f64,
    pub aileron: f64,
    pub rudder: f64,
    pub steering: f64,
    pub throttle: f64,
    pub bl: f64,
    pub br: f64,
    pub flaps: f64,
    pub trim: f64,
    pub mixture: f64,
    pub gear: bool,
    pub parking: bool,
}

pub struct FakeSim {
    pub ac: Aircraft,
    pub ph: Physics,
    pub cmd: Cmd,
    pub lat: f64,
    pub lon: f64,
    /// Heading, rad.
    pub psi: f64,
    pub theta: f64,
    pub q: f64,
    pub phi: f64,
    pub p: f64,
    pub r: f64,
    pub u: f64,
    pub vz: f64,
    pub hgt: f64,
    pub t: f64,
    pub crashed: bool,
    pub paused: bool,
    pub sim_rate: f64,
    pub fuel: f64,
    pub engine_running: bool,
    pub rpm: f64,
    pub flaps: f64,
    pub gear_pos: f64,
    /// Switch states (bool) and unknown SimVars written as `VAR:<NAME>` (number).
    pub flags: Map<String, Value>,
    pub events_log: Vec<(f64, String, Option<i64>)>,
    /// Weather overrides: "wind_kt", "wind_from", "turb_kt", "vis_m", "precip", "temp_c", "qnh".
    pub wx: Map<String, Value>,
    pub trace: Option<Vec<State>>,

    pub ap_master: bool,
    pub ap_hdg: bool,
    pub ap_alt: bool,
    pub ap_vs: bool,
    pub ap_nav: bool,
    pub ap_apr: bool,
    pub ap_spd: bool,
    pub ap_hdg_target: f64,
    pub ap_alt_target: f64,
    pub ap_vs_target: f64,
    pub ap_spd_target: f64,

    pub waypoints: Vec<(f64, f64)>,
    pub paved: Vec<(f64, f64, f64, f64, f64)>,
    pub ils_runway: Option<Runway>,
    pub ils_gs_deg: f64,

    wp_i: usize,
    leg_from: (f64, f64),
    hdg_set: bool,
    alt_set: bool,
    vs_set: bool,
    pit_vs: f64,
    ap_ie: f64,
    at_i: f64,
    pw: f64,
    start_left: f64,
    stall_dir: f64,
    w: f64,
    k_gear: f64,
    c_gear: f64,
    a0: f64,
    k_flap: f64,
    rng: Rng,
    nrng: Rng,
    noise: f64,
    substep: f64,
    turb: f64,
    wind_mean: [f64; 3],
    gust: [f64; 3],
    mag_var: f64,
    elev_m: f64,
    ground_elev_ft: f64,
    ve: f64,
    vn: f64,
}

fn clip(x: f64, lo: f64, hi: f64) -> f64 {
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

fn wind_vec(speed: f64, from_deg: f64) -> [f64; 3] {
    let a = from_deg.to_radians();
    [-speed * a.sin(), -speed * a.cos(), 0.0]
}

fn sigma(alt_m: f64) -> f64 {
    f64::max(0.05, (1.0 - 2.25577e-5 * alt_m).powf(4.2559))
}

impl FakeSim {
    /// # Panics
    /// On an unknown preset name (Python raises `KeyError`).
    pub fn new(lat: f64, lon: f64, heading_true: f64, o: FakeOptions) -> FakeSim {
        let (ac, mut ph) = match o.aircraft {
            Model::Preset(name) => (
                preset_aircraft(&name).unwrap_or_else(|| panic!("unknown preset {name}")),
                preset_physics(&name).expect("preset physics"),
            ),
            Model::Profile(ac) => {
                let base = ac.extra.get("fake_preset").and_then(Value::as_str).unwrap_or("c172");
                let mut ph = preset_physics(base).unwrap_or_else(|| panic!("unknown preset {base}"));
                if let Some(Value::Object(m)) = ac.extra.get("fake_physics") {
                    for (k, v) in m {
                        ph.set(&phys_key(k), v);
                    }
                }
                (*ac, ph)
            }
        };
        if let Some(a) = o.ap_available {
            ph.ap_available = a;
        }
        let w = ph.mass * G;
        let k_gear = w / REST_COMPRESSION;
        // trim point: level flight at v_trim, clean
        let v = ph.v_trim_kt * KT;
        let cl = w / (0.5 * RHO0 * v * v * ph.s);
        let mut wx = Map::new();
        wx.insert("wind_kt".into(), json!(o.wind_kt));
        wx.insert("wind_from".into(), json!(o.wind_from_deg));
        wx.insert("turb_kt".into(), json!(o.turbulence_kt));
        let mut sim = FakeSim {
            c_gear: 0.48 * 2.0 * (k_gear * ph.mass).sqrt(),
            a0: (cl - ph.cl0) / ph.cla,
            k_flap: -0.85 * ph.dcl_flap / ph.cla,
            w,
            k_gear,
            rng: Rng::new(o.seed),
            nrng: Rng::new(o.seed + 7919),
            noise: o.noise,
            substep: o.substep,
            turb: o.turbulence_kt * KT,
            wx,
            wind_mean: wind_vec(o.wind_kt * KT, o.wind_from_deg),
            gust: [0.0; 3],
            mag_var: o.mag_var_deg,
            elev_m: o.ground_elev_ft * M_PER_FT,
            ground_elev_ft: o.ground_elev_ft,
            lat,
            lon,
            psi: heading_true.to_radians().rem_euclid(2.0 * PI),
            theta: 0.0,
            q: 0.0,
            phi: 0.0,
            p: 0.0,
            r: 0.0,
            u: 0.0,
            vz: 0.0,
            hgt: -REST_COMPRESSION,
            t: 0.0,
            crashed: false,
            paused: false,
            sim_rate: 1.0,
            fuel: o.fuel_gal.unwrap_or(ph.fuel_gal),
            engine_running: o.engine_running,
            rpm: if o.engine_running { 700.0 } else { 0.0 },
            pw: 0.0,
            start_left: 0.0,
            flaps: 0.0,
            gear_pos: 1.0,
            flags: Map::new(),
            cmd: Cmd {
                elevator: 0.0, aileron: 0.0, rudder: 0.0, steering: 0.0, throttle: 0.0, bl: 0.0,
                br: 0.0, flaps: 0.0, trim: 0.0, mixture: 1.0, gear: true,
                parking: o.parking_brake.unwrap_or(!o.engine_running),
            },
            events_log: Vec::new(),
            stall_dir: 1.0,
            ap_master: false, ap_hdg: false, ap_alt: false, ap_vs: false, ap_nav: false,
            ap_apr: false, ap_spd: false, ap_hdg_target: 0.0, ap_alt_target: 0.0,
            ap_vs_target: 0.0, ap_spd_target: 0.0, hdg_set: false, alt_set: false, vs_set: false,
            pit_vs: 0.0, ap_ie: 0.0, at_i: 0.0,
            waypoints: Vec::new(),
            wp_i: 0,
            leg_from: (lat, lon),
            ils_runway: o.ils_runway,
            ils_gs_deg: o.ils_gs_deg.unwrap_or(ac.glide_deg),
            paved: Vec::new(),
            trace: o.record.then(Vec::new),
            ve: 0.0,
            vn: 0.0,
            ac,
            ph,
        };
        for rw in &o.runways {
            sim.add_runway(rw);
        }
        sim
    }

    /// Python's `FakeSim.at_runway(..)` (`ils` is normally true).
    pub fn at_runway(rw: &Runway, along_m: f64, cross_m: f64, ils: bool, heading_offset: f64,
                     mut o: FakeOptions) -> FakeSim {
        let (mut lat, mut lon) = geo::offset(rw.threshold_lat, rw.threshold_lon, rw.heading_true, along_m);
        if cross_m != 0.0 {
            (lat, lon) = geo::offset(lat, lon, rw.heading_true + 90.0, cross_m);
        }
        o.ground_elev_ft = rw.elevation_ft;
        let mut sim = FakeSim::new(lat, lon, rw.heading_true + heading_offset, o);
        sim.add_runway(rw);
        if ils {
            sim.ils_runway = Some(rw.clone());
        }
        sim.settle_on_ground();
        sim
    }

    /// Python's `FakeSim.airborne(..)`. The engine is always running.
    pub fn airborne(lat: f64, lon: f64, alt_ft: f64, heading: f64, ias: f64, flaps: f64,
                    gear_down: Option<bool>, mut o: FakeOptions) -> FakeSim {
        o.engine_running = true;
        let ground = o.ground_elev_ft;
        let mut sim = FakeSim::new(lat, lon, heading, o);
        sim.engine_running = true;
        sim.rpm = 2200.0;
        sim.hgt = (alt_ft - ground) * M_PER_FT - REST_COMPRESSION;
        sim.flaps = flaps;
        sim.cmd.flaps = flaps;
        let gear = gear_down.unwrap_or(!sim.ac.retractable_gear || alt_ft - ground < 300.0);
        sim.cmd.gear = gear;
        sim.gear_pos = if gear { 1.0 } else { 0.0 };
        sim.cmd.parking = false;
        sim.trim_level(ias);
        sim
    }

    fn settle_on_ground(&mut self) {
        self.hgt = -REST_COMPRESSION;
        self.vz = 0.0;
        self.u = -self.wind_along();
    }

    fn trim_level(&mut self, ias_kt: f64) {
        let alt = self.elev_m + self.hgt + REST_COMPRESSION;
        let sig = sigma(alt);
        let v = ias_kt * KT / sig.sqrt();
        let qbar = 0.5 * (RHO0 * sigma(alt)) * v * v;
        let ph = &self.ph;
        let cl0 = ph.cl0 + ph.dcl_flap * self.flaps;
        let cl = self.w / (qbar * ph.s);
        let alpha = (cl - cl0) / ph.cla;
        self.theta = alpha;
        self.u = v;
        self.vz = 0.0;
        self.cmd.trim = clip((alpha - self.a0 - self.k_flap * self.flaps) / KT_TRIM, -1.0, 1.0);
        let cd = ph.cd0 + ph.dcd_flap * self.flaps + ph.cd_gear * self.gear_pos + ph.k_ind * cl * cl;
        let drag = qbar * ph.s * cd;
        let lapse = self.lapse(sig);
        let frac = if !ph.jet {
            drag * v.max(ph.vmin_prop) / (ph.eta * ph.power_w * lapse)
        } else {
            drag / (ph.thrust_n * (1.0 - 0.25 * v / 100.0) * lapse)
        };
        let thr = clip((frac - 0.04) / 0.96, 0.0, 1.0);
        self.pw = thr;
        self.cmd.throttle = thr;
        self.cmd.elevator = 0.0;
    }

    fn lapse(&self, sig: f64) -> f64 {
        clip(1.0 - self.ph.lapse_k * (1.0 - sig), 0.1, 1.0)
    }

    fn wind(&self) -> [f64; 3] {
        std::array::from_fn(|i| self.wind_mean[i] + self.gust[i])
    }

    fn wind_along(&self) -> f64 {
        let w = self.wind();
        w[0] * self.psi.sin() + w[1] * self.psi.cos()
    }

    /// Rectangle whose origin is the centre of its start edge (taxiways, aprons).
    pub fn add_paved_rect(&mut self, lat: f64, lon: f64, heading: f64, length_m: f64, width_m: f64) {
        self.paved.push((lat, lon, heading, length_m, width_m));
    }

    pub fn add_runway(&mut self, rw: &Runway) {
        self.add_paved_rect(rw.threshold_lat, rw.threshold_lon, rw.heading_true, rw.length_m, rw.width_m);
    }

    pub fn on_paved(&self) -> bool {
        self.paved.iter().any(|&(lat0, lon0, hd, ln, wd)| {
            let (al, cr) = geo::along_cross(lat0, lon0, hd, self.lat, self.lon);
            (-5.0..=ln + 5.0).contains(&al) && cr.abs() <= wd / 2.0
        })
    }

    /// `start` defaults to the present position.
    pub fn set_waypoints(&mut self, wps: &[Waypoint], start: Option<(f64, f64)>) {
        self.waypoints = wps.iter().map(|w| (w.lat, w.lon)).collect();
        self.wp_i = 0;
        self.leg_from = start.unwrap_or((self.lat, self.lon));
    }

    pub fn set_ils(&mut self, runway: Option<Runway>) {
        self.ils_runway = runway;
    }

    pub fn capabilities(&self) -> Capabilities {
        let ap = self.ph.ap_available;
        Capabilities {
            title: None,
            ap_available: ap,
            gps_nav: ap && self.ac.has_gps_ap,
            apr: ap && self.ac.has_gps_ap,
            autothrottle: ap && self.ac.has_autothrottle,
            engines: self.ac.engines,
            multi_engine: None,
            retractable_gear: self.ac.retractable_gear,
            fms_like: None,
        }
    }

    pub fn read_weather_vars(&self) -> WeatherReadout {
        let w = |k: &str, d: f64| self.wx.get(k).and_then(Value::as_f64).unwrap_or(d);
        let qnh = w("qnh", 1013.25);
        let values = [
            w("wind_from", 0.0), w("wind_kt", 0.0), w("vis_m", 20000.0), w("precip", 2.0),
            w("temp_c", 15.0), qnh, qnh, qnh, 0.0,
        ];
        let mut out: WeatherReadout =
            WEATHER_VARS.iter().zip(values).map(|((n, _), v)| (n.to_string(), json!(v))).collect();
        out.insert("TURBULENCE KT".into(), json!(w("turb_kt", 0.0)));
        out.insert("GUST KT".into(), json!(w("gust_kt", 0.0)));
        out
    }

    fn alt_ft(&self) -> f64 {
        self.ground_elev_ft + f64::max(0.0, self.hgt + REST_COMPRESSION) / M_PER_FT
    }

    // ------------------------------------------------------------------ events
    fn do_event(&mut self, name: &str, value: Option<i64>) {
        let n = name.to_uppercase();
        let n = n.as_str();
        self.events_log.push((self.t, n.to_string(), value));
        if n.starts_with("AP_") || n == "HEADING_BUG_SET" {
            self.ap_event(n, value);
            return;
        }
        let truthy = value.is_some_and(|v| v != 0);
        match n {
            "ENGINE_AUTO_START" => {
                self.flags.insert("MASTER_BATTERY".into(), json!(true));
                if !self.engine_running && self.fuel > 0.0 {
                    self.start_left = self.ph.start_time;
                }
                return;
            }
            "ENGINE_AUTO_SHUTDOWN" => {
                self.engine_running = false;
                self.start_left = 0.0;
                return;
            }
            "PAUSE_SET" => return self.paused = truthy,
            "PAUSE_ON" => return self.paused = true,
            "PAUSE_OFF" => return self.paused = false,
            "PAUSE_TOGGLE" => return self.paused = !self.paused,
            _ => {}
        }
        let v16 = value.unwrap_or(0) as f64 / 16383.0;
        match n {
            "THROTTLE_FULL" => self.cmd.throttle = 1.0,
            "THROTTLE_CUT" => self.cmd.throttle = 0.0,
            "FLAPS_UP" => self.cmd.flaps = 0.0,
            "FLAPS_DOWN" => self.cmd.flaps = 1.0,
            "MIXTURE_RICH" => self.cmd.mixture = 1.0,
            "THROTTLE_SET" => self.cmd.throttle = clip(v16, 0.0, 1.0),
            "FLAPS_SET" => self.cmd.flaps = clip(v16, 0.0, 1.0),
            "FLAPS_INCR" | "FLAPS_DECR" => {
                let d = if n == "FLAPS_INCR" { 0.25 } else { -0.25 };
                self.cmd.flaps = clip(((self.cmd.flaps + d) * 4.0).round_ties_even() / 4.0, 0.0, 1.0);
            }
            "PARKING_BRAKES" => self.cmd.parking = !self.cmd.parking,
            "GEAR_UP" | "GEAR_DOWN" | "GEAR_TOGGLE" => {
                if self.ac.retractable_gear {
                    self.cmd.gear = if n == "GEAR_TOGGLE" { !self.cmd.gear } else { n == "GEAR_DOWN" };
                }
            }
            _ => self.flag_event(n, truthy),
        }
    }

    fn flag_event(&mut self, n: &str, truthy: bool) {
        let toggle = |f: &mut Map<String, Value>, b: &str| {
            let cur = f.get(b).is_some_and(|v| v.as_bool().unwrap_or(v.as_f64() != Some(0.0)));
            f.insert(b.into(), json!(!cur));
        };
        let f = &mut self.flags;
        if let Some(b) = n.strip_prefix("TOGGLE_") {
            toggle(f, b);
        } else if let Some(b) = n.strip_suffix("_TOGGLE") {
            toggle(f, b);
        } else if let Some(b) = n.strip_suffix("_ON") {
            f.insert(b.into(), json!(true));
        } else if let Some(b) = n.strip_suffix("_OFF") {
            f.insert(b.into(), json!(false));
        } else if let Some(b) = n.strip_suffix("_SET") {
            f.insert(b.into(), json!(truthy));
        } else {
            f.insert(n.into(), json!(true));
        }
    }

    fn ap_event(&mut self, n: &str, value: Option<i64>) {
        if !self.ph.ap_available {
            return;
        }
        let vs_now = (self.vz * FPM / 100.0).round_ties_even() * 100.0;
        let val = value.unwrap_or(0) as f64;
        // `_ON` forces on, `_OFF` forces off, anything else toggles.
        let switch = |cur: bool| n.ends_with("_ON") || (!n.ends_with("_OFF") && !cur);
        if matches!(n, "AP_MASTER" | "AP_ON" | "AP_OFF") {
            let new = if n == "AP_MASTER" { !self.ap_master } else { n == "AP_ON" };
            if new && !self.ap_master {
                self.pit_vs = vs_now;
                self.ap_ie = 0.0;
            }
            self.ap_master = new;
            if !new {
                self.ap_spd = false;
            }
        } else if n == "HEADING_BUG_SET" {
            self.targets(Some(val), None, None, None);
        } else if n.starts_with("AP_HDG_HOLD") {
            if switch(self.ap_hdg) {
                if !self.hdg_set {
                    self.ap_hdg_target = self.psi.to_degrees();
                }
                (self.ap_hdg, self.ap_nav, self.ap_apr) = (true, false, false);
            } else {
                self.ap_hdg = false;
            }
        } else if n.starts_with("AP_ALT_HOLD") {
            if switch(self.ap_alt) {
                if !self.alt_set {
                    self.ap_alt_target = self.alt_ft();
                }
                (self.ap_alt, self.ap_vs) = (true, false);
            } else {
                self.ap_alt = false;
                self.pit_vs = vs_now;
            }
        } else if n.starts_with("AP_VS_ON") || n == "AP_VS_OFF" || n == "AP_VS_HOLD" {
            if n.ends_with("_ON") || (n == "AP_VS_HOLD" && !self.ap_vs) {
                if !self.vs_set {
                    self.ap_vs_target = vs_now;
                }
                (self.ap_vs, self.ap_alt) = (true, false);
            } else {
                self.ap_vs = false;
                self.pit_vs = vs_now;
            }
        } else if n.starts_with("AP_NAV1_HOLD") {
            if !self.ac.has_gps_ap {
                return;
            }
            let on = switch(self.ap_nav);
            self.ap_nav = on;
            if on {
                (self.ap_hdg, self.ap_apr) = (false, false);
            }
        } else if n.starts_with("AP_APR_HOLD") {
            if !self.ac.has_gps_ap {
                return;
            }
            let on = switch(self.ap_apr);
            self.ap_apr = on;
            if on {
                (self.ap_hdg, self.ap_nav) = (false, false);
            }
        } else if n == "AP_ALT_VAR_SET_ENGLISH" {
            self.targets(None, Some(val), None, None);
        } else if n == "AP_VS_VAR_SET_ENGLISH" {
            self.targets(None, None, Some(val), None);
        } else if matches!(n, "AP_PANEL_SPEED_HOLD" | "AP_AIRSPEED_ON" | "AP_AIRSPEED_OFF") {
            if self.ac.has_autothrottle {
                self.ap_spd = n != "AP_AIRSPEED_OFF" && (n == "AP_AIRSPEED_ON" || !self.ap_spd);
                self.at_i = self.cmd.throttle;
            }
        } else if n == "AP_SPD_VAR_SET" {
            self.targets(None, None, None, Some(val));
        }
    }

    fn targets(&mut self, heading: Option<f64>, altitude_ft: Option<f64>, vs_fpm: Option<f64>,
               speed_kt: Option<f64>) {
        if let Some(h) = heading {
            self.ap_hdg_target = h.rem_euclid(360.0);
            self.hdg_set = true;
        }
        if let Some(a) = altitude_ft {
            self.ap_alt_target = a;
            self.alt_set = true;
        }
        if let Some(v) = vs_fpm {
            self.ap_vs_target = v;
            self.vs_set = true;
        }
        if let Some(s) = speed_kt {
            self.ap_spd_target = s;
        }
    }

    // ------------------------------------------------------------------ nav
    /// (loc_valid, loc_err, gs_valid, gs_err, dme_m)
    fn ils(&self) -> (bool, f64, bool, f64, f64) {
        let Some(rw) = &self.ils_runway else { return (false, 0.0, false, 0.0, 0.0) };
        let mut far = (rw.far_lat, rw.far_lon);
        if far == (0.0, 0.0) {
            far = geo::offset(rw.threshold_lat, rw.threshold_lon, rw.heading_true, rw.length_m);
        }
        let (al, cr) = geo::along_cross(far.0, far.1, rw.heading_true, self.lat, self.lon);
        let back = -al;
        let dme = al.hypot(cr);
        if back <= 1.0 {
            return (false, 0.0, false, 0.0, dme);
        }
        let err = cr.atan2(back).to_degrees();
        let loc_valid = err.abs() <= 35.0 && dme < 45000.0;
        let (mut gs_valid, mut gs_err) = (false, 0.0);
        if loc_valid {
            let (al_t, cr_t) = geo::along_cross(rw.threshold_lat, rw.threshold_lon, rw.heading_true,
                                                self.lat, self.lon);
            let dist = (al_t - 300.0).hypot(cr_t);
            if al_t < 300.0 && dist > 20.0 {
                let height_m = (self.alt_ft() - rw.elevation_ft) * M_PER_FT;
                let ang = height_m.atan2(dist).to_degrees();
                gs_err = ang - self.ils_gs_deg;
                gs_valid = ang < 3.0 * self.ils_gs_deg + 5.0 && dist < 30000.0;
            }
        }
        (loc_valid, err, gs_valid, gs_err, dme)
    }

    /// (bearing, dist, xtk, course) for the current leg; advances waypoints.
    fn gps(&mut self) -> (f64, f64, f64, f64) {
        if self.waypoints.is_empty() {
            return (0.0, 0.0, 0.0, 0.0);
        }
        loop {
            let wl = self.waypoints[self.wp_i];
            let from = self.leg_from;
            let dist = geo::distance_m(self.lat, self.lon, wl.0, wl.1);
            let course = geo::bearing_deg(from.0, from.1, wl.0, wl.1);
            let (al, cr) = geo::along_cross(from.0, from.1, course, self.lat, self.lon);
            let leg_len = geo::distance_m(from.0, from.1, wl.0, wl.1);
            let reached = dist < 300.0 || (al > leg_len && leg_len > 600.0);
            if reached && self.wp_i < self.waypoints.len() - 1 {
                self.leg_from = wl;
                self.wp_i += 1;
                continue;
            }
            let brg = geo::bearing_deg(self.lat, self.lon, wl.0, wl.1);
            return (brg, dist, cr, course);
        }
    }

    // ------------------------------------------------------------------ autopilot
    fn track_deg(&self) -> f64 {
        if self.hgt < 0.0 {
            return self.psi.to_degrees().rem_euclid(360.0);
        }
        let w = self.wind();
        let ve = self.u * self.psi.sin() + w[0];
        let vn = self.u * self.psi.cos() + w[1];
        ve.atan2(vn).to_degrees().rem_euclid(360.0)
    }

    /// (aileron, elevator), or `None` when the autopilot drops out.
    fn autopilot(&mut self, h: f64, sig: f64) -> Option<(f64, f64)> {
        let agl_ft = f64::max(0.0, self.hgt + REST_COMPRESSION) / M_PER_FT;
        if self.hgt < 0.0 || (self.ap_apr && agl_ft < 25.0) {
            self.ap_master = false;
            return None;
        }
        let v = f64::max(f64::max(self.u, 0.0).hypot(self.vz), 20.0);
        let hdg = self.psi.to_degrees().rem_euclid(360.0);
        let bank = self.phi.to_degrees();
        let max_bank = self.ac.max_bank_deg;
        let (loc_valid, loc_err, gs_valid, gs_err, _) =
            if self.ap_apr { self.ils() } else { (false, 0.0, false, 0.0, 0.0) };
        let mut err = None;
        if self.ap_apr && loc_valid {
            let rw = self.ils_runway.as_ref().expect("localiser implies a runway");
            let des = rw.heading_true - clip(4.0 * loc_err, -25.0, 25.0);
            err = Some(geo::wrap180(des - self.track_deg()));
        } else if (self.ap_nav || self.ap_apr) && !self.waypoints.is_empty() {
            let (_, _, xtk, course) = self.gps();
            let des = course - clip(xtk / 30.0, -30.0, 30.0);
            err = Some(geo::wrap180(des - self.track_deg()));
        } else if self.ap_hdg {
            err = Some(geo::wrap180(self.ap_hdg_target - hdg));
        }
        let bank_cmd = err.map_or(0.0, |e| clip(1.2 * e, -max_bank, max_bank));
        let p_des = clip(1.8 * (bank_cmd - bank), -20.0, 20.0);
        let auth = clip(v / (0.6 * self.ph.vref), 0.15, 1.5);
        let ail = clip((p_des + 0.15 * bank) / (self.ph.roll_dps * auth), -1.0, 1.0);

        let alt_ft = self.alt_ft();
        let mut vs_cmd = if self.ap_apr && gs_valid {
            let gs_kt = v / KT;
            let nominal = -gs_kt * 101.27 * self.ils_gs_deg.to_radians().tan();
            clip(nominal - 500.0 * gs_err, -1000.0, 300.0)
        } else if self.ap_alt {
            clip(4.0 * (self.ap_alt_target - alt_ft), self.ph.ap_vs_down, self.ph.ap_vs_up)
        } else if self.ap_vs {
            self.ap_vs_target
        } else {
            self.pit_vs
        };
        let ias = v * sig.sqrt() / KT;
        if ias < 1.2 * self.ac.v_stall_clean * (1.0 - 0.15 * self.flaps) && vs_cmd > 0.0 {
            vs_cmd = 0.0;
        }
        let gamma_cmd = vs_cmd / FPM / v;
        let gamma = self.vz / v;
        let e = gamma_cmd - gamma;
        self.ap_ie = clip(self.ap_ie + 0.5 * e * h, -0.6, 0.6);
        let elev = clip(2.2 * e + self.ap_ie - 0.25 * self.q, -1.0, 1.0);
        Some((ail, elev))
    }

    // ------------------------------------------------------------------ physics step
    fn step(&mut self, h: f64) {
        self.t += h;
        if self.crashed {
            return;
        }
        // gusts
        if self.turb > 0.0 {
            let tau = 3.0;
            let amp = self.turb * (2.0 / tau * h).sqrt();
            let nz = [self.rng.normal(), self.rng.normal(), self.rng.normal() * 0.5];
            let old = self.gust;
            for i in 0..3 {
                self.gust[i] += -self.gust[i] / tau * h + amp * nz[i];
            }
            if self.hgt >= 0.0 {
                self.u -= (self.gust[0] - old[0]) * self.psi.sin() + (self.gust[1] - old[1]) * self.psi.cos();
            }
        }
        // engine
        let mixture_ok = self.cmd.mixture > 0.05;
        if self.start_left > 0.0 {
            self.start_left -= h;
            self.rpm += (700.0 - self.rpm) * f64::min(1.0, h * 1.5);
            if self.start_left <= 0.0 && mixture_ok && self.fuel > 0.0 {
                self.engine_running = true;
            }
        }
        if self.engine_running && (!mixture_ok || self.fuel <= 0.0) {
            self.engine_running = false;
        }
        // flaps / gear
        let df = FLAP_RATE * h;
        self.flaps += clip(self.cmd.flaps - self.flaps, -df, df);
        if self.ac.retractable_gear {
            let dg = GEAR_RATE * h;
            self.gear_pos += clip(if self.cmd.gear { 1.0 } else { 0.0 } - self.gear_pos, -dg, dg);
        }
        // alt/atmosphere
        let alt_m = self.elev_m + f64::max(0.0, self.hgt + REST_COMPRESSION);
        let sig = sigma(alt_m);
        let rho = RHO0 * sig;
        // autopilot / controls
        let (mut ail, mut elev, rud) = (self.cmd.aileron, self.cmd.elevator, self.cmd.rudder);
        if self.ap_master && self.ph.ap_available {
            if let Some((a, e)) = self.autopilot(h, sig) {
                (ail, elev) = (a, e);
            }
        }
        let mut thr_lever = self.cmd.throttle;
        if self.ap_master && self.ap_spd && self.ac.has_autothrottle {
            let ias = f64::max(self.u, 0.0) * sig.sqrt() / KT;
            let e = self.ap_spd_target - ias;
            self.at_i = clip(self.at_i + 0.004 * e * h * 10.0, 0.0, 1.0);
            thr_lever = clip(self.at_i + 0.02 * e, 0.0, 1.0);
            self.cmd.throttle = thr_lever;
        }
        let frac;
        if self.engine_running {
            self.pw += (thr_lever - self.pw) * f64::min(1.0, h / self.ph.spool_tau);
            self.rpm += ((700.0 + 2000.0 * self.pw) - self.rpm) * f64::min(1.0, h * 2.0);
            frac = 0.04 + 0.96 * self.pw;
            let burn = self.ph.burn_idle + (self.ph.burn_max - self.ph.burn_idle) * self.pw;
            self.fuel = f64::max(0.0, self.fuel - burn * h / 3600.0);
        } else {
            self.pw += (0.0 - self.pw) * f64::min(1.0, h / self.ph.spool_tau);
            frac = 0.0;
            if self.start_left <= 0.0 {
                self.rpm += (0.0 - self.rpm) * f64::min(1.0, h * 1.0);
            }
        }
        // aerodynamics
        let ph = &self.ph;
        let ua = f64::max(self.u, 0.0);
        let vz_rel = self.vz - self.gust[2];
        let v = ua.hypot(vz_rel);
        let gamma = vz_rel.atan2(f64::max(ua, 1.0));
        let alpha = self.theta - gamma;
        let qbar = 0.5 * rho * v * v;
        let flap = self.flaps;
        let cl0 = ph.cl0 + ph.dcl_flap * flap;
        let clmax = ph.clmax0 + ph.dclmax_flap * flap;
        let a_s = (clmax - cl0) / ph.cla;
        let mut cl = if alpha <= a_s {
            f64::max(cl0 + ph.cla * alpha, -0.9)
        } else {
            f64::max(clmax - 6.0 * (alpha - a_s), 0.55 * clmax)
        };
        let hw = f64::max(self.hgt, 0.0) + 1.2;
        let ge = (-hw / 2.5).exp();
        cl *= 1.0 + 0.10 * ge;
        let cd = ph.cd0 + ph.dcd_flap * flap + ph.cd_gear * self.gear_pos + ph.k_ind * (1.0 - 0.4 * ge) * cl * cl;
        let lift = qbar * ph.s * cl;
        let drag = qbar * ph.s * cd;
        let lv = lift * clip(self.phi, -1.4, 1.4).cos();
        let lapse = self.lapse(sig);
        let thrust = if !self.engine_running {
            0.0
        } else if !ph.jet {
            ph.eta * ph.power_w * frac * lapse / f64::max(v, ph.vmin_prop)
        } else {
            ph.thrust_n * frac * lapse * f64::max(0.3, 1.0 - 0.25 * v / 100.0)
        };
        let (cg, sg) = (gamma.cos(), gamma.sin());
        let (ct, st) = (self.theta.cos(), self.theta.sin());
        let fx = thrust * ct - drag * cg - lv * sg;
        let mut fz = thrust * st - drag * sg + lv * cg - self.w;
        let contact = self.hgt < 0.0;
        let mut normal = 0.0;
        if contact {
            normal = f64::max(0.0, self.k_gear * (-self.hgt) + self.c_gear * (-self.vz));
            fz += normal;
        }
        let mass = ph.mass;
        let a_u = fx / mass;
        let a_z = fz / mass;
        let vz_before = self.vz;
        let w = self.wind();
        let w_a = w[0] * self.psi.sin() + w[1] * self.psi.cos();
        if contact {
            let paved = self.on_paved();
            let mu_r = if paved { PAVED_MU_ROLL } else { GRASS_MU_ROLL };
            let mu_b = if paved { 0.6 } else { 0.35 };
            let brake = if self.cmd.parking { 1.0 } else { 0.5 * (self.cmd.bl + self.cmd.br) };
            let mut gs_t = self.u + w_a + a_u * h;
            let dv = (mu_r + mu_b * brake) * normal / mass * h;
            if gs_t.abs() <= dv {
                gs_t = 0.0;
            } else {
                gs_t -= dv.copysign(gs_t);
            }
            self.u = gs_t - w_a;
        } else {
            self.u += a_u * h;
        }
        self.vz += a_z * h;
        let prev_hgt = self.hgt;
        self.hgt += self.vz * h;
        // touchdown / crash
        if prev_hgt >= 0.0 && self.hgt < 0.0 {
            let sink = -vz_before * FPM;
            if sink > 600.0
                || self.phi.to_degrees().abs() > 30.0
                || self.theta.to_degrees() < -6.0
                || (self.ac.retractable_gear && self.gear_pos < 0.9)
            {
                return self.crash();
            }
        }
        if self.hgt < -0.8 {
            return self.crash();
        }
        let contact = self.hgt < 0.0;
        // pitch
        let s = clip(v / self.ph.vref, 0.1, 2.5);
        let a_eq = self.a0 + KE * elev + KT_TRIM * self.cmd.trim + self.k_flap * flap;
        let mut qd = KA * s * s * (a_eq - alpha) - KQ * s * self.q;
        if alpha > a_s {
            qd -= 5.0 * (alpha - a_s);
        }
        if contact && self.theta > 0.0 {
            qd -= 0.25;
        }
        self.theta += self.q * h;
        self.q += qd * h;
        if contact {
            let tail = self.ph.tail_deg.to_radians();
            if self.theta < 0.0 {
                (self.theta, self.q) = (0.0, f64::max(self.q, 0.0));
            } else if self.theta > tail {
                (self.theta, self.q) = (tail, f64::min(self.q, 0.0));
            }
        }
        // roll / yaw
        if contact {
            self.phi *= (-6.0 * h).exp();
            self.p = -6.0 * self.phi;
            let gs = self.u + w_a;
            let nose = clip(1.0 - self.theta.to_degrees() / 3.0, 0.0, 1.0);
            let eff = 1.0 / (1.0 + (gs.abs() / 12.0).powi(2));
            let delta = (25.0f64.to_radians() * self.cmd.steering + 8.0f64.to_radians() * rud) * nose * eff;
            let mut r_t = gs * delta.tan() / self.ph.wheelbase;
            r_t += 12.0f64.to_radians() * rud * clip((v / 30.0).powi(2), 0.0, 1.5);
            r_t += (self.cmd.br - self.cmd.bl) * 15.0f64.to_radians() * f64::min(1.0, gs.abs() / 3.0);
            if gs > 1.0 {
                let prop = if self.ph.power_w > 0.0 && !self.ph.jet { 1.0 } else { 0.0 };
                r_t -= 1.5f64.to_radians() * self.pw * clip(1.0 - gs / 25.0, 0.0, 1.0) * prop;
            }
            self.r += (r_t - self.r) * f64::min(1.0, h / 0.25);
        } else {
            let auth = clip(v / (0.6 * self.ph.vref), 0.15, 1.5);
            let mut p_cmd = self.ph.roll_dps.to_radians() * ail * auth - 0.15 * self.phi + 8.0f64.to_radians() * rud;
            if alpha > a_s {
                p_cmd += 20.0f64.to_radians() * clip((alpha - a_s) / 0.05, 0.0, 1.0) * self.stall_dir;
            } else {
                self.stall_dir = if self.rng.random() < 0.5 { 1.0 } else { -1.0 };
            }
            self.p += (p_cmd - self.p) * f64::min(1.0, h / 0.4);
            self.phi = clip(self.phi + self.p * h, -1.4, 1.4);
            self.r = G * self.phi.tan() / f64::max(v, 15.0) + 3.0f64.to_radians() * rud - 0.05 * self.p;
        }
        self.psi = (self.psi + self.r * h).rem_euclid(2.0 * PI);
        // position
        let (ve, vn) = if contact {
            let gs = self.u + w_a;
            (gs * self.psi.sin(), gs * self.psi.cos())
        } else {
            (self.u * self.psi.sin() + w[0], self.u * self.psi.cos() + w[1])
        };
        self.lat += (vn * h / geo::R_EARTH_M).to_degrees();
        self.lon += (ve * h / (geo::R_EARTH_M * self.lat.to_radians().cos())).to_degrees();
        (self.ve, self.vn) = (ve, vn);
    }

    fn crash(&mut self) {
        self.crashed = true;
        self.engine_running = false;
        (self.u, self.vz, self.q, self.p, self.r) = (0.0, 0.0, 0.0, 0.0, 0.0);
        self.hgt = clip(self.hgt, -REST_COMPRESSION, 0.0);
        (self.ve, self.vn) = (0.0, 0.0);
    }

    // ------------------------------------------------------------------ state
    fn make_state(&mut self, noisy: bool) -> State {
        let agl_ft = f64::max(0.0, self.hgt + REST_COMPRESSION) / M_PER_FT;
        let sig = sigma(self.elev_m + f64::max(0.0, self.hgt + REST_COMPRESSION));
        let v = f64::max(self.u, 0.0).hypot(self.vz - self.gust[2]);
        let contact = self.hgt <= 0.0;
        let gs = self.ve.hypot(self.vn) / KT;
        let heading_true = self.psi.to_degrees().rem_euclid(360.0);
        let (brg, dist, xtk, _) = self.gps();
        let (lv, le, gv, ge, dme) = self.ils();
        let raw = json!({
            "trim": self.cmd.trim, "flags": self.flags, "parking_brake": self.cmd.parking,
            "ap_spd": self.ap_spd, "ap_spd_target": self.ap_spd_target, "gear_pos": self.gear_pos,
            "wind": self.wind(),
        });
        let mut s = State {
            t: self.t,
            lat: self.lat,
            lon: self.lon,
            alt_msl_ft: self.ground_elev_ft + agl_ft,
            alt_agl_ft: agl_ft,
            ias_kt: v * sig.sqrt() / KT,
            gs_kt: gs,
            vs_fpm: self.vz * FPM,
            pitch_deg: self.theta.to_degrees(),
            bank_deg: self.phi.to_degrees(),
            heading_true,
            heading_mag: (heading_true - self.mag_var).rem_euclid(360.0),
            track_true: if gs > 0.5 { self.ve.atan2(self.vn).to_degrees().rem_euclid(360.0) } else { heading_true },
            p_rate: self.p.to_degrees(),
            q_rate: self.q.to_degrees(),
            r_rate: self.r.to_degrees(),
            on_ground: contact,
            gear_down: self.gear_pos > 0.5,
            flaps: self.flaps,
            throttle: self.cmd.throttle,
            engine_running: self.engine_running,
            rpm: self.rpm,
            fuel_gal: self.fuel,
            crashed: self.crashed,
            paused: self.paused,
            sim_rate: self.sim_rate,
            ap_master: self.ap_master,
            ap_hdg: self.ap_hdg,
            ap_alt: self.ap_alt,
            ap_vs: self.ap_vs,
            ap_nav: self.ap_nav,
            ap_apr: self.ap_apr,
            ap_alt_target_ft: self.ap_alt_target,
            ap_vs_target_fpm: self.ap_vs_target,
            ap_hdg_target: self.ap_hdg_target,
            gps_wp_bearing: brg,
            gps_wp_dist_m: dist,
            gps_xtk_m: xtk,
            nav_loc_valid: lv,
            nav_loc_err_deg: le,
            nav_gs_valid: gv,
            nav_gs_err_deg: ge,
            nav_dme_m: dme,
            surface_is_runway: contact && self.on_paved(),
            com1_mhz: 118.0,
            raw: match raw {
                Value::Object(m) => m,
                _ => Map::new(),
            },
            ..State::default()
        };
        if noisy && self.noise > 0.0 {
            let n = self.noise;
            let g = &mut self.nrng;
            s.ias_kt = f64::max(0.0, s.ias_kt + g.normal() * 0.3 * n);
            s.gs_kt = f64::max(0.0, s.gs_kt + g.normal() * 0.3 * n);
            s.pitch_deg += g.normal() * 0.1 * n;
            s.bank_deg += g.normal() * 0.1 * n;
            s.heading_true = (s.heading_true + g.normal() * 0.2 * n).rem_euclid(360.0);
            s.heading_mag = (s.heading_true - self.mag_var).rem_euclid(360.0);
            s.vs_fpm += g.normal() * 15.0 * n;
            s.alt_msl_ft += g.normal() * 1.5 * n;
            if !contact {
                s.alt_agl_ft = f64::max(0.0, s.alt_agl_ft + g.normal() * 1.5 * n);
            }
            s.gps_xtk_m += g.normal() * 1.0 * n;
        }
        s
    }
}

impl Sim for FakeSim {
    fn connect(&mut self) -> SimResult<()> {
        Ok(())
    }

    fn close(&mut self) -> SimResult<()> {
        Ok(())
    }

    fn set_sim_rate(&mut self, rate: f64) -> SimResult<()> {
        self.sim_rate = clip(rate, 0.25, 16.0);
        Ok(())
    }

    fn apply(&mut self, c: &Controls) -> SimResult<()> {
        let m = &mut self.cmd;
        let set = |to: &mut f64, v: Option<f64>, lo: f64| {
            if let Some(v) = v {
                *to = clip(v, lo, 1.0);
            }
        };
        set(&mut m.elevator, c.elevator, -1.0);
        set(&mut m.aileron, c.aileron, -1.0);
        set(&mut m.rudder, c.rudder, -1.0);
        set(&mut m.steering, c.steering, -1.0);
        set(&mut m.throttle, c.throttle, 0.0);
        set(&mut m.bl, c.brake_left, 0.0);
        set(&mut m.br, c.brake_right, 0.0);
        set(&mut m.flaps, c.flaps, 0.0);
        set(&mut m.trim, c.trim, -1.0);
        set(&mut m.mixture, c.mixture, 0.0);
        if let Some(g) = c.gear.filter(|_| self.ac.retractable_gear) {
            m.gear = g;
        }
        if let Some(p) = c.parking_brake {
            m.parking = p;
        }
        Ok(())
    }

    fn set_ap_targets(&mut self, heading: Option<f64>, altitude_ft: Option<f64>, vs_fpm: Option<f64>,
                      speed_kt: Option<f64>) -> SimResult<()> {
        self.targets(heading, altitude_ft, vs_fpm, speed_kt);
        Ok(())
    }

    fn set_var(&mut self, name: &str, value: f64, _unit: &str) -> SimResult<()> {
        let n = name.to_uppercase();
        if n.starts_with("AUTOPILOT ALTITUDE LOCK VAR") {
            self.targets(None, Some(value), None, None);
        } else if n.starts_with("AUTOPILOT HEADING LOCK DIR") {
            self.targets(Some(value), None, None, None);
        } else if n.starts_with("AUTOPILOT VERTICAL HOLD VAR") {
            self.targets(None, None, Some(value), None);
        } else if n.starts_with("AUTOPILOT AIRSPEED HOLD VAR") {
            self.targets(None, None, None, Some(value));
        } else if n.starts_with("GENERAL ENG THROTTLE LEVER POSITION") {
            self.cmd.throttle = clip(value / 100.0, 0.0, 1.0);
        } else if n.starts_with("FLAPS HANDLE PERCENT") {
            self.cmd.flaps = clip(value / 100.0, 0.0, 1.0);
        } else {
            self.flags.insert(format!("VAR:{n}"), json!(value));
        }
        Ok(())
    }

    fn event(&mut self, name: &str, value: Option<i64>) -> SimResult<()> {
        self.do_event(name, value);
        Ok(())
    }

    fn tick(&mut self, dt: f64) -> SimResult<()> {
        if self.paused {
            return Ok(());
        }
        let total = dt * self.sim_rate;
        let n = f64::max(1.0, (total / self.substep - 1e-9).ceil()) as usize;
        let h = total / n as f64;
        for _ in 0..n {
            self.step(h);
        }
        if self.trace.is_some() {
            let s = self.make_state(false);
            if let Some(t) = &mut self.trace {
                t.push(s);
            }
        }
        Ok(())
    }

    fn read(&mut self) -> SimResult<State> {
        let noisy = self.noise > 0.0;
        Ok(self.make_state(noisy))
    }
}
