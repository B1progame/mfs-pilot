//! En-route controller: climb, cruise and descent along a waypoint list
//! (port of `mfs_pilot/ctrl/enroute.py`).
//!
//! `Ap` mode: the aircraft's own autopilot flies (HDG bug steered along our great-circle legs, VS
//! then ALT hold, our own throttle). The readbacks are monitored and on a persistent mismatch the
//! controller switches itself to `Hand`. `Hand` mode: we fly the aircraft. The last waypoint is the
//! fix handed to the approach controller.

use crate::ctrl::common::{
    ap_off, bank_for_track, extra_f64, ias_floor, intercept_track, put, to_f64, track_for_state, truthy, turn_lead_m,
    AttitudeHold, SpeedPitch, SpeedThrottle, Status, VsPitch, NM,
};
use crate::geo;
use crate::pid::{clamp, lerp_table, slew};
use crate::types::{Aircraft, Controls, Sim, SimResult, State, Waypoint};

const CLIMB_VS_TABLE: [(f64, f64); 5] = [(60.0, 400.0), (80.0, 550.0), (120.0, 1000.0), (190.0, 1700.0), (260.0, 2500.0)];

pub fn climb_vs_for(ac: &Aircraft) -> f64 {
    extra_f64(ac, "climb_vs_fpm", lerp_table(ac.v_climb, &CLIMB_VS_TABLE).unwrap_or(400.0))
}

pub fn max_descent_for(ac: &Aircraft) -> f64 {
    let by_speed = if ac.v_cruise < 150.0 {
        700.0
    } else if ac.v_cruise < 260.0 {
        1500.0
    } else {
        2000.0
    };
    extra_f64(ac, "max_descent_fpm", by_speed)
}

/// Speed at the approach fix: comfortably below flap speed, above approach speed.
pub fn arrival_speed(ac: &Aircraft) -> f64 {
    clamp(1.3 * ac.v_app, ac.v_app + 15.0, ac.v_flap_extend - 5.0)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Auto,
    Ap,
    Hand,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightPhase {
    Climb,
    Cruise,
    Descent,
}

impl FlightPhase {
    pub fn as_str(self) -> &'static str {
        match self {
            FlightPhase::Climb => "climb",
            FlightPhase::Cruise => "cruise",
            FlightPhase::Descent => "descent",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Sub {
    SpdPitch,
    VsPitch,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum VMode {
    Vs,
    Alt,
}

#[derive(Debug, Clone, Copy)]
pub struct Options {
    pub mode: Mode,
    /// Python's `sim is not None`; without a sim the aircraft is hand-flown.
    pub has_sim: bool,
    /// Python reads this from `sim.capabilities()`.
    pub ap_available: bool,
    pub end_alt_ft: Option<f64>,
    pub dest_elev_ft: f64,
    pub capture_nm: f64,
}

impl Default for Options {
    fn default() -> Self {
        Options { mode: Mode::Auto, has_sim: true, ap_available: true, end_alt_ft: None, dest_elev_ft: 0.0, capture_nm: 1.0 }
    }
}

// indices into the engagement / monitoring arrays
const MASTER: usize = 0;
const HDG: usize = 1;
const VERT: usize = 2;
const BAD_XTK: usize = 0;
const BAD_ALT: usize = 1;
const BAD_VS: usize = 2;

pub struct Enroute {
    ac: Aircraft,
    wps: Vec<Waypoint>,
    pub cruise_alt: f64,
    pub end_alt: f64,
    capture_m: f64,
    pub idx: usize,
    pub leg_from: Option<(f64, f64)>,
    pub phase: FlightPhase,
    climb_vs: Option<f64>,
    pub done: bool,
    pub status: Status,
    /// `Ap` or `Hand`.
    pub mode: Mode,
    pub ap_fail_reason: Option<String>,
    att: AttitudeHold,
    vs_pitch: VsPitch,
    spd_pitch: SpeedPitch,
    thr: SpeedThrottle,
    hand_sub: Option<Sub>,
    pitch_cmd: f64,
    wca: f64,
    /// Terrain: never aim below this far from the arrival.
    pub floor_ft: f64,
    planned: Option<(f64, f64)>,
    first: bool,
    flaps_cmd: Option<f64>,
    // autopilot bookkeeping
    ap_attempts: [u32; 3],
    ap_last_try: [f64; 3],
    ap_settled_at: Option<f64>,
    ap_hdg_sent: Option<f64>,
    ap_hdg_t: f64,
    ap_vs_sent: Option<f64>,
    ap_alt_sent: Option<f64>,
    ap_vs_t: f64,
    ap_fails: u32,
    ap_retry_at: Option<f64>,
    away_t: f64,
    retrim: bool,
    levelled: bool,
    bad: [f64; 3],
    vs_cmd_smooth: Option<f64>,
}

impl Enroute {
    pub fn new(aircraft: &Aircraft, waypoints: &[Waypoint], cruise_alt_ft: f64, opts: Options) -> Self {
        let end_alt = opts
            .end_alt_ft
            .or_else(|| waypoints.last().and_then(|w| w.alt_ft))
            .unwrap_or(opts.dest_elev_ft + 2500.0);
        let hand = opts.mode == Mode::Hand || !opts.ap_available || !opts.has_sim;
        let mut status = Status::new();
        put(&mut status, "phase", "climb");
        Enroute {
            ac: aircraft.clone(),
            wps: waypoints.to_vec(),
            cruise_alt: cruise_alt_ft,
            end_alt,
            capture_m: opts.capture_nm * NM,
            idx: 0,
            leg_from: None,
            phase: FlightPhase::Climb,
            climb_vs: None,
            done: false,
            status,
            mode: if hand { Mode::Hand } else { Mode::Ap },
            ap_fail_reason: None,
            att: AttitudeHold::new(aircraft),
            vs_pitch: VsPitch::new(aircraft),
            spd_pitch: SpeedPitch::new(aircraft),
            thr: SpeedThrottle::new(aircraft),
            hand_sub: None,
            pitch_cmd: 0.0,
            wca: 0.0,
            floor_ft: 0.0,
            planned: None,
            first: true,
            flaps_cmd: None,
            ap_attempts: [0; 3],
            ap_last_try: [-99.0; 3],
            ap_settled_at: None,
            ap_hdg_sent: None,
            ap_hdg_t: -99.0,
            ap_vs_sent: None,
            ap_alt_sent: None,
            ap_vs_t: -99.0,
            ap_fails: 0,
            ap_retry_at: None,
            away_t: 0.0,
            retrim: false,
            levelled: false,
            bad: [0.0; 3],
            vs_cmd_smooth: None,
        }
    }

    fn mode_str(&self) -> &'static str {
        if self.mode == Mode::Ap {
            "ap"
        } else {
            "hand"
        }
    }

    // ---- navigation

    /// Cruise altitudes (ATC, flight plan) mean the altimeter; descent is planned in true altitude.
    fn alt(&self, st: &State) -> f64 {
        if self.phase != FlightPhase::Descent && st.alt_ind_ft != 0.0 {
            st.alt_ind_ft
        } else {
            st.alt_msl_ft
        }
    }

    /// Next waypoint of the flight plan loaded in the sim, if it plausibly leads to our goal.
    fn game_waypoint(&self, st: &State, togo_m: f64) -> Option<(f64, f64)> {
        if !st.raw.get("gps_plan").is_some_and(truthy) || togo_m <= 6.0 * NM {
            return None;
        }
        let coord = |key| st.raw.get(key).and_then(to_f64).filter(|&v| v != 0.0);
        let (lat, lon) = (coord("gps_wp_lat")?, coord("gps_wp_lon")?);
        let goal = self.wps.last()?;
        let near = geo::distance_m(st.lat, st.lon, lat, lon);
        if !(NM < near && near < 80.0 * NM) {
            return None;
        }
        let here = geo::distance_m(st.lat, st.lon, goal.lat, goal.lon);
        (geo::distance_m(lat, lon, goal.lat, goal.lon) < here + 3.0 * NM).then_some((lat, lon))
    }

    fn bank_limit(&self, st: &State) -> f64 {
        let lim = 0.8 * self.ac.max_bank_deg;
        if st.alt_agl_ft < 1000.0 {
            lim.min(15.0)
        } else {
            lim
        }
    }

    /// Advance waypoints; return (track_cmd, xtk_m, dist_to_go_m, dist_wp_m).
    fn nav(&mut self, st: &State) -> (f64, f64, f64, f64) {
        let n = self.wps.len();
        let (course, xtk, dist, wp_lat, wp_lon) = loop {
            let wp = &self.wps[self.idx];
            let dist = geo::distance_m(st.lat, st.lon, wp.lat, wp.lon);
            let (course, al, xtk, leg_len) = match self.leg_from {
                Some((la, lo)) => {
                    let course = geo::bearing_deg(la, lo, wp.lat, wp.lon);
                    let (al, xtk) = geo::along_cross(la, lo, course, st.lat, st.lon);
                    (course, al, xtk, geo::distance_m(la, lo, wp.lat, wp.lon))
                }
                None => (geo::bearing_deg(st.lat, st.lon, wp.lat, wp.lon), 0.0, 0.0, 0.0),
            };
            if self.idx != n - 1 {
                let nxt = &self.wps[self.idx + 1];
                let nc = geo::bearing_deg(wp.lat, wp.lon, nxt.lat, nxt.lon);
                let lead = turn_lead_m(geo::wrap180(nc - course), st.ias_kt, 18.0);
                if dist <= lead.max(250.0) || (self.leg_from.is_some() && leg_len > 600.0 && al > leg_len) {
                    self.leg_from = Some((wp.lat, wp.lon));
                    self.idx += 1;
                    continue;
                }
            }
            break (course, xtk, dist, wp.lat, wp.lon);
        };
        let rest: f64 = self.wps[self.idx..].windows(2).map(|w| geo::distance_m(w[0].lat, w[0].lon, w[1].lat, w[1].lon)).sum();
        let togo = dist + rest;
        let tcmd = if self.leg_from.is_none() {
            course
        } else if xtk.abs() > 4.0 * NM {
            // when far off the line, aim straight at the waypoint instead of away from it
            geo::bearing_deg(st.lat, st.lon, wp_lat, wp_lon)
        } else {
            intercept_track(course, xtk, st.gs_kt, 20.0, 40.0, 700.0)
        };
        (tcmd, xtk, togo, dist)
    }

    // ---- vertical profile

    fn tod_m(&self, st: &State) -> f64 {
        let loss = (st.alt_msl_ft - self.end_alt).max(0.0);
        let gs = st.gs_kt.max(st.ias_kt).max(60.0);
        let vs_plan = (5.3 * gs).min(0.85 * max_descent_for(&self.ac)).max(300.0);
        let slow = (self.ac.v_cruise - arrival_speed(&self.ac)).max(0.0);
        loss / vs_plan * 60.0 * gs * geo::KT_TO_MS + (2.0 + 0.05 * slow) * NM
    }

    fn speed_target(&self, togo_m: f64) -> f64 {
        let ac = &self.ac;
        match self.phase {
            FlightPhase::Climb => ac.v_climb,
            FlightPhase::Cruise => ac.v_cruise,
            FlightPhase::Descent => {
                let arr = arrival_speed(ac);
                let top = ac.v_cruise.min(if ac.v_cruise > ac.v_flap_extend { ac.v_flap_extend + 60.0 } else { ac.v_cruise });
                let d_nm = togo_m / NM;
                let ramp = 2.0 + 0.06 * (top - arr).max(0.0);
                clamp(arr + (top - arr) * clamp((d_nm - 3.0) / ramp, 0.0, 1.0), arr.min(top), arr.max(top))
            }
        }
    }

    /// Vertical speed demand for the altitude-managed phases (cruise, descent).
    fn vs_cmd(&self, st: &State, togo_m: f64, speed_tgt: f64) -> f64 {
        let alt = self.alt(st);
        if self.phase == FlightPhase::Descent {
            let target = self.end_alt;
            let gs_ms = st.gs_kt.max(50.0) * geo::KT_TO_MS;
            let t_left = (togo_m - self.capture_m).max(500.0) / gs_ms;
            let need = if alt > target { -(alt - target) / t_left * 60.0 } else { 0.0 };
            let cap = max_descent_for(&self.ac);
            let mut vs = clamp(need, -cap, 0.0);
            if alt - target > 250.0 {
                vs = vs.min(-250.0);
            }
            let capture = 3.0 * (target - alt);
            vs = vs.max(capture).min(climb_vs_for(&self.ac));
            let over = st.ias_kt - (speed_tgt + 8.0);
            if over > 0.0 {
                vs *= 1.0 - clamp(over / 15.0, 0.0, 1.0);
            }
            return vs;
        }
        clamp(3.0 * (self.cruise_alt - alt), -0.8 * max_descent_for(&self.ac), climb_vs_for(&self.ac))
    }

    // ---- configuration

    fn config(&mut self, st: &State, c: &mut Controls, dt: f64) {
        let ac = &self.ac;
        // piston: thin air needs less fuel for full power
        let lean_from = extra_f64(ac, "lean_above_ft", 0.0);
        if lean_from != 0.0 {
            c.mixture = Some(clamp(1.0 - (st.alt_msl_ft - lean_from) / 25000.0, 0.7, 1.0));
        }
        if ac.retractable_gear && st.gear_down && st.alt_agl_ft > 150.0 && st.vs_fpm > 100.0 {
            c.gear = Some(false);
        }
        if st.flaps > 0.01 && st.ias_kt >= (1.3 * ac.v_stall_clean).max(ac.vr + 10.0) && st.alt_agl_ft > 300.0 {
            let flaps = slew(self.flaps_cmd.unwrap_or(st.flaps), 0.0, 0.05, dt);
            self.flaps_cmd = Some(flaps);
            c.flaps = Some(flaps);
        }
    }

    // ---- main

    /// A new assigned altitude (ATC or mission): level off at it.
    pub fn set_cruise_alt(&mut self, ft: f64) {
        self.cruise_alt = ft;
        self.levelled = false;
    }

    /// The waypoint being flown to.
    pub fn waypoint(&self) -> Option<&Waypoint> {
        self.wps.get(self.idx)
    }

    /// `sim` is required while in `Ap` mode; an error from it is returned, as Python would raise.
    pub fn step(&mut self, st: &State, dt: f64, mut sim: Option<&mut dyn Sim>) -> SimResult<Controls> {
        if self.done || self.wps.is_empty() {
            self.done = true;
            return Ok(Controls::default());
        }
        if self.first {
            self.first = false;
            self.thr.reset();
            let mode = self.mode_str();
            put(&mut self.status, "mode", mode);
        }
        let (mut tcmd, xtk, togo, dwp) = self.nav(st);
        // follow the game's own route (the blue markers)
        let game = self.game_waypoint(st, togo);
        if let Some((lat, lon)) = game {
            tcmd = geo::bearing_deg(st.lat, st.lon, lat, lon);
        }
        put(&mut self.status, "route", if game.is_some() { "game" } else { "direct" });
        // terrain floor (not in the last miles, where the approach takes over)
        let planned = *self.planned.get_or_insert((self.cruise_alt, self.end_alt));
        let floor = if togo > 4.0 * NM { self.floor_ft } else { 0.0 };
        self.cruise_alt = planned.0.max(floor);
        self.end_alt = planned.1.max(floor);
        // wind correction angle (used by the AP heading bug)
        if st.gs_kt > 30.0 {
            let raw = geo::wrap180(st.heading_true - st.track_true);
            self.wca += (1.0 - (-dt / 6.0).exp()) * (raw - self.wca);
        }
        // phase logic
        let alt = self.alt(st);
        if self.phase != FlightPhase::Descent {
            if alt > self.end_alt + 300.0 && togo <= self.tod_m(st) {
                self.phase = FlightPhase::Descent;
            } else if self.phase == FlightPhase::Climb && alt >= self.cruise_alt - 60.0 {
                self.phase = FlightPhase::Cruise;
            }
        }
        let spd = self.speed_target(togo);
        // final fix reached?
        if self.idx == self.wps.len() - 1 && dwp <= self.capture_m {
            self.done = true;
        }
        let tod_nm = self.tod_m(st) / NM;
        let alt_err = if self.phase == FlightPhase::Descent { self.end_alt } else { self.cruise_alt } - alt;
        let mode = self.mode_str();
        let s = &mut self.status;
        put(s, "phase", self.phase.as_str());
        put(s, "mode", mode);
        put(s, "leg", self.idx);
        put(s, "xtk_m", xtk);
        put(s, "dist_to_go_nm", togo / NM);
        put(s, "tod_nm", tod_nm);
        put(s, "alt_err_ft", alt_err);
        put(s, "speed_tgt", spd);
        put(s, "done", self.done);
        put(s, "ap_fail", self.ap_fail_reason.clone());
        if self.mode == Mode::Hand
            && self.ap_retry_at.is_some_and(|t| st.t >= t)
            && st.alt_agl_ft > 1000.0
            && st.bank_deg.abs() < 10.0
        {
            self.ap_retry();
        }
        let mut c = Controls::default();
        if self.mode == Mode::Ap {
            let Some(sim) = sim.as_deref_mut() else {
                return Err("autopilot mode needs a sim".into());
            };
            c = self.step_ap(sim, st, dt, tcmd, xtk, togo, spd)?;
            if self.mode == Mode::Hand {
                // AP failed during this step: fly it right now
                self.step_hand(st, dt, tcmd, togo, spd, &mut c);
            }
        } else {
            self.step_hand(st, dt, tcmd, togo, spd, &mut c);
        }
        self.config(st, &mut c, dt);
        if self.retrim && self.mode == Mode::Hand {
            c.trim = Some(0.0);
            self.retrim = false;
        }
        Ok(c)
    }

    // ---- hand flying

    fn step_hand(&mut self, st: &State, dt: f64, tcmd: f64, togo: f64, spd: f64, c: &mut Controls) {
        let alt = self.alt(st);
        let floor = ias_floor(&self.ac, st.flaps);
        let climbing = self.phase == FlightPhase::Climb;
        let alt_err = self.cruise_alt - alt;
        let capture = (st.vs_fpm.abs() / 4.5).max(100.0);
        let sub = if climbing && alt_err > capture { Sub::SpdPitch } else { Sub::VsPitch };
        if self.hand_sub != Some(sub) {
            match sub {
                Sub::SpdPitch => self.spd_pitch.reset(Some(st)),
                Sub::VsPitch => self.vs_pitch.reset(Some(st)),
            }
            self.thr.reset();
            self.hand_sub = Some(sub);
        }
        // pitch / throttle
        let (mut pc, mut thr);
        if sub == Sub::SpdPitch {
            thr = self.ac.climb_throttle;
            self.thr.out = Some(thr);
            pc = self.spd_pitch.update(spd, st, dt, 1.0, 14.0);
        } else {
            let vs_cmd = self.vs_cmd(st, togo, spd);
            let smooth = slew(self.vs_cmd_smooth.unwrap_or(st.vs_fpm), vs_cmd, 700.0, dt);
            self.vs_cmd_smooth = Some(smooth);
            let vs_use = if st.ias_kt < floor + 3.0 { smooth.min(0.0) } else { smooth };
            let pmax = if climbing { 14.0 } else { 12.0 };
            pc = self.vs_pitch.update(vs_use, st, dt, -10.0, pmax);
            let ac = &self.ac;
            let ff = if climbing {
                ac.climb_throttle
            } else if self.phase == FlightPhase::Descent {
                0.35 * ac.cruise_throttle
            } else {
                ac.cruise_throttle
            };
            thr = self.thr.update(spd, st, dt, ff, 0.0, ac.climb_throttle);
            put(&mut self.status, "vs_cmd", vs_use);
        }
        if st.ias_kt < floor {
            pc = pc.min(st.pitch_deg - 1.5);
            thr = thr.max(0.9);
        }
        let from = if self.pitch_cmd != 0.0 { self.pitch_cmd } else { st.pitch_deg };
        self.pitch_cmd = slew(from, pc, 4.0, dt);
        c.elevator = Some(self.att.elevator(self.pitch_cmd, st, dt));
        c.throttle = Some(thr);
        // lateral
        let terr = geo::wrap180(tcmd - track_for_state(st));
        let bank = bank_for_track(terr, st.ias_kt, self.bank_limit(st), 0.30, 3.0);
        c.aileron = Some(self.att.aileron(bank, st));
        if let Some(trim) = self.att.trim {
            c.trim = Some(trim);
        }
        put(&mut self.status, "bank_cmd", bank);
    }

    // ---- autopilot flying

    fn ap_fail(&mut self, sim: &mut dyn Sim, st: &State, reason: &str) {
        self.ap_fail_reason = Some(reason.to_owned());
        self.mode = Mode::Hand;
        put(&mut self.status, "mode", "hand");
        put(&mut self.status, "ap_fail", reason);
        ap_off(Some(sim), st);
        self.hand_sub = None;
        self.retrim = true; // the autopilot may leave the trim fully deflected
        self.ap_fails += 1;
        self.ap_retry_at = (self.ap_fails <= 3).then_some(st.t + 45.0);
        self.vs_cmd_smooth = Some(st.vs_fpm);
        self.pitch_cmd = st.pitch_deg;
    }

    /// Give the autopilot another chance after a failure.
    fn ap_retry(&mut self) {
        self.mode = Mode::Ap;
        self.ap_fail_reason = None;
        self.ap_retry_at = None;
        put(&mut self.status, "mode", "ap");
        put(&mut self.status, "ap_fail", Option::<String>::None);
        self.ap_attempts = [0; 3];
        self.bad = [0.0; 3];
        self.ap_settled_at = None;
        self.ap_vs_sent = None;
        self.ap_alt_sent = None;
        self.ap_hdg_sent = None;
    }

    /// Send an engagement event with retry accounting. False -> out of attempts.
    fn ap_event(&mut self, sim: &mut dyn Sim, key: usize, name: &str, st: &State) -> bool {
        if st.t - self.ap_last_try[key] < 1.5 {
            return true;
        }
        if self.ap_attempts[key] >= 3 {
            return false;
        }
        self.ap_attempts[key] += 1;
        self.ap_last_try[key] = st.t;
        let _ = sim.event(name, None);
        true
    }

    #[allow(clippy::too_many_arguments)]
    fn step_ap(
        &mut self,
        sim: &mut dyn Sim,
        st: &State,
        dt: f64,
        tcmd: f64,
        xtk: f64,
        togo: f64,
        spd: f64,
    ) -> SimResult<Controls> {
        let mut c = Controls::default();
        let alt = self.alt(st);
        // decide vertical sub-mode and command
        let (want, alt_set, mut vs_cmd) = if self.phase != FlightPhase::Descent {
            let alt_err = self.cruise_alt - alt;
            // ALT hold keeps the altitude of the moment it is engaged, so fly in VS until close
            self.levelled = alt_err.abs() < if self.levelled { 200.0 } else { 60.0 };
            if st.ap_alt && alt_err.abs() < 200.0 {
                self.levelled = true; // the autopilot captured it itself
            }
            if self.levelled {
                (VMode::Alt, self.cruise_alt, 0.0)
            } else if self.phase == FlightPhase::Climb && alt_err > 500.0 {
                // hold a climb speed: faster than that means the aircraft can climb steeper
                let usual = climb_vs_for(&self.ac);
                let base = self.climb_vs.unwrap_or(usual);
                let base = clamp(
                    base + clamp(st.ias_kt - (self.ac.v_climb + 4.0), -10.0, 30.0) * 3.0 * dt,
                    usual,
                    (1.8 * usual).max(900.0),
                );
                self.climb_vs = Some(base);
                let deficit = (self.ac.v_climb - 3.0 - st.ias_kt).max(0.0);
                (VMode::Vs, self.cruise_alt, (base - 80.0 * deficit).max(200.0))
            } else {
                // close to the altitude: ease onto it
                let vs = clamp(2.0 * alt_err, -500.0, 500.0);
                (VMode::Vs, self.cruise_alt, vs.abs().max(100.0).copysign(alt_err))
            }
        } else {
            let alt_err = alt - self.end_alt;
            let capture = (st.vs_fpm.abs() / 4.5).max(100.0);
            if alt_err > capture && alt > self.end_alt {
                (VMode::Vs, self.end_alt, self.vs_cmd(st, togo, spd).min(-200.0))
            } else {
                (VMode::Alt, self.end_alt, 0.0)
            }
        };
        if st.ias_kt < ias_floor(&self.ac, st.flaps) + 3.0 && want == VMode::Vs && vs_cmd > 0.0 {
            vs_cmd = 0.0;
        }
        let hdg_cmd = geo::wrap360(tcmd + self.wca);
        put(&mut self.status, "hdg_cmd", hdg_cmd);
        put(&mut self.status, "vs_cmd", vs_cmd);
        put(&mut self.status, "ap_vmode", if want == VMode::Vs { "vs" } else { "alt" });
        // throttle (own speed hold: many autopilots have no autothrottle)
        let (climb_thr, cruise_thr) = (self.ac.climb_throttle, self.ac.cruise_throttle);
        let mut thr = match self.phase {
            FlightPhase::Climb if want == VMode::Alt => self.thr.update(self.ac.v_cruise, st, dt, cruise_thr, 0.0, climb_thr),
            FlightPhase::Climb => {
                self.thr.reset();
                climb_thr
            }
            FlightPhase::Cruise => self.thr.update(spd, st, dt, cruise_thr, 0.0, climb_thr),
            FlightPhase::Descent => self.thr.update(spd, st, dt, 0.35 * cruise_thr, 0.0, climb_thr),
        };
        if st.ias_kt < ias_floor(&self.ac, st.flaps) {
            thr = thr.max(0.9);
        }
        c.throttle = Some(thr);
        // engagement sequencing (master -> lateral -> vertical)
        let hdg_due = match self.ap_hdg_sent {
            None => true,
            Some(sent) => geo::wrap180(hdg_cmd - sent).abs() >= 1.0 && st.t - self.ap_hdg_t >= 1.0,
        };
        if hdg_due {
            sim.set_ap_targets(Some(hdg_cmd), None, None, None)?;
            self.ap_hdg_sent = Some(hdg_cmd);
            self.ap_hdg_t = st.t;
        }
        if want == VMode::Vs && self.ap_vs_sent.map_or(true, |sent| (vs_cmd - sent).abs() >= 50.0) {
            sim.set_ap_targets(None, None, Some((vs_cmd / 50.0).round_ties_even() * 50.0), None)?;
            self.ap_vs_sent = Some(vs_cmd);
            self.ap_vs_t = st.t;
        }
        if self.ap_alt_sent != Some(alt_set) {
            // the autopilot works with the altimeter: convert a true (terrain) altitude while descending
            let off = if self.phase == FlightPhase::Descent && st.alt_ind_ft != 0.0 {
                st.alt_ind_ft - st.alt_msl_ft
            } else {
                0.0
            };
            sim.set_ap_targets(None, Some(alt_set + 100.0 * (off / 100.0).round_ties_even()), None, None)?;
            self.ap_alt_sent = Some(alt_set);
        }
        if !st.ap_master {
            if self.ap_settled_at.is_some() {
                self.ap_settled_at = None;
                self.ap_attempts[MASTER] = self.ap_attempts[MASTER].max(1);
            }
            if !self.ap_event(sim, MASTER, "AP_MASTER", st) {
                self.ap_fail(sim, st, "autopilot master will not engage");
            }
            return Ok(c); // let the master settle first
        }
        self.ap_attempts[MASTER] = 0;
        if !st.ap_hdg {
            if !self.ap_event(sim, HDG, "AP_HDG_HOLD_ON", st) {
                self.ap_fail(sim, st, "heading mode will not engage");
                return Ok(c);
            }
        } else {
            self.ap_attempts[HDG] = 0;
        }
        let vmode_on = if want == VMode::Vs { st.ap_vs } else { st.ap_alt };
        if !vmode_on {
            let name = if want == VMode::Vs { "AP_VS_ON" } else { "AP_ALT_HOLD_ON" };
            if !self.ap_event(sim, VERT, name, st) {
                self.ap_fail(sim, st, "vertical mode will not engage");
                return Ok(c);
            }
            self.ap_settled_at = None;
            self.ap_vs_sent = None;
        } else {
            self.ap_attempts[VERT] = 0;
            if want == VMode::Vs
                && self.ap_vs_sent.is_some()
                && st.t - self.ap_vs_t >= 3.0
                && (st.ap_vs_target_fpm - vs_cmd).abs() > 120.0
            {
                self.ap_vs_sent = None; // the autopilot shows another target than ours
            }
            if st.ap_hdg && self.ap_settled_at.is_none() {
                self.ap_settled_at = Some(st.t);
            }
        }
        if want == VMode::Alt {
            self.ap_vs_sent = None;
        }
        // hard limits, independent of what the autopilot claims to be doing
        let err = alt_set - alt;
        let away = err.abs() > 300.0 && st.vs_fpm * 1.0_f64.copysign(err) < -250.0;
        self.away_t = if away { self.away_t + dt / st.sim_rate.max(1.0) } else { 0.0 };
        if self.away_t > 6.0 {
            self.away_t = 0.0;
            self.ap_fail(sim, st, "autopilot flies away from the altitude");
            return Ok(c);
        }
        if st.ias_kt < ias_floor(&self.ac, st.flaps) + 4.0 {
            self.ap_fail(sim, st, "airspeed too low with the autopilot");
            c.throttle = Some(1.0);
            return Ok(c);
        }
        // monitor performance once settled (in wall seconds: at 16x, 30 sim seconds are 2 real ones)
        let speed = st.sim_rate.max(1.0);
        if self.ap_settled_at.is_some_and(|t| st.t - t > 8.0 * speed) {
            if let Some(reason) = self.ap_monitor(st, dt / speed, xtk, want, vs_cmd, alt_set) {
                self.ap_fail(sim, st, reason);
            }
        }
        put(&mut self.status, "ap_settled", self.ap_settled_at.is_some());
        Ok(c)
    }

    fn ap_monitor(&mut self, st: &State, dt: f64, xtk: f64, want: VMode, vs_cmd: f64, alt_set: f64) -> Option<&'static str> {
        let alt = self.alt(st);
        let off_route = xtk.abs() > 2.0 * NM && self.leg_from.is_some();
        let b = &mut self.bad;
        b[BAD_XTK] = if off_route { b[BAD_XTK] + dt } else { 0.0 };
        if want == VMode::Alt {
            let off_alt = (alt - alt_set).abs() > 300.0 && st.vs_fpm.abs() < 150.0;
            b[BAD_ALT] = if off_alt { b[BAD_ALT] + dt } else { 0.0 };
            b[BAD_VS] = 0.0;
        } else {
            b[BAD_ALT] = 0.0;
            let wrong = (st.vs_fpm - vs_cmd).abs() > 700.0 && st.ias_kt > ias_floor(&self.ac, 0.0) + 5.0;
            b[BAD_VS] = if wrong { b[BAD_VS] + dt } else { 0.0 };
        }
        if b[BAD_XTK] > 40.0 {
            Some("autopilot not holding the route")
        } else if b[BAD_ALT] > 25.0 {
            Some("autopilot not holding altitude")
        } else if b[BAD_VS] > 30.0 {
            Some("autopilot not following vertical speed")
        } else {
            None
        }
    }
}
