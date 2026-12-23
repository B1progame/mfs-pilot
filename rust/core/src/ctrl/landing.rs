//! Landing controller: final tracking, flare, touchdown and rollout
//! (port of `mfs_pilot/ctrl/landing.py`).
//!
//! `done` is true once the aircraft is at taxi speed / stopped, or a go-around is requested
//! (`go_around`; the orchestrator then runs `approach::GoAround`). After touchdown `status` holds
//! the scoring data (`td_*`, `bounces`, `s_*`).

use serde_json::Value;

use crate::ctrl::approach::{FinalGuidance, Geo};
use crate::ctrl::common::{
    ap_off, bank_for_track, extra_f64, ias_floor, put, track_for_state, truthy, AttitudeHold, GroundTrack, SpeedPitch,
    SpeedThrottle, Status, VsPitch,
};
use crate::geo;
use crate::pid::{clamp, lerp_table, slew};
use crate::types::{Aircraft, Controls, Runway, Sim, State};

const FLARE_LEAD_S: f64 = 1.7;
const FLARE_KP: f64 = 2.5;
const FLARE_T_S: f64 = 3.5;
const THR_TAPER: f64 = 0.5;
const FLARE_FF: f64 = 0.4;
const FLARE_KI: f64 = 0.4;
const LAT_G_HI: f64 = 0.5;
const LAT_G_LO: f64 = 0.9;
const LAT_R_LO: f64 = 4.5;
/// In-game S grade thresholds are unknown: these are our targets.
const S_SINK_FPM: f64 = 150.0;
const S_CROSS_M: f64 = 2.0;
const S_ZONE_FRAC: f64 = 1.0 / 3.0;
const DEAD_H: f64 = 1.0;
const DEAD_TD: f64 = 170.0;
const DEAD_VREF: f64 = 6.0;
const DEAD_ESPD: f64 = 0.03;
const DEAD_PEND: f64 = 1.0;
const DEAD_EXP: f64 = 1.5;
const DEAD_TRIM: f64 = 0.02;
const THR_END: f64 = 0.0;
const THR_SLEW: f64 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LandingPhase {
    Final,
    Flare,
    Rollout,
}

impl LandingPhase {
    pub fn as_str(self) -> &'static str {
        match self {
            LandingPhase::Final => "final",
            LandingPhase::Flare => "flare",
            LandingPhase::Rollout => "rollout",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct LandingOptions {
    pub use_ils: bool,
    pub gust_kt: f64,
    pub td_sink_fpm: f64,
    /// Treat a stopped engine as dead even if never seen running.
    pub deadstick: bool,
}

impl Default for LandingOptions {
    fn default() -> Self {
        LandingOptions { use_ils: true, gust_kt: 0.0, td_sink_fpm: 90.0, deadstick: false }
    }
}

pub struct Landing {
    ac: Aircraft,
    pub deadstick: bool,
    pub guid: FinalGuidance,
    pub gust: f64,
    pub td_sink_target: f64,
    att: AttitudeHold,
    vs_pitch: VsPitch,
    thr: SpeedThrottle,
    ground: GroundTrack,
    pub phase: LandingPhase,
    pub done: bool,
    pub go_around: bool,
    pub status: Status,
    first: bool,
    pitch_cmd: f64,
    vs_smooth: f64,
    air_vs: f64,
    air_vs_prev: f64,
    h_f: f64,
    sink_entry: f64,
    td_t: Option<f64>,
    thr_flare: f64,
    thr_entry: f64,
    pitch_entry: f64,
    bounces: u32,
    brake: f64,
    rev_sent: bool,
    rev_off: bool,
    unstable_t: f64,
    dead: bool,
    roll_cross_max: f64,
    roll_gs_prev: Option<f64>,
    roll_decel_max: f64,
    dead_t: f64,
    seen_running: bool,
    spd_pitch: SpeedPitch,
    flaps_dead: Option<f64>,
    flare_kp: f64,
    flare_ki: f64,
    flare_lead: f64,
    decrab_on: bool,
}

/// Send an event if there is a sim; true when it was accepted.
fn send(sim: &mut Option<&mut dyn Sim>, name: &str) -> bool {
    sim.as_mut().is_some_and(|s| s.event(name, None).is_ok())
}

impl Landing {
    pub fn new(aircraft: &Aircraft, runway: &Runway, opts: LandingOptions) -> Self {
        let mut thr = SpeedThrottle::with_slew(aircraft, 0.5);
        thr.pid.kp = 0.07;
        thr.pid.ki = 0.02;
        let mut status = Status::new();
        put(&mut status, "phase", "final");
        // piston singles respond fast to pitch; heavier / faster types need the softer law
        let light = aircraft.v_app < 80.0;
        Landing {
            ac: aircraft.clone(),
            deadstick: opts.deadstick,
            guid: FinalGuidance::new(aircraft, runway, opts.use_ils),
            gust: opts.gust_kt,
            td_sink_target: opts.td_sink_fpm,
            att: AttitudeHold::new(aircraft),
            vs_pitch: VsPitch::new(aircraft),
            thr,
            ground: GroundTrack::new(aircraft),
            phase: LandingPhase::Final,
            done: false,
            go_around: false,
            status,
            first: true,
            pitch_cmd: 0.0,
            vs_smooth: 0.0,
            air_vs: 0.0,
            air_vs_prev: 0.0,
            h_f: aircraft.flare_height_ft,
            sink_entry: 300.0,
            td_t: None,
            thr_flare: 0.0,
            thr_entry: 0.0,
            pitch_entry: 0.0,
            bounces: 0,
            brake: 0.0,
            rev_sent: false,
            rev_off: false,
            unstable_t: 0.0,
            dead: false,
            roll_cross_max: 0.0,
            roll_gs_prev: None,
            roll_decel_max: 0.0,
            dead_t: 0.0,
            seen_running: false,
            spd_pitch: SpeedPitch::new(aircraft),
            flaps_dead: None,
            flare_kp: if light { FLARE_KP } else { 1.5 },
            flare_ki: if light { FLARE_KI } else { 0.25 },
            flare_lead: if light { FLARE_LEAD_S } else { 1.5 },
            decrab_on: aircraft.extra.get("decrab").is_some_and(truthy),
        }
    }

    pub fn bounces(&self) -> u32 {
        self.bounces
    }

    // ---- helpers

    fn flare_height(&self, st: &State) -> f64 {
        let ac = &self.ac;
        let sink = (-st.vs_fpm).max(0.0);
        let ratio = clamp(sink / (5.3 * ac.v_ref).max(1.0), 0.8, 1.5);
        let h = (ac.flare_height_ft * ratio).max(FLARE_T_S * sink / 60.0);
        if self.dead {
            DEAD_H * h
        } else {
            h
        }
    }

    fn speed_target(&self, agl: f64) -> f64 {
        let low = self.ac.v_ref + 4.0;
        lerp_table(agl, &[(30.0, low), (150.0, self.ac.v_app.max(low))]).unwrap_or(low) + 0.5 * self.gust
    }

    fn unstable(&self, st: &State, g: &Geo) -> Option<&'static str> {
        let ac = &self.ac;
        let tol = 60.0 + 0.0087 * g.d_thr.max(0.0);
        if g.cross_eff.abs() > 2.0 * tol {
            Some("off centreline")
        } else if -st.vs_fpm > 1400.0 {
            Some("high sink rate")
        } else if st.ias_kt < ac.v_ref - 8.0 {
            Some("slow")
        } else if st.ias_kt > ac.v_app + 25.0 {
            Some("fast")
        } else if ac.retractable_gear && !st.gear_down {
            Some("gear not down")
        } else {
            None
        }
    }

    // ---- main

    pub fn step(&mut self, st: &State, dt: f64, mut sim: Option<&mut dyn Sim>) -> Controls {
        let mut c = Controls::default();
        if st.crashed {
            self.done = true;
            put(&mut self.status, "phase", "crashed");
            put(&mut self.status, "crashed", true);
            put(&mut self.status, "done", true);
            return c;
        }
        let g = self.guid.measure(st);
        if self.first {
            self.first = false;
            ap_off(sim.as_mut().map(|s| &mut **s as &mut dyn Sim), st);
            self.thr.reset();
            self.vs_pitch.reset(Some(st));
            self.pitch_cmd = st.pitch_deg;
            self.vs_smooth = st.vs_fpm;
        }
        if self.done {
            c.throttle = Some(0.0);
            c.brake_left = Some(0.5);
            c.brake_right = Some(0.5);
            return c;
        }
        if !st.on_ground {
            self.air_vs_prev = self.air_vs;
            self.air_vs = st.vs_fpm;
            // engine out (deadstick): latch after 1 s without a running engine
            if st.engine_running {
                self.seen_running = true;
            }
            if !st.engine_running && (self.seen_running || self.deadstick) {
                self.dead_t += dt;
                if self.dead_t > 1.0 && !self.dead {
                    self.dead = true;
                    self.spd_pitch.reset(Some(st));
                    put(&mut self.status, "deadstick", true);
                }
            } else {
                self.dead_t = 0.0;
            }
        }
        if matches!(self.phase, LandingPhase::Final | LandingPhase::Flare) {
            if st.on_ground && st.alt_agl_ft < 3.0 {
                self.touchdown(st, &g, &mut sim);
            } else {
                c = self.air(st, dt, &g);
                if self.go_around {
                    return c;
                }
            }
        }
        if self.phase == LandingPhase::Rollout {
            c = self.rollout(st, dt, &g, &mut sim);
        }
        let s = &mut self.status;
        put(s, "phase", self.phase.as_str());
        put(s, "agl_ft", st.alt_agl_ft);
        put(s, "along_m", g.along);
        put(s, "cross_m", g.cross_eff);
        put(s, "dev_ft", g.dev_ft);
        put(s, "go_around", self.go_around);
        put(s, "done", self.done);
        put(s, "ias", st.ias_kt);
        c
    }

    // ---- airborne

    fn request_go_around(&mut self, reason: &str) {
        self.go_around = true;
        self.done = true;
        put(&mut self.status, "go_around_reason", reason);
    }

    fn air(&mut self, st: &State, dt: f64, g: &Geo) -> Controls {
        let mut c = Controls::default();
        let agl = st.alt_agl_ft;
        // configuration insurance (the approach should already have set it)
        c.flaps = Some(if self.dead { self.dead_flaps(st, g, agl) } else { self.ac.flaps_landing });
        if self.ac.retractable_gear {
            c.gear = Some(true);
        }
        // lateral
        let tcmd = self.guid.track_cmd(g, st);
        let terr = geo::wrap180(tcmd - track_for_state(st));
        let mut lim = self.guid.bank_limit(agl);
        if self.phase == LandingPhase::Flare {
            lim = lim.min(8.0);
        }
        let (gain, max_rate) = if agl > 60.0 { (LAT_G_HI, 3.0) } else { (LAT_G_LO, LAT_R_LO) };
        let bank = bank_for_track(terr, st.ias_kt, lim, gain, max_rate);
        c.aileron = Some(self.att.aileron(bank, st));
        let floor = ias_floor(&self.ac, st.flaps);
        if self.phase == LandingPhase::Final {
            let h_f = self.flare_height(st);
            if agl <= h_f {
                self.phase = LandingPhase::Flare;
                self.h_f = h_f;
                if self.dead {
                    self.td_sink_target = self.td_sink_target.max(DEAD_TD);
                }
                self.sink_entry = (-st.vs_fpm).max(self.td_sink_target + 60.0);
                self.thr_flare = st.throttle;
                self.thr_entry = st.throttle;
                self.pitch_entry = st.pitch_deg;
                self.vs_pitch.pid.kp = self.flare_kp;
                self.vs_pitch.pid.ki = self.flare_ki;
            } else {
                // go-around checks on short final
                if agl < 300.0 && agl > h_f + 5.0 && !self.dead {
                    let r = self.unstable(st, g);
                    self.unstable_t = if r.is_some() { self.unstable_t + dt } else { 0.0 };
                    if let Some(r) = r.filter(|_| self.unstable_t > 2.0) {
                        self.request_go_around(r);
                        return c;
                    }
                }
                if self.dead {
                    self.dead_final(st, dt, g, &mut c, floor);
                    return c;
                }
                let vs_cmd = self.guid.glide_vs(g, st);
                self.vs_smooth = slew(self.vs_smooth, vs_cmd, 500.0, dt);
                let mut vs_use = self.vs_smooth;
                if st.ias_kt < floor + 3.0 {
                    vs_use = vs_use.min(0.0);
                }
                let mut pc = self.vs_pitch.update(vs_use, st, dt, -10.0, self.ac.flare_pitch_deg + 2.0);
                let target = self.speed_target(agl);
                let mut thr = self.thr.update(target, st, dt, 0.4, 0.0, self.ac.climb_throttle);
                if st.ias_kt < floor {
                    pc = pc.min(st.pitch_deg - 1.5);
                    thr = thr.max(0.9);
                }
                self.pitch_cmd = slew(self.pitch_cmd, pc, 4.0, dt);
                c.elevator = Some(self.att.elevator(self.pitch_cmd, st, dt));
                c.throttle = Some(thr);
                if let Some(trim) = self.att.trim {
                    c.trim = Some(trim);
                }
                put(&mut self.status, "vs_cmd", vs_use);
                return c;
            }
        }
        self.flare(st, dt, g, &mut c);
        c
    }

    fn flare(&mut self, st: &State, dt: f64, g: &Geo, c: &mut Controls) {
        let a = &self.ac;
        let h = st.alt_agl_ft.max(0.0);
        // lead the flare by the pitch -> flight path lag: judge the height we will have in ~1.5 s
        let h_eff = (h - self.flare_lead * (-st.vs_fpm).max(0.0) / 60.0).max(0.0);
        let frac = clamp(h_eff / self.h_f.max(1.0), 0.0, 1.0);
        let sink = self.td_sink_target + frac * (self.sink_entry - self.td_sink_target);
        self.vs_smooth = slew(self.vs_smooth, -sink, 700.0, dt);
        let mut pmax = a.flare_pitch_deg + 2.0;
        if st.ias_kt < 0.9 * a.v_stall_clean {
            pmax = pmax.min(st.pitch_deg);
        }
        let mut pc = if self.dead {
            // no power: scheduled pitch ramp by height (energy is spent once), small sink trim
            let f = clamp(h / self.h_f.max(1.0), 0.0, 1.0);
            let p_end = a.flare_pitch_deg * DEAD_PEND;
            let base = self.pitch_entry + (p_end - self.pitch_entry) * (1.0 - f).powf(DEAD_EXP);
            let err = (-st.vs_fpm) - (self.td_sink_target + f * (self.sink_entry - self.td_sink_target));
            clamp(base + clamp(DEAD_TRIM * err, -2.0, 3.0), -3.0, pmax)
        } else {
            self.vs_pitch.update(self.vs_smooth, st, dt, -3.0, pmax)
        };
        if !self.dead {
            pc = (pc + FLARE_FF * (1.0 - frac) * (a.flare_pitch_deg - self.pitch_entry).max(0.0)).min(pmax);
        }
        self.pitch_cmd = slew(self.pitch_cmd, pc, 3.5, dt);
        c.elevator = Some(self.att.elevator(self.pitch_cmd, st, dt));
        // throttle to idle
        let cap = clamp((h - THR_END * self.h_f) / (THR_TAPER * self.h_f).max(1.0), 0.0, 1.0);
        self.thr_flare = slew(self.thr_flare, self.thr_entry * cap, THR_SLEW, dt);
        c.throttle = Some(self.thr_flare);
        // decrab with the rudder in the last part of the flare
        let crab = geo::wrap180(self.guid.frame.heading() - st.heading_true);
        let blend = clamp(1.0 - h / (0.6 * self.h_f).max(1.0), 0.0, 1.0);
        c.rudder = Some(if self.decrab_on && crab.abs() > 1.5 { clamp(0.04 * crab, -0.5, 0.5) * blend } else { 0.0 });
        // bounce / long float handling (no power: commit to the landing)
        if !self.dead {
            if self.bounces > 0 && h > 15.0 {
                self.request_go_around("bounce");
            } else if st.vs_fpm > 200.0 && h > 12.0 {
                self.request_go_around("ballooned");
            } else if g.along > 0.45 * self.guid.frame.rw.length_m && h > 3.0 {
                self.request_go_around("floated long");
            }
        }
        put(&mut self.status, "vs_cmd", self.vs_smooth);
    }

    // ---- deadstick

    /// Energy management without power: flaps are the only drag / lift lever we have.
    fn dead_flaps(&mut self, st: &State, g: &Geo, agl: f64) -> f64 {
        let a = &self.ac;
        let mut cur = self.flaps_dead.unwrap_or(st.flaps);
        if agl > 120.0 {
            if g.dev_ft > 120.0 {
                cur = a.flaps_landing; // high: all the drag we have
            } else if g.dev_ft > 40.0 {
                cur = cur.max(a.flaps_approach);
            } else if g.dev_ft < -70.0 {
                cur = cur.min(a.flaps_approach * 0.5); // low: stretch the glide
            }
        } else if g.dev_ft > 20.0 {
            cur = a.flaps_landing;
        }
        self.flaps_dead = Some(cur);
        cur
    }

    fn dead_final(&mut self, st: &State, dt: f64, g: &Geo, c: &mut Controls, floor: f64) {
        let a = &self.ac;
        let agl = st.alt_agl_ft;
        // best-glide speed until the flare, then the normal threshold speed
        let v_glide = extra_f64(a, "v_glide", a.v_app);
        let mut tgt = lerp_table(agl, &[(30.0, a.v_ref + DEAD_VREF), (120.0, v_glide)]).unwrap_or(v_glide) + 0.5 * self.gust;
        // energy: when low, fly a little faster (better glide ratio); when high, slower
        tgt += if agl > 150.0 { clamp(DEAD_ESPD * g.dev_ft, -3.0, 8.0) } else { 0.0 };
        let pc = self.spd_pitch.update(tgt.max(floor + 4.0), st, dt, -12.0, a.flare_pitch_deg + 2.0);
        self.pitch_cmd = slew(self.pitch_cmd, pc, 3.0, dt);
        c.elevator = Some(self.att.elevator(self.pitch_cmd, st, dt));
        c.throttle = Some(0.0);
        if let Some(trim) = self.att.trim {
            c.trim = Some(trim);
        }
        put(&mut self.status, "vs_cmd", st.vs_fpm);
    }

    // ---- touchdown / rollout

    fn touchdown(&mut self, st: &State, g: &Geo, sim: &mut Option<&mut dyn Sim>) {
        if self.td_t.is_some() && self.phase == LandingPhase::Rollout {
            return;
        }
        let sink = if self.air_vs_prev != 0.0 { -self.air_vs.min(self.air_vs_prev) } else { -self.air_vs };
        let first = self.td_t.is_none();
        self.td_t = Some(st.t);
        self.phase = LandingPhase::Rollout;
        self.brake = 0.0;
        self.att.reset();
        self.pitch_cmd = st.pitch_deg;
        if !first {
            return;
        }
        let hdg_err = geo::wrap180(self.guid.frame.heading() - st.heading_true);
        let s = &mut self.status;
        put(s, "td_sink_fpm", sink.max(0.0));
        put(s, "td_cross_m", g.cross);
        put(s, "td_along_m", g.along);
        put(s, "td_ias", st.ias_kt);
        put(s, "td_pitch", st.pitch_deg);
        put(s, "td_bank", st.bank_deg);
        put(s, "td_hdg_err", hdg_err);
        put(s, "td_t", st.t);
        put(s, "bounces", self.bounces);
        self.grade_metrics();
        if sim.is_some() && self.ac.extra.get("spoilers").map_or(self.ac.v_app >= 110.0, truthy) {
            send(sim, "SPOILERS_ON");
        }
        if let Some(ev) = self.ac.extra.get("reverse_event").and_then(Value::as_str).filter(|e| !e.is_empty()) {
            if send(sim, ev) {
                self.rev_sent = true;
            }
        }
    }

    /// Our own S-grade checklist (sink, centreline, zone, bounce, smooth rollout).
    fn grade_metrics(&mut self) {
        let length = self.guid.frame.rw.length_m;
        let s = &mut self.status;
        let get = |key: &str, default: f64| s.get(key).and_then(Value::as_f64).unwrap_or(default);
        let sink_ok = get("td_sink_fpm", 1e9) <= S_SINK_FPM;
        let cross_ok = get("td_cross_m", 1e9).abs() <= S_CROSS_M;
        let along = get("td_along_m", -1.0);
        let zone_ok = 0.0 <= along && along <= S_ZONE_FRAC * length;
        let bounce_ok = self.bounces == 0;
        put(s, "s_sink_ok", sink_ok);
        put(s, "s_cross_ok", cross_ok);
        put(s, "s_zone_ok", zone_ok);
        put(s, "s_bounce_ok", bounce_ok);
        put(s, "s_ok", sink_ok && cross_ok && zone_ok && bounce_ok);
        put(s, "rollout_cross_max_m", self.roll_cross_max);
        put(s, "rollout_decel_max_ms2", self.roll_decel_max);
    }

    fn rollout(&mut self, st: &State, dt: f64, g: &Geo, sim: &mut Option<&mut dyn Sim>) -> Controls {
        let mut c = Controls::default();
        if !st.on_ground && st.alt_agl_ft > 1.0 {
            // bounced: fly it again
            self.bounces += 1;
            put(&mut self.status, "bounces", self.bounces);
            self.phase = LandingPhase::Flare;
            self.sink_entry = self.td_sink_target + 60.0;
            self.thr_flare = 0.0;
            self.vs_pitch.reset(Some(st));
            self.vs_smooth = st.vs_fpm;
            self.pitch_cmd = st.pitch_deg;
            return self.air(st, dt, g);
        }
        let t = st.t - self.td_t.filter(|&x| x != 0.0).unwrap_or(st.t);
        let along = g.along;
        self.roll_cross_max = self.roll_cross_max.max(g.cross.abs());
        if let Some(prev) = self.roll_gs_prev {
            if dt > 0.0 && t > 1.0 {
                let dec = (prev - st.gs_kt) * geo::KT_TO_MS / dt;
                self.roll_decel_max = self.roll_decel_max.max(dec);
            }
        }
        self.roll_gs_prev = Some(st.gs_kt);
        c.throttle = Some(0.0);
        // directional control
        let hdg_cmd = geo::wrap360(self.guid.frame.heading() - clamp(0.8 * g.cross, -6.0, 6.0));
        let (rud, steer) = self.ground.update(hdg_cmd, st, 0.03, 0.02);
        c.rudder = Some(rud);
        c.steering = Some(steer);
        c.aileron = Some(self.att.aileron(0.0, st));
        // derotate gently, then neutral
        self.pitch_cmd = slew(self.pitch_cmd, 0.0, 1.5, dt);
        c.elevator = Some(if st.pitch_deg > 1.0 { self.att.elevator(self.pitch_cmd, st, dt) } else { 0.0 });
        let nose_down = st.pitch_deg < 2.0 || t > 4.0;
        // brakes: gentle baseline, more if the remaining runway needs it
        let gs_ms = st.gs_kt * geo::KT_TO_MS;
        let rem = (self.guid.frame.rw.length_m - along - 60.0).max(40.0);
        let a_req = gs_ms * gs_ms / (2.0 * rem);
        let mut want = if nose_down { clamp((1.3 * a_req).max(1.8) / 4.5, 0.0, 1.0) } else { 0.0 };
        if t < 1.0 {
            want = 0.0;
        }
        self.brake = slew(self.brake, want, 1.0, dt);
        c.brake_left = Some(self.brake);
        c.brake_right = Some(self.brake);
        if st.gs_kt < 60.0 && self.rev_sent && !self.rev_off {
            if let Some(off) = self.ac.extra.get("reverse_off_event").and_then(Value::as_str).filter(|e| !e.is_empty()) {
                send(sim, off);
            }
            self.rev_off = true;
        }
        if st.gs_kt <= self.ac.v_taxi_kt.max(4.0) && t > 2.0 {
            self.done = true;
            put(&mut self.status, "stopped_along_m", along);
            self.grade_metrics();
        }
        put(&mut self.status, "brake", self.brake);
        c
    }
}
