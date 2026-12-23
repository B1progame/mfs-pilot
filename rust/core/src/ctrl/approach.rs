//! Approach controller (hand flown): arrival path, configuration, stabilisation gate, go-around
//! (port of `mfs_pilot/ctrl/approach.py`).

use crate::ctrl::common::{
    ap_off, bank_for_track, extra_f64, ias_floor, intercept_track, put, track_for_state, turn_lead_m, AttitudeHold,
    RunwayFrame, SpeedPitch, SpeedThrottle, Status, VsPitch, FT, NM,
};
use crate::geo;
use crate::pid::{clamp, slew};
use crate::types::{Aircraft, Controls, Runway, Sim, State, Waypoint};

pub const TCH_FT: f64 = 50.0;

pub fn default_final_fix_nm(ac: &Aircraft) -> f64 {
    extra_f64(ac, "final_fix_nm", if ac.v_app >= 100.0 { 10.0 } else { 7.0 })
}

/// MSL altitude of the glidepath at `along_m` (negative before the threshold).
pub fn glide_alt_ft(ac: &Aircraft, rw: &Runway, along_m: f64) -> f64 {
    rw.elevation_ft + TCH_FT + (-along_m) / FT * ac.glide_deg.to_radians().tan()
}

fn final_fix_m(ac: &Aircraft, final_fix_nm: Option<f64>) -> f64 {
    final_fix_nm.filter(|&d| d != 0.0).unwrap_or_else(|| default_final_fix_nm(ac)) * NM
}

/// Waypoints (lead-in + final fix) to append to the en-route list. The last one is the final fix on
/// the extended centreline; its `alt_ft` is the glidepath intercept altitude (MSL).
pub fn plan_arrival(ac: &Aircraft, rw: &Runway, from_lat: f64, from_lon: f64, final_fix_nm: Option<f64>) -> Vec<Waypoint> {
    let d_f = final_fix_m(ac, final_fix_nm);
    let fr = RunwayFrame::new(rw.clone());
    let (f_lat, f_lon) = fr.point(-d_f, 0.0);
    let ialt = glide_alt_ft(ac, rw, -d_f);
    let wp = |lat, lon, suffix: &str| Waypoint { lat, lon, alt_ft: Some(ialt), name: format!("{}{suffix}", rw.ident) };
    let mut out = Vec::new();
    let brg = geo::bearing_deg(from_lat, from_lon, f_lat, f_lon);
    if geo::wrap180(rw.heading_true - brg).abs() > 50.0 {
        let (_, cross) = fr.locate(from_lat, from_lon);
        let side = if cross >= 0.0 { 1.0 } else { -1.0 }; // + = right of the centreline
        // lead-in point on the same side, back along the outbound side of the fix
        let brg_in = geo::wrap360(rw.heading_true + 180.0 + side * -40.0);
        let (p_lat, p_lon) = geo::offset(f_lat, f_lon, brg_in, 4.0 * NM);
        out.push(wp(p_lat, p_lon, "L"));
    }
    out.push(wp(f_lat, f_lon, "F"));
    out
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Geo {
    pub along: f64,
    pub cross: f64,
    pub d_thr: f64,
    pub cross_eff: f64,
    pub dev_ft: f64,
    pub ils_loc: bool,
    pub ils_gs: bool,
    pub agl: f64,
}

/// Lateral / vertical guidance onto the extended centreline and the glidepath
/// (shared with landing).
#[derive(Debug, Clone)]
pub struct FinalGuidance {
    ac: Aircraft,
    pub frame: RunwayFrame,
    pub use_ils: bool,
}

impl FinalGuidance {
    pub fn new(aircraft: &Aircraft, runway: &Runway, use_ils: bool) -> Self {
        FinalGuidance { ac: aircraft.clone(), frame: RunwayFrame::new(runway.clone()), use_ils }
    }

    pub fn measure(&self, st: &State) -> Geo {
        let rw = &self.frame.rw;
        let (along, cross) = self.frame.locate(st.lat, st.lon);
        let mut g = Geo { along, cross, d_thr: -along, cross_eff: cross, agl: st.alt_agl_ft, ..Geo::default() };
        if self.use_ils && st.nav_loc_valid && st.nav_loc_err_deg.abs() < 12.0 && along < rw.length_m * 0.5 {
            let d_far = (rw.length_m - along).max(300.0);
            g.cross_eff = d_far * st.nav_loc_err_deg.to_radians().tan();
            g.ils_loc = true;
        }
        g.dev_ft = st.alt_msl_ft - glide_alt_ft(&self.ac, rw, along);
        if self.use_ils && st.nav_gs_valid && st.nav_gs_err_deg.abs() < 2.5 && along < 0.0 {
            let dist_m = (g.d_thr + 300.0).hypot(g.cross).max(150.0);
            g.dev_ft = dist_m * st.nav_gs_err_deg.to_radians().tan() / FT;
            g.ils_gs = true;
        }
        g
    }

    pub fn track_cmd(&self, g: &Geo, st: &State) -> f64 {
        let d = g.d_thr.max(0.0);
        let cap = clamp(10.0 + (d - 2000.0) * (30.0 / 6000.0), 8.0, 40.0);
        let look = if d < 1000.0 {
            7.0
        } else if d < 1800.0 {
            10.0
        } else if d < 5000.0 {
            12.0
        } else {
            18.0
        };
        let min_look = if d < 5000.0 { 100.0 } else { 400.0 };
        intercept_track(self.frame.heading(), g.cross_eff, st.gs_kt, look, cap, min_look)
    }

    pub fn nominal_vs(&self, gs_kt: f64) -> f64 {
        -gs_kt.max(30.0) * 101.2686 * self.ac.glide_deg.to_radians().tan()
    }

    pub fn glide_vs(&self, g: &Geo, st: &State) -> f64 {
        let nom = self.nominal_vs(st.gs_kt);
        let vs = nom - 4.0 * clamp(g.dev_ft, -150.0, 250.0);
        clamp(vs, 1.9 * nom, if g.dev_ft < -20.0 { 0.25 * nom.abs() } else { 0.0 })
    }

    pub fn bank_limit(&self, agl: f64) -> f64 {
        let mut lim = 0.8 * self.ac.max_bank_deg;
        if agl < 500.0 {
            lim = lim.min(15.0);
        }
        if agl < 150.0 {
            lim = lim.min(10.0);
        }
        lim
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ApproachOptions {
    pub final_fix_nm: Option<f64>,
    pub gate_agl_ft: f64,
    pub handover_agl_ft: f64,
    pub use_ils: bool,
    pub gust_kt: f64,
}

impl Default for ApproachOptions {
    fn default() -> Self {
        ApproachOptions { final_fix_nm: None, gate_agl_ft: 1000.0, handover_agl_ft: 500.0, use_ils: true, gust_kt: 0.0 }
    }
}

pub struct Approach {
    ac: Aircraft,
    pub guid: FinalGuidance,
    /// Distance of the final fix before the threshold, m.
    pub d_f: f64,
    /// Glidepath intercept altitude, ft MSL.
    pub ialt: f64,
    pub gate_agl: f64,
    pub handover_agl: f64,
    pub gust: f64,
    att: AttitudeHold,
    vs_pitch: VsPitch,
    thr: SpeedThrottle,
    pub done: bool,
    pub go_around: bool,
    pub on_final: bool,
    pub captured: bool,
    pub stage: usize,
    pub status: Status,
    first: bool,
    gate_done: bool,
    pitch_cmd: f64,
    vs_smooth: f64,
    unstable_t: f64,
    vs_avg: f64,
    pub stage_flaps: [f64; 5],
}

impl Approach {
    pub fn new(aircraft: &Aircraft, runway: &Runway, opts: ApproachOptions) -> Self {
        let d_f = final_fix_m(aircraft, opts.final_fix_nm);
        let fa = aircraft.flaps_approach;
        let s_half = if fa >= 0.3 { 0.5 * fa } else { fa };
        let mut status = Status::new();
        put(&mut status, "phase", "transit");
        Approach {
            ac: aircraft.clone(),
            guid: FinalGuidance::new(aircraft, runway, opts.use_ils),
            d_f,
            ialt: glide_alt_ft(aircraft, runway, -d_f),
            gate_agl: opts.gate_agl_ft,
            handover_agl: opts.handover_agl_ft,
            gust: opts.gust_kt,
            att: AttitudeHold::new(aircraft),
            vs_pitch: VsPitch::new(aircraft),
            thr: SpeedThrottle::new(aircraft),
            done: false,
            go_around: false,
            on_final: false,
            captured: false,
            stage: 0,
            status,
            first: true,
            gate_done: false,
            pitch_cmd: 0.0,
            vs_smooth: 0.0,
            unstable_t: 0.0,
            vs_avg: 0.0,
            stage_flaps: [0.0, s_half, fa, fa, aircraft.flaps_landing],
        }
    }

    pub fn arr_speed(&self) -> f64 {
        let a = &self.ac;
        clamp(1.3 * a.v_app, a.v_app + 15.0, a.v_flap_extend - 5.0)
    }

    pub fn speed_target(&self) -> f64 {
        let frac = [1.0, 0.7, 0.45, 0.2, 0.0][self.stage];
        self.ac.v_app + self.gust * 0.5 + (self.arr_speed() - self.ac.v_app) * frac
    }

    fn update_stage(&mut self, st: &State, g: &Geo) {
        let d_nm = g.d_thr.max(0.0) / NM;
        let t_go = g.d_thr.max(0.0) / (st.gs_kt * geo::KT_TO_MS).max(20.0);
        let mut want = 0;
        for (i, (dn, ts)) in [(11.0, 330.0), (8.5, 240.0), (6.5, 180.0), (5.0, 135.0)].into_iter().enumerate() {
            if d_nm <= dn || t_go <= ts {
                want = i + 1;
            }
        }
        let want = want.max(self.stage);
        if want > self.stage {
            // only configure when slow enough (and, for landing flaps, near the target speed)
            let mut ok = st.ias_kt <= self.ac.v_flap_extend - 3.0;
            if want >= 4 {
                ok = ok && st.ias_kt <= self.speed_target() + 12.0;
            }
            if ok {
                self.stage += 1;
            }
        }
    }

    /// Why the approach is not stable, or `None`.
    pub fn stable(&self, st: &State, g: &Geo, strict: bool) -> Option<&'static str> {
        let a = &self.ac;
        let mut tol = 20.0 + 0.0087 * g.d_thr.max(0.0);
        let sink_lim = if strict { 1000.0 } else { 1300.0 };
        if !strict {
            tol *= 2.0;
        }
        if st.ias_kt > a.v_app + (if strict { 10.0 } else { 20.0 }) + self.gust * 0.5 {
            return Some("fast");
        }
        if st.ias_kt < a.v_app - (if strict { 5.0 } else { 10.0 }) {
            return Some("slow");
        }
        // turbulence spikes must not trigger a go-around: judge the 3 s average
        if -self.vs_avg > sink_lim {
            return Some("high sink rate");
        }
        if g.cross_eff.abs() > tol {
            return Some("off centreline");
        }
        if g.dev_ft.abs() > if strict { 150.0 } else { 300.0 } {
            return Some("off glidepath");
        }
        if strict {
            if a.retractable_gear && !st.gear_down {
                return Some("gear not down");
            }
            // a light aircraft lands fine with less flap: never go around just for that
            if a.retractable_gear && st.flaps < a.flaps_landing / 2.0 {
                return Some("flaps not set");
            }
        }
        None
    }

    pub fn step(&mut self, st: &State, dt: f64, sim: Option<&mut dyn Sim>) -> Controls {
        let mut c = Controls::default();
        if self.done {
            return c;
        }
        if self.first {
            self.first = false;
            ap_off(sim, st);
            self.thr.reset();
            self.vs_pitch.reset(Some(st));
            self.pitch_cmd = st.pitch_deg;
            self.vs_smooth = st.vs_fpm;
        }
        let g = self.guid.measure(st);
        let heading = self.guid.frame.heading();
        self.vs_avg = if self.vs_avg == 0.0 {
            st.vs_fpm
        } else {
            self.vs_avg + (st.vs_fpm - self.vs_avg) * (dt / 3.0).min(1.0)
        };
        // lateral
        let (f_lat, f_lon) = self.guid.frame.point(-self.d_f, 0.0);
        let d_fix = geo::distance_m(st.lat, st.lon, f_lat, f_lon);
        let mut brg_f = 0.0;
        if !self.on_final {
            brg_f = geo::bearing_deg(st.lat, st.lon, f_lat, f_lon);
            let dchi = geo::wrap180(heading - brg_f).abs();
            let lead = turn_lead_m(dchi, st.ias_kt, 18.0);
            let near_line = g.cross_eff.abs() < 1.5 * NM && -self.d_f - 1500.0 < g.along && g.along < -1.5 * NM;
            if d_fix <= lead.max(700.0) || near_line {
                self.on_final = true;
            }
        }
        let tcmd = if self.on_final { self.guid.track_cmd(&g, st) } else { brg_f };
        let terr = geo::wrap180(tcmd - track_for_state(st));
        let bank = bank_for_track(terr, st.ias_kt, self.guid.bank_limit(st.alt_agl_ft), 0.30, 3.0);
        c.aileron = Some(self.att.aileron(bank, st));
        // configuration and speed
        self.update_stage(st, &g);
        let spd = self.speed_target();
        if self.stage >= 1 {
            c.flaps = Some(self.stage_flaps[self.stage]);
        }
        let a = &self.ac;
        let (retractable, v_flap_extend, climb_throttle) = (a.retractable_gear, a.v_flap_extend, a.climb_throttle);
        if self.stage >= 3 && retractable && st.ias_kt <= v_flap_extend + 5.0 {
            c.gear = Some(true);
        }
        // vertical
        if self.on_final && !self.captured && g.dev_ft >= -50.0 && g.cross_eff.abs() < 600.0 && g.along > -self.d_f - 800.0
        {
            self.captured = true;
        }
        let vs_cmd = if self.captured {
            self.guid.glide_vs(&g, st)
        } else {
            clamp(3.0 * (self.ialt - st.alt_msl_ft), -1000.0, 500.0)
        };
        self.vs_smooth = slew(self.vs_smooth, vs_cmd, 500.0, dt);
        let mut vs_use = self.vs_smooth;
        let floor = ias_floor(&self.ac, st.flaps);
        if st.ias_kt < floor + 3.0 {
            vs_use = vs_use.min(0.0);
        }
        let mut pc = self.vs_pitch.update(vs_use, st, dt, -10.0, 12.0);
        let thr_ff = if self.stage < 3 { 0.35 } else { 0.4 };
        let mut thr = self.thr.update(spd, st, dt, thr_ff, 0.0, climb_throttle);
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
        // stabilisation gate
        let mut reason = None;
        if self.on_final && !self.gate_done && st.alt_agl_ft <= self.gate_agl {
            self.gate_done = true;
            reason = self.stable(st, &g, true);
            let gate = reason.map_or_else(|| "stable".to_owned(), |r| format!("unstable: {r}"));
            put(&mut self.status, "gate", gate);
        } else if self.gate_done && st.alt_agl_ft > 200.0 {
            let r2 = self.stable(st, &g, false);
            self.unstable_t = if r2.is_some() { self.unstable_t + dt } else { 0.0 };
            if self.unstable_t > 3.0 {
                reason = r2;
            }
        }
        if let Some(reason) = reason {
            self.go_around = true;
            self.done = true;
            put(&mut self.status, "go_around_reason", reason);
        } else if self.on_final && self.gate_done && st.alt_agl_ft <= self.handover_agl {
            self.done = true;
        }
        let s = &mut self.status;
        put(s, "phase", if self.on_final { "final" } else { "transit" });
        put(s, "stage", self.stage);
        put(s, "along_m", g.along);
        put(s, "cross_m", g.cross_eff);
        put(s, "dev_ft", g.dev_ft);
        put(s, "captured", self.captured);
        put(s, "vs_cmd", vs_use);
        put(s, "speed_tgt", spd);
        put(s, "go_around", self.go_around);
        put(s, "done", self.done);
        put(s, "ils", g.ils_loc && g.ils_gs);
        put(s, "agl_ft", st.alt_agl_ft);
        c
    }
}

/// Go-around: full power, rotate to climb attitude, gear up, flaps to the approach stage.
pub struct GoAround {
    ac: Aircraft,
    pub target_agl: f64,
    frame: RunwayFrame,
    att: AttitudeHold,
    spd_pitch: SpeedPitch,
    pub done: bool,
    pub status: Status,
    thr: f64,
    pitch_cmd: f64,
    first: bool,
    pos_t: Option<f64>,
    gear_sent: bool,
    flaps_cmd: f64,
    t0: f64,
    /// AGL at the first step.
    pub base_agl: f64,
    pub v_go: f64,
}

impl GoAround {
    /// Python's default `target_agl_ft` is 2000.
    pub fn new(aircraft: &Aircraft, runway: &Runway, target_agl_ft: f64) -> Self {
        let mut status = Status::new();
        put(&mut status, "phase", "go_around");
        GoAround {
            ac: aircraft.clone(),
            target_agl: target_agl_ft,
            frame: RunwayFrame::new(runway.clone()),
            att: AttitudeHold::new(aircraft),
            spd_pitch: SpeedPitch::new(aircraft),
            done: false,
            status,
            thr: 0.0,
            pitch_cmd: 0.0,
            first: true,
            pos_t: None,
            gear_sent: false,
            flaps_cmd: 0.0,
            t0: 0.0,
            base_agl: 0.0,
            v_go: (aircraft.v_app + 5.0).max(aircraft.v_climb.min(aircraft.v_app + 20.0)),
        }
    }

    pub fn step(&mut self, st: &State, dt: f64, sim: Option<&mut dyn Sim>) -> Controls {
        let mut c = Controls::default();
        if self.done {
            return c;
        }
        if self.first {
            self.first = false;
            ap_off(sim, st);
            self.thr = st.throttle;
            self.pitch_cmd = st.pitch_deg;
            self.t0 = st.t;
            self.base_agl = st.alt_agl_ft;
            self.spd_pitch.reset(Some(st));
            self.flaps_cmd = st.flaps;
        }
        let a = &self.ac;
        let (_, cross) = self.frame.locate(st.lat, st.lon);
        self.thr = slew(self.thr, a.climb_throttle, 0.8, dt);
        c.throttle = Some(self.thr);
        c.brake_left = Some(0.0);
        c.brake_right = Some(0.0);
        // pitch: first rotate to a fixed go-around attitude, then hold speed
        let t = st.t - self.t0;
        let mut pc = if t < 4.0 && st.ias_kt < self.v_go + 10.0 {
            slew(self.pitch_cmd, 8.0, 3.0, dt)
        } else {
            self.spd_pitch.update(self.v_go, st, dt, 2.0, 12.0)
        };
        if st.vs_fpm < 0.0 && st.alt_agl_ft < 300.0 {
            pc = pc.max(st.pitch_deg + 1.0);
        }
        if st.ias_kt < ias_floor(a, st.flaps) {
            pc = pc.min(st.pitch_deg - 1.0);
        }
        self.pitch_cmd = slew(self.pitch_cmd, pc, 4.0, dt);
        c.elevator = Some(self.att.elevator(self.pitch_cmd, st, dt));
        // straight ahead: hold the runway track
        let tcmd = intercept_track(self.frame.heading(), cross, st.gs_kt, 18.0, 15.0, 700.0);
        let terr = geo::wrap180(tcmd - track_for_state(st));
        let bank = bank_for_track(terr, st.ias_kt, a.max_bank_deg.min(10.0), 0.2, 2.0);
        c.aileron = Some(self.att.aileron(bank, st));
        // configuration
        if st.vs_fpm > 200.0 && st.alt_agl_ft > 20.0 {
            let pos_t = *self.pos_t.get_or_insert(st.t);
            if st.t - pos_t > 0.5 {
                if a.retractable_gear && !self.gear_sent {
                    c.gear = Some(false);
                    self.gear_sent = true;
                }
                if st.flaps > a.flaps_approach + 0.01 {
                    self.flaps_cmd = slew(self.flaps_cmd, a.flaps_approach, 0.1, dt);
                    c.flaps = Some(self.flaps_cmd);
                }
            }
        }
        if st.alt_agl_ft > 500.0 && st.ias_kt > a.v_app + 12.0 && st.vs_fpm > 200.0 {
            self.flaps_cmd = slew(self.flaps_cmd, a.flaps_takeoff, 0.05, dt);
            c.flaps = Some(self.flaps_cmd);
        }
        if let Some(trim) = self.att.trim {
            c.trim = Some(trim);
        }
        if st.alt_msl_ft - self.frame.rw.elevation_ft >= self.target_agl {
            self.done = true;
        }
        put(&mut self.status, "phase", "go_around");
        put(&mut self.status, "agl_ft", st.alt_agl_ft);
        put(&mut self.status, "cross_m", cross);
        put(&mut self.status, "ias", st.ias_kt);
        put(&mut self.status, "done", self.done);
        c
    }
}
