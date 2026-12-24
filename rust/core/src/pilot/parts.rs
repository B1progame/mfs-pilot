//! Start/shutdown step runner and the engine-out glide (`_Sequence`, `GlideController`).

use serde_json::{json, Value};

use super::services::PilotSim;
use crate::ctrl::common::{
    ap_off, bank_for_track, extra_f64, intercept_track, put, track_for_state, AttitudeHold, RunwayFrame, SpeedPitch,
    Status,
};
use crate::geo;
use crate::types::{Aircraft, Controls, Runway, Sim, State};

/// Runs profile start/shutdown steps with sim-time waits.
pub(super) struct Sequence {
    steps: Vec<Value>,
    i: usize,
    pub next_t: Option<f64>,
}

impl Sequence {
    pub fn new(steps: Vec<Value>) -> Self {
        Sequence { steps, i: 0, next_t: None }
    }

    pub fn finished(&self) -> bool {
        self.i >= self.steps.len()
    }

    fn skip<S: PilotSim>(sim: &mut S, step: &Value) -> bool {
        let cond = &step["skip_if"];
        let Some(var) = cond["var"].as_str() else { return false };
        let Some(v) = sim.read_var(var, cond["unit"].as_str().unwrap_or("number")) else { return false };
        cond["gte"].as_f64().is_some_and(|x| v >= x)
            || cond["lte"].as_f64().is_some_and(|x| v <= x)
            || cond["eq"].as_f64().is_some_and(|x| (v - x).abs() < 1e-6)
    }

    pub fn tick<S: PilotSim>(&mut self, sim: &mut S, t: f64) {
        if self.finished() {
            return;
        }
        if t < *self.next_t.get_or_insert(t) {
            return;
        }
        let step = self.steps[self.i].clone();
        self.i += 1;
        if !Self::skip(sim, &step) {
            let value = step["value"].as_f64();
            // A failing step is not fatal: the retry logic notices a dead engine.
            if let Some(name) = step["event"].as_str() {
                let _ = sim.event(name, value.map(|v| v as i64));
            } else if let Some(var) = step["var"].as_str() {
                let _ = sim.set_var(var, value.unwrap_or(0.0), step["unit"].as_str().unwrap_or("number"));
            } else if let Some(name) = step["input_event"].as_str() {
                sim.input_event(name, value.unwrap_or(1.0));
            }
        }
        self.next_t = Some(t + step["wait"].as_f64().unwrap_or(0.0));
    }
}

pub(super) fn auto_start() -> Vec<Value> {
    vec![
        json!({"event": "TOGGLE_MASTER_BATTERY", "value": null, "wait": 0.5,
               "skip_if": {"var": "ELECTRICAL MASTER BATTERY", "unit": "bool", "gte": 0.5}}),
        json!({"event": "ENGINE_AUTO_START", "value": null, "wait": 12.0,
               "skip_if": {"var": "GENERAL ENG COMBUSTION:1", "unit": "bool", "gte": 0.5}}),
        json!({"event": "AVIONICS_MASTER_SET", "value": 1, "wait": 1.0}),
    ]
}

pub(super) fn auto_shutdown() -> Vec<Value> {
    vec![
        json!({"event": "PARKING_BRAKE_SET", "value": 1, "wait": 0.3}),
        json!({"event": "ENGINE_AUTO_SHUTDOWN", "value": null, "wait": 5.0}),
    ]
}

/// Power-off glide to a runway: best-glide speed with pitch, track to the centreline, flaps and gear
/// late, then hand over to the landing controller. UNVERIFIED live.
pub struct GlideController {
    ac: Aircraft,
    rw: Runway,
    frame: RunwayFrame,
    att: AttitudeHold,
    spd: SpeedPitch,
    pub handover: f64,
    pub v_bg: f64,
    pub done: bool,
    pub status: Status,
    first: bool,
    pitch: Option<f64>,
    orbit: bool,
}

impl GlideController {
    pub fn new(ac: &Aircraft, rw: &Runway) -> Self {
        let mut status = Status::new();
        put(&mut status, "phase", "glide");
        GlideController {
            ac: ac.clone(),
            rw: rw.clone(),
            frame: RunwayFrame::new(rw.clone()),
            att: AttitudeHold::new(ac),
            spd: SpeedPitch::new(ac),
            handover: 90.0,
            v_bg: extra_f64(ac, "v_best_glide", (1.4 * ac.v_stall_clean).max(ac.v_ref + 6.0)),
            done: false,
            status,
            first: true,
            pitch: None,
            orbit: false,
        }
    }

    pub fn step(&mut self, st: &State, dt: f64, sim: Option<&mut dyn Sim>) -> Controls {
        let mut c = Controls { throttle: Some(0.0), ..Controls::default() };
        if self.done {
            return c;
        }
        if self.first {
            self.first = false;
            ap_off(sim, st); // the AP would hold altitude and stall an engine-out aircraft
            self.spd.reset(Some(st));
            self.pitch = Some(st.pitch_deg);
        }
        let (al, cr) = self.frame.locate(st.lat, st.lon);
        let d_thr = -al;
        let agl = st.alt_agl_ft;
        let ratio = extra_f64(&self.ac, "glide_ratio", if self.ac.v_cruise < 160.0 { 9.0 } else { 12.0 });
        let need_ft = d_thr.hypot(cr).max(300.0) / geo::M_PER_FT / ratio;
        let excess = agl - need_ft;
        if !self.orbit && excess > 900.0 && agl > 800.0 && d_thr < 7000.0 {
            self.orbit = true;
        } else if self.orbit && (excess < 300.0 || agl < 700.0) {
            self.orbit = false;
        }
        let tcmd = if self.orbit {
            geo::wrap360(st.heading_true + 40.0) // circle to dump altitude
        } else if d_thr > 1500.0 && cr.abs() > 150.0 {
            let aim = self.frame.point(-1200.0, 0.0);
            geo::bearing_deg(st.lat, st.lon, aim.0, aim.1)
        } else {
            intercept_track(self.rw.heading_true, cr, st.gs_kt, 12.0, 30.0, 300.0)
        };
        let bank = bank_for_track(
            geo::wrap180(tcmd - track_for_state(st)),
            st.ias_kt,
            self.ac.max_bank_deg.min(20.0),
            0.30,
            3.0,
        );
        c.aileron = Some(self.att.aileron(bank, st));
        let pc = self.spd.update(self.v_bg, st, dt, -10.0, 6.0);
        let pitch = match self.pitch {
            None => pc,
            Some(p) => p + (pc - p).min(4.0 * dt).max(-4.0 * dt),
        };
        self.pitch = Some(pitch);
        c.elevator = Some(self.att.elevator(pitch, st, dt));
        if self.att.trim.is_some() {
            c.trim = self.att.trim;
        }
        if self.ac.retractable_gear && agl < 1500.0 {
            c.gear = Some(true);
        }
        if agl < 500.0 || (self.orbit && agl < 2500.0) {
            c.flaps = Some(self.ac.flaps_approach);
        }
        if agl <= self.handover {
            self.done = true;
        }
        put(&mut self.status, "phase", "glide");
        put(&mut self.status, "d_thr_m", d_thr);
        put(&mut self.status, "cross_m", cr);
        put(&mut self.status, "agl_ft", agl);
        put(&mut self.status, "v_bg", self.v_bg);
        put(&mut self.status, "excess_ft", excess);
        put(&mut self.status, "orbit", self.orbit);
        c
    }
}
