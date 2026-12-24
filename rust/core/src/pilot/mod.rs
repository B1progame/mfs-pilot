//! The orchestrator that flies a whole flight (port of `mfs_pilot/pilot.py`):
//! PREFLIGHT -> ENGINE_START -> TAXI_OUT -> TAKEOFF -> CLIMB/CRUISE/DESCENT -> APPROACH -> LANDING
//! -> ROLLOUT -> TAXI_IN -> SHUTDOWN -> DONE. Only the active controller writes controls each tick;
//! the [`SafetyMonitor`] may override.
//!
//! Differences from Python: no threads (radio and airport search block the tick), and the "mind"
//! explanations and the dashboard's flight progress are not ported. Radio, dashboard,
//! airports, weather and terrain are traits in [`services`].

mod parts;
mod phases;
mod rate;
pub mod services;

use std::collections::VecDeque;
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::{json, Map, Value};

pub use parts::GlideController;
pub use rate::{RateCtx, RatePolicy};
use services::*;

use crate::ctrl::approach::{Approach, ApproachOptions, GoAround};
use crate::ctrl::common::{RunwayFrame, NM};
use crate::ctrl::enroute::{Enroute, Mode, Options as EnrouteOptions};
use crate::ctrl::landing::{Landing, LandingOptions};
use crate::ctrl::takeoff::Takeoff;
use crate::ctrl::taxi::TaxiController;
use crate::geo;
use crate::logbook::{self, Logbook};
use crate::mind::{Ctx, Mind};
use crate::progress::FlightProgress;
use crate::nav::taxi_graph::TaxiGraph;
use crate::safety::SafetyMonitor;
use crate::sim::Capabilities;
use crate::types::{Aircraft, Controls, Phase, Plan, Runway, Sim, SimResult, State, Waypoint};
use rate::{AIR_PHASES, GROUND_PHASES};

pub const STOP_STAGES: [&str; 5] = ["engine_start", "taxi_out", "takeoff", "climb", "cruise"];

/// Everything optional about a flight (the keyword arguments of the Python `Pilot`).
pub struct PilotOptions {
    pub graph: Option<Arc<TaxiGraph>>,
    pub arr_graph: Option<Arc<TaxiGraph>>,
    /// Press Enter in the game (welcome / announce).
    pub intercom: Option<Box<dyn FnMut()>>,
    pub atc: Option<Box<dyn Atc>>,
    pub prompts: Option<Box<dyn Prompts>>,
    pub bus: Option<Box<dyn Bus>>,
    pub airports: Option<Box<dyn AirportSource>>,
    pub weather: Option<Box<dyn Weather>>,
    pub terrain: Option<Box<dyn Terrain>>,
    pub rate: RatePolicy,
    pub logger: Logbook,
    pub safety: Option<SafetyMonitor>,
    pub dt: f64,
    /// "off", "yield" or "pause".
    pub takeover: String,
    pub emergency_runways: Vec<Runway>,
    /// Alternate runway after too many go-arounds.
    pub divert_hook: Option<Box<dyn FnMut(&State, &Runway) -> Option<Runway>>>,
    pub max_go_arounds: u32,
    pub hard_go_around_limit: u32,
    pub max_sim_s: f64,
    pub caps: Option<Capabilities>,
    pub taxi_in: bool,
    /// 0 = as fast as possible, 1 = real time.
    pub realtime: f64,
    pub publish_hz: f64,
    pub write_note: bool,
    pub notes_dir: Option<std::path::PathBuf>,
    pub stop_after: Option<String>,
    pub weather_rules: WeatherRules,
}

impl Default for PilotOptions {
    fn default() -> Self {
        PilotOptions {
            graph: None,
            arr_graph: None,
            intercom: None,
            atc: None,
            prompts: None,
            bus: None,
            airports: None,
            weather: None,
            terrain: None,
            rate: RatePolicy::default(),
            logger: Logbook::disabled(),
            safety: None,
            dt: 0.05,
            takeover: "off".into(),
            emergency_runways: Vec::new(),
            divert_hook: None,
            max_go_arounds: 2,
            hard_go_around_limit: 6,
            max_sim_s: 8.0 * 3600.0,
            caps: None,
            taxi_in: true,
            realtime: 0.0,
            publish_hz: 10.0,
            write_note: true,
            notes_dir: None,
            stop_after: None,
            weather_rules: WeatherRules::default(),
        }
    }
}

/// The single active airborne controller.
pub enum Ctl {
    Takeoff(Takeoff),
    Enroute(Enroute),
    Approach(Approach),
    GoAround(GoAround),
    Landing(Landing),
    Glide(GlideController),
}

impl Ctl {
    fn step(&mut self, st: &State, dt: f64, sim: &mut dyn Sim) -> SimResult<Controls> {
        Ok(match self {
            Ctl::Takeoff(c) => c.step(st, dt, Some(sim)),
            Ctl::Enroute(c) => c.step(st, dt, Some(sim))?,
            Ctl::Approach(c) => c.step(st, dt, Some(sim)),
            Ctl::GoAround(c) => c.step(st, dt, Some(sim)),
            Ctl::Landing(c) => c.step(st, dt, Some(sim)),
            Ctl::Glide(c) => c.step(st, dt, Some(sim)),
        })
    }

    fn done(&self) -> bool {
        match self {
            Ctl::Takeoff(c) => c.done,
            Ctl::Enroute(c) => c.done,
            Ctl::Approach(c) => c.done,
            Ctl::GoAround(c) => c.done,
            Ctl::Landing(c) => c.done,
            Ctl::Glide(c) => c.done,
        }
    }

    pub fn status(&self) -> &Map<String, Value> {
        match self {
            Ctl::Takeoff(c) => &c.status,
            Ctl::Enroute(c) => &c.status,
            Ctl::Approach(c) => &c.status,
            Ctl::GoAround(c) => &c.status,
            Ctl::Landing(c) => &c.status,
            Ctl::Glide(c) => &c.status,
        }
    }

    fn go_around(&self) -> bool {
        match self {
            Ctl::Approach(c) => c.go_around,
            Ctl::Landing(c) => c.go_around,
            _ => false,
        }
    }

    fn uses_ap(&self) -> bool {
        matches!(self, Ctl::Enroute(c) if c.mode == Mode::Ap)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct FlightSummary {
    pub ok: bool,
    pub reason: String,
    pub phase: Phase,
    pub sim_s: f64,
    pub touchdown: Map<String, Value>,
    pub go_arounds: u32,
    pub log_path: Option<std::path::PathBuf>,
    pub alerts: Vec<String>,
    pub crashed: bool,
}

pub(super) struct DivertFound {
    cand: Option<Candidate>,
    radio: String,
    emergency: bool,
    asked: Vec<(String, String)>,
}

pub struct Pilot<S: PilotSim> {
    pub sim: S,
    pub ac: Aircraft,
    pub plan: Plan,
    pub o: PilotOptions,
    pub safety: SafetyMonitor,
    pub dep_rw: Runway,
    pub arr_rw: Runway,
    pub phase: Phase,
    pub sub: &'static str,
    pub state: Option<State>,
    pub ctl: Option<Ctl>,
    pub taxi: Option<TaxiController>,
    pub go_arounds: u32,
    pub engine_out: bool,
    pub diverting: bool,
    /// (icao, runway, radio answer)
    pub divert_result: Option<(Option<String>, Option<String>, String)>,
    pub touchdown: Map<String, Value>,
    pub reason: String,
    pub ok: bool,
    pub alerts: Vec<String>,
    pub hand_fly: bool,
    pub ap_ok: bool,
    pub yielded: bool,
    pub stage_complete: bool,
    pub sim_elapsed: f64,
    pub note_path: Option<std::path::PathBuf>,

    divert_req: Option<bool>,
    divert_found: Option<DivertFound>,
    clearance_runway: Option<String>,
    clearance_taxiways: Vec<String>,
    taxi_name: &'static str,
    hold_t: f64,
    takeoff_wait: f64,
    axes: [f64; 3],
    breakaway_t: f64,
    terrain_unknown: bool,
    frozen_key: Option<(f64, f64, f64)>,
    frozen_t: f64,
    assigned_ft: Option<f64>,
    said: u32,
    say_t: f64,
    last_pub: Option<Instant>,
    cmd_paused: bool,
    setup_sent: bool,
    prev: Option<State>,
    last_t: Option<f64>,
    phase_t: f64,
    taxi_queue: VecDeque<(&'static str, Vec<(f64, f64)>)>,
    taxi_stuck_t: f64,
    taxi_replans: u32,
    eng_off_t: f64,
    td_done: bool,
    seq: Option<parts::Sequence>,
    start_attempt: u32,
    engine_ok_t: Option<f64>,
    last_cmd: Controls,
    wp_i: usize,
    disc_tries: u32,
    yoke_t: f64,
    takeover_hits: u32,
    takeover_quiet_t: Option<f64>,
    lineup_asked: bool,
    rate_urgent_until: f64,
    rate_set_t: f64,
    rate_info: Value,
    sim_paused_by_us: bool,
    pause_reason: String,
    eng_alarmed: bool,
    wx_checked: bool,
    baro_next: f64,
    baro_fails: u32,
    begun: bool,
    /// The words for the dashboard.
    pub mind: Mind,
    progress: Option<FlightProgress>,
    wind: Option<(f64, f64)>,
}

impl<S: PilotSim> Pilot<S> {
    pub fn new(sim: S, aircraft: Aircraft, plan: Plan, mut o: PilotOptions) -> Result<Self, String> {
        if let Some(stage) = &o.stop_after {
            if !STOP_STAGES.contains(&stage.as_str()) {
                return Err(format!("stop_after must be one of {STOP_STAGES:?}"));
            }
        }
        if o.arr_graph.is_none() && plan.origin == plan.destination {
            o.arr_graph = o.graph.clone();
        }
        let safety = o.safety.take().unwrap_or_else(|| SafetyMonitor::new(&aircraft));
        Ok(Pilot {
            dep_rw: plan.dep_runway.clone(),
            arr_rw: plan.arr_runway.clone(),
            sim,
            ac: aircraft,
            plan,
            o,
            safety,
            phase: Phase::Preflight,
            sub: "",
            state: None,
            ctl: None,
            taxi: None,
            go_arounds: 0,
            engine_out: false,
            diverting: false,
            divert_result: None,
            touchdown: Map::new(),
            reason: String::new(),
            ok: false,
            alerts: Vec::new(),
            hand_fly: false,
            ap_ok: true,
            yielded: false,
            stage_complete: false,
            sim_elapsed: 0.0,
            note_path: None,
            divert_req: None,
            divert_found: None,
            clearance_runway: None,
            clearance_taxiways: Vec::new(),
            taxi_name: "",
            hold_t: 0.0,
            takeoff_wait: 0.0,
            axes: [0.0; 3],
            breakaway_t: 0.0,
            terrain_unknown: false,
            frozen_key: None,
            frozen_t: 0.0,
            assigned_ft: None,
            said: 0,
            say_t: 0.0,
            last_pub: None,
            cmd_paused: false,
            setup_sent: false,
            prev: None,
            last_t: None,
            phase_t: 0.0,
            taxi_queue: VecDeque::new(),
            taxi_stuck_t: 0.0,
            taxi_replans: 0,
            eng_off_t: 0.0,
            td_done: false,
            seq: None,
            start_attempt: 0,
            engine_ok_t: None,
            last_cmd: Controls::default(),
            wp_i: 0,
            disc_tries: 0,
            yoke_t: -1e9,
            takeover_hits: 0,
            takeover_quiet_t: None,
            lineup_asked: false,
            rate_urgent_until: -1.0,
            rate_set_t: -1e9,
            rate_info: json!({}),
            sim_paused_by_us: false,
            pause_reason: String::new(),
            eng_alarmed: false,
            wx_checked: false,
            baro_next: -1e18,
            baro_fails: 0,
            begun: false,
            mind: Mind::default(),
            progress: None,
            wind: None,
        })
    }

    // ================================================================== controllers
    fn make_enroute(&self, waypoints: &[Waypoint], cruise_alt_ft: f64, end_alt_ft: Option<f64>) -> Ctl {
        let opts = EnrouteOptions {
            ap_available: self.ap_ok,
            dest_elev_ft: self.arr_rw.elevation_ft,
            end_alt_ft,
            ..EnrouteOptions::default()
        };
        Ctl::Enroute(Enroute::new(&self.ac, waypoints, cruise_alt_ft, opts))
    }

    fn make_approach(&self) -> Ctl {
        // While diverting the radios are still on the old ILS.
        let opts = ApproachOptions { use_ils: !self.diverting, ..ApproachOptions::default() };
        Ctl::Approach(Approach::new(&self.ac, &self.arr_rw, opts))
    }

    fn make_landing(&self) -> Ctl {
        let opts = LandingOptions { use_ils: !self.diverting, ..LandingOptions::default() };
        Ctl::Landing(Landing::new(&self.ac, &self.arr_rw, opts))
    }

    fn make_glide(&self) -> Ctl {
        Ctl::Glide(GlideController::new(&self.ac, &self.arr_rw))
    }

    // ================================================================== helpers
    fn now(&self) -> f64 {
        self.state.as_ref().map_or(0.0, |s| s.t)
    }

    fn event(&mut self, name: &str, kw: Value) {
        let mut rec = Map::new();
        rec.insert("phase".into(), self.phase.as_str().into());
        if let Value::Object(m) = &kw {
            rec.extend(m.clone());
        }
        self.o.logger.event(self.now(), name, Value::Object(rec));
        self.mind.on_event(name, &kw);
        if name == "rate" {
            return;
        }
        if let Some(bus) = &mut self.o.bus {
            let level = match name {
                "safety" | "go_around" | "engine_failure" | "takeover" | "timeout" | "taxi_stuck" | "retry"
                | "disconnect" | "divert" => "warn",
                "abort" | "crash" => "error",
                _ => "info",
            };
            let mut text = name.replace('_', " ");
            if let Some(m) = kw.as_object().filter(|m| !m.is_empty()) {
                let fields: Vec<String> = m
                    .iter()
                    .filter(|(k, v)| *k != "caps" && !v.is_null())
                    .map(|(k, v)| format!("{k}={}", v.as_str().map_or_else(|| v.to_string(), str::to_string)))
                    .collect();
                text = format!("{text}: {}", fields.join(", "));
            }
            bus.push_event(level, &text.chars().take(200).collect::<String>());
        }
    }

    fn push(&mut self, level: &str, text: &str) {
        if let Some(bus) = &mut self.o.bus {
            bus.push_event(level, text);
        }
    }

    fn alarm(&mut self, key: &str, level: &str, text: &str, sound: bool) {
        if let Some(bus) = &mut self.o.bus {
            bus.raise_alarm(key, level, text, sound);
        }
    }

    fn clear_alarm(&mut self, key: &str) {
        if let Some(bus) = &mut self.o.bus {
            bus.clear_alarm(key);
        }
    }

    pub fn goto(&mut self, phase: Phase, reason: &str) {
        if phase == self.phase || self.stage_reached(Some(phase), false) {
            return;
        }
        let t = self.now();
        self.o.logger.phase(t, self.phase, phase, reason);
        let why = if reason.is_empty() { String::new() } else { format!(" ({reason})") };
        self.push("info", &format!("Phase: {}{why}", phase.as_str()));
        self.phase = phase;
        self.phase_t = 0.0;
        self.sub = "";
        if matches!(phase, Phase::Takeoff | Phase::Approach | Phase::Landing | Phase::TaxiIn) {
            self.o.rate.force_one(t);
        }
    }

    /// `stop_after`: true when the requested test stage just finished; the pilot then holds (ground)
    /// or releases the controls (airborne) and the flight ends cleanly.
    fn stage_reached(&mut self, next: Option<Phase>, agl_hit: bool) -> bool {
        let Some(stage) = self.o.stop_after.clone() else { return false };
        if self.stage_complete || matches!(self.phase, Phase::Done | Phase::Abort) {
            return false;
        }
        let hit = (agl_hit && stage == "takeoff")
            || match stage.as_str() {
                "engine_start" => self.phase == Phase::EngineStart && next == Some(Phase::TaxiOut),
                "taxi_out" => self.phase == Phase::TaxiOut && next == Some(Phase::Takeoff),
                "climb" => next == Some(Phase::Cruise),
                "cruise" => self.phase == Phase::Cruise && next == Some(Phase::Descent),
                _ => false,
            };
        if !hit {
            return false;
        }
        self.stage_complete = true;
        if self.state.as_ref().is_some_and(|s| s.on_ground) {
            let _ = self.sim.apply(&hold());
        }
        self.event("stage_complete", json!({"stage": stage}));
        self.push("info", "Test stage complete, you are in control");
        self.ok = true;
        self.reason = format!("test stage complete: {stage}");
        let t = self.now();
        self.o.logger.phase(t, self.phase, Phase::Done, &self.reason);
        self.phase = Phase::Done;
        self.phase_t = 0.0;
        true
    }

    fn abort(&mut self, reason: &str) {
        self.reason = reason.to_string();
        self.event("abort", json!({"reason": reason}));
        self.goto(Phase::Abort, reason);
    }

    fn finish(&mut self, ok: bool, reason: &str) {
        self.ok = ok;
        self.reason = reason.to_string();
        self.goto(Phase::Done, reason);
    }

    /// The game ignored Enter: answer through the ATC window.
    pub fn ack_by_atc(&mut self, note: &mut dyn FnMut(&str)) {
        match &mut self.o.atc {
            Some(atc) if !self.yielded && !self.cmd_paused && !self.diverting => {
                atc.acknowledge(note);
            }
            _ => note("ATC window not used (no radio, paused or diverting)"),
        }
    }

    /// Keep the altimeter on the local pressure (1013 from 18000 ft, like the game's B key).
    fn altimeter(&mut self, st: &State) -> SimResult<()> {
        if st.paused || st.t < self.baro_next {
            return Ok(());
        }
        self.baro_next = st.t + 20.0;
        let get = |k: &str| st.raw.get(k).and_then(Value::as_f64);
        let (Some(slp), Some(cur)) = (get("slp"), get("baro")) else { return Ok(()) };
        if !(850.0..=1085.0).contains(&slp) {
            return Ok(());
        }
        let want = if st.alt_msl_ft >= 18000.0 { 1013.25 } else { slp };
        if (cur - want).abs() < 0.7 {
            if self.baro_fails > 0 {
                self.clear_alarm("altimeter");
            }
            self.baro_fails = 0;
            return Ok(());
        }
        if self.baro_fails >= 4 {
            self.baro_next = st.t + 120.0;
            self.alarm(
                "altimeter",
                "warn",
                "Höhenmesser lässt sich nicht einstellen. Bitte im Spiel die Taste B drücken.",
                true,
            );
        }
        // First the game's own "set altimeter", if that changed nothing the exact value (millibar * 16).
        if self.baro_fails % 2 == 0 {
            self.sim.event("BAROMETRIC", None)?;
        } else {
            self.sim.event("KOHLSMAN_SET", Some((want * 16.0).round_ties_even() as i64))?;
        }
        if self.baro_fails < 4 {
            self.baro_next = st.t + 3.0;
        }
        self.baro_fails += 1;
        Ok(())
    }

    fn ask_atc(&mut self, goal: &str) {
        let Some(atc) = &mut self.o.atc else { return };
        match atc.request(goal) {
            Err(e) => {
                let t = self.now();
                self.o.logger.error(t, &format!("atc {goal}: {e}"), "");
            }
            Ok(heard) => {
                self.event("atc", json!({"goal": goal, "text": heard.as_ref().map(|c| &c.text)}));
                self.mind.on_atc(goal, heard.as_ref().map(|c| c.text.as_str()));
                if let Some(c) = heard {
                    if c.runway.is_some() {
                        self.clearance_runway = c.runway;
                    }
                    if !c.taxiways.is_empty() {
                        self.clearance_taxiways = c.taxiways;
                    }
                }
            }
        }
    }

    // ================================================================== public loop
    fn begin(&mut self) {
        if self.begun {
            return;
        }
        self.begun = true;
        self.mind.attach(&self.plan);
        if let Some(bus) = &mut self.o.bus {
            bus.set_plan(&self.plan);
            let (mode, user_rate) = bus.rate_settings();
            if let Some(m) = mode.filter(|m| m == "auto" || m == "manual") {
                self.o.rate.mode = m;
            }
            if let Some(r) = user_rate.filter(|r| *r != 0.0) {
                self.o.rate.user_rate = r;
            }
        }
    }

    pub fn run(&mut self, max_wall_s: Option<f64>) -> FlightSummary {
        let start = Instant::now();
        self.begin();
        self.o.logger.meta(json!({
            "aircraft": self.ac.name, "origin": self.plan.origin, "destination": self.plan.destination,
            "dep_runway": self.dep_rw.ident, "arr_runway": self.arr_rw.ident,
            "cruise_alt_ft": self.plan.cruise_alt_ft,
        }));
        while !matches!(self.phase, Phase::Done | Phase::Abort) && !self.yielded {
            if let Err(e) = self.step() {
                // Leave the aircraft safe, then report.
                let t = self.now();
                self.o.logger.error(t, &e.to_string(), "");
                self.abort(&e.to_string());
                break;
            }
            if max_wall_s.is_some_and(|m| start.elapsed().as_secs_f64() > m) {
                self.abort("wall-clock limit");
            }
            if self.sim_elapsed > self.o.max_sim_s {
                self.abort("sim-time limit");
            }
        }
        self.finalize();
        self.summary()
    }

    fn finalize(&mut self) {
        if self.phase == Phase::Abort && self.state.as_ref().is_some_and(|s| s.on_ground) {
            let _ = self.sim.apply(&hold());
        }
        if self.sim_paused_by_us {
            self.pause_sim(false);
            self.sim_paused_by_us = false;
        }
        if self.state.as_ref().is_some_and(|s| (s.sim_rate - 1.0).abs() > 1e-6) {
            let _ = self.sim.set_sim_rate(1.0);
        }
        if let Some(st) = self.state.clone() {
            self.publish(&st);
        }
        let ended = if self.ok { "Flight finished: " } else { "Flight ended: " };
        let text = format!("{ended}{}", self.reason);
        self.push(if self.ok { "info" } else { "error" }, &text);
        let t = self.now();
        let kw = json!({"reason": self.reason, "phase": self.phase.as_str(), "go_arounds": self.go_arounds});
        self.o.logger.end(t, if self.ok { "ok" } else { "failed" }, kw);
        self.o.logger.close();
        self.write_note(&Map::new());
    }

    /// Flight note (never fails). Career passes `extra` later to rewrite it with credits and grade.
    pub fn write_note(&mut self, extra: &Map<String, Value>) {
        let Some(log) = self.o.logger.path.clone().filter(|_| self.o.write_note) else { return };
        let notes = self.o.notes_dir.clone();
        let Some(p) = logbook::write_flight_note(&log, notes.as_deref(), extra, self.note_path.as_deref()) else {
            return;
        };
        self.note_path = Some(p.clone());
        if let (Some(_), Ok((_, info))) = (&self.o.bus, logbook::build_flight_note(&log, extra)) {
            let name = p.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
            self.push("info", &format!("Flight note: {} ({name})", info.verdict));
        }
    }

    pub fn summary(&self) -> FlightSummary {
        FlightSummary {
            ok: self.ok,
            reason: self.reason.clone(),
            phase: self.phase,
            sim_s: self.sim_elapsed,
            touchdown: self.touchdown.clone(),
            go_arounds: self.go_arounds,
            log_path: self.o.logger.path.clone(),
            alerts: self.alerts.clone(),
            crashed: self.state.as_ref().is_some_and(|s| s.crashed),
        }
    }

    // ================================================================== one tick
    pub fn step(&mut self) -> SimResult<Phase> {
        let Some(st) = self.read() else { return Ok(self.phase) };
        let prev = self.prev.clone();
        let mut dt = self.o.dt;
        if let Some(last) = self.last_t.filter(|l| st.t > *l) {
            dt = (st.t - last).max(0.005).min(1.0);
        }
        self.last_t = Some(st.t);
        self.state = Some(st.clone());
        if prev.is_none() {
            self.begin();
        }
        if self.o.bus.is_some() {
            self.handle_commands();
            if self.yielded {
                self.publish(&st);
                return Ok(self.phase);
            }
            if self.cmd_paused {
                self.publish(&st);
                self.sim.tick(self.o.dt)?;
                if self.o.realtime > 0.0 {
                    sleep(self.o.dt / self.o.realtime);
                }
                return Ok(self.phase);
            }
        }
        if st.paused {
            self.sim.tick(self.o.dt)?;
            return Ok(self.phase);
        }
        self.sim_elapsed += dt;
        self.phase_t += dt;
        if st.crashed {
            self.event("crash", json!({}));
            self.abort("crashed");
            return Ok(self.phase);
        }
        self.altimeter(&st)?;
        self.detect_touchdown(prev.as_ref(), &st);
        self.engine_watch(&st, dt);
        self.check_emergencies(&st);
        self.divert_tick(&st)?;
        self.terrain_tick(&st);
        if self.o.stop_after.as_deref() == Some("takeoff")
            && matches!(self.phase, Phase::Takeoff | Phase::Climb)
            && !st.on_ground
            && st.alt_agl_ft >= 500.0
        {
            self.stage_reached(None, true);
        }
        if self.frozen(&st, dt) {
            // The game hangs or shows a dialog: send nothing.
        } else if !matches!(self.phase, Phase::Done | Phase::Abort) && !self.takeover_pause(&st) {
            let mut cmd = self.fly(&st, dt)?;
            let hand = !(st.ap_master && self.ctl.as_ref().is_some_and(Ctl::uses_ap));
            let sr = self.safety.check(&st, self.phase, Some(&cmd), hand);
            for a in &sr.alerts {
                self.alerts.push(a.clone());
                self.event("safety", json!({"alert": a}));
            }
            if sr.overrides {
                cmd = cmd.merged(&sr.controls);
                if st.sim_rate > 1.0 + 1e-6 {
                    self.emergency("safety", "Safety override at a high sim rate, lowered to 1x", false);
                }
                self.o.rate.force_one(st.t);
            }
            if sr.go_around && matches!(self.phase, Phase::Approach | Phase::Landing) && !st.on_ground {
                self.go_around("safety");
            }
            self.check_phase_timeout();
            self.takeover_check(&st);
            self.centre_released_axes(&mut cmd);
            self.sim.apply(&cmd)?;
            self.last_cmd = cmd;
            self.manage_rate(&st)?;
        }
        self.o.logger.sample(&st, self.phase, false);
        let ctl = self.active_status();
        if let Some(s) = ctl.as_ref().filter(|s| !s.is_empty()) {
            self.o.logger.status(st.t, self.phase, s);
        }
        if !matches!(self.phase, Phase::Done | Phase::Abort) {
            let empty = Map::new();
            self.o.logger.command(st.t, self.phase, &st, &self.last_cmd, ctl.as_ref().unwrap_or(&empty));
        }
        self.prev = Some(st.clone());
        self.publish(&st);
        self.sim.tick(self.o.dt)?;
        if self.o.realtime > 0.0 {
            sleep(self.o.dt * st.sim_rate.max(1.0) / self.o.realtime);
        }
        Ok(self.phase)
    }

    /// Really pause or unpause the simulator.
    fn pause_sim(&mut self, on: bool) {
        if self.sim.event("PAUSE_SET", Some(i64::from(on))).is_err() {
            let _ = self.sim.event(if on { "PAUSE_ON" } else { "PAUSE_OFF" }, None);
        }
    }

    fn resume(&mut self) {
        self.cmd_paused = false;
        if self.sim_paused_by_us {
            self.pause_sim(false);
            self.sim_paused_by_us = false;
        }
        self.pause_reason.clear();
        self.o.rate.user_rate = self.o.rate.user_rate.min(1.0); // come back slowly after an emergency
        let t = self.now();
        self.o.rate.force_one(t);
        for k in ["emergency", "engine_failure", "safety"] {
            self.clear_alarm(k);
        }
    }

    fn terrain_tick(&mut self, st: &State) {
        if !matches!(self.phase, Phase::Climb | Phase::Cruise | Phase::Descent) {
            return;
        }
        let (Some(terrain), Some(Ctl::Enroute(ctl))) = (&mut self.o.terrain, &mut self.ctl) else { return };
        let mut courses = vec![st.track_true];
        if let Some(wp) = ctl.waypoint() {
            let want = geo::bearing_deg(st.lat, st.lon, wp.lat, wp.lon);
            if geo::wrap180(want - st.track_true).abs() > 10.0 {
                courses.push(want);
            }
        }
        let floor = terrain.floor_ft(st.lat, st.lon, st.t, &courses);
        let failed = terrain.failed();
        let raised = floor > ctl.floor_ft && floor > st.alt_msl_ft - 200.0;
        ctl.floor_ft = floor;
        if raised {
            self.event("terrain", json!({"safe_ft": floor}));
        }
        if failed && !self.terrain_unknown {
            self.terrain_unknown = true;
            self.event("terrain_unknown", json!({}));
        }
    }

    /// Position and heading unchanged although the sim reports speed: no live data any more.
    fn frozen(&mut self, st: &State, dt: f64) -> bool {
        let key = (st.lat, st.lon, st.heading_true);
        self.frozen_t = if Some(key) == self.frozen_key && st.gs_kt > 1.0 { self.frozen_t + dt } else { 0.0 };
        self.frozen_key = Some(key);
        if self.frozen_t < 12.0 {
            return false;
        }
        if self.frozen_t - dt < 12.0 {
            self.emergency(
                "sim_frozen",
                "Der Simulator liefert keine neuen Daten (Fehlermeldung oder Haenger im Spiel?). Der Pilot \
                 sendet nichts, bis wieder Daten kommen.",
                false,
            );
        }
        true
    }

    /// Back to 1x at once, optionally pause the sim and tell the user.
    fn emergency(&mut self, key: &str, text: &str, pause: bool) {
        let _ = self.sim.set_sim_rate(1.0);
        self.o.rate.user_rate = self.o.rate.user_rate.min(1.0);
        let t = self.now();
        self.o.rate.force_one(t);
        let mut text = text.to_string();
        if pause && !self.sim_paused_by_us {
            self.pause_sim(true);
            self.sim_paused_by_us = true;
            self.cmd_paused = true;
            self.pause_reason = text.clone();
            text.push_str(" (simulator paused, press Resume)");
        }
        self.alarm(key, if pause { "critical" } else { "warn" }, &text, true);
        self.event("emergency", json!({"key": key, "text": text, "paused": pause}));
    }

    fn check_emergencies(&mut self, st: &State) {
        if self.engine_out && !self.eng_alarmed && !st.on_ground {
            self.eng_alarmed = true;
            self.emergency("engine_failure", "Engine failure, gliding to the nearest runway", st.sim_rate > 1.0 + 1e-6);
        }
    }

    fn handle_commands(&mut self) {
        let Some(bus) = &mut self.o.bus else { return };
        for (name, v) in bus.pop_commands() {
            let number = v.as_f64().or_else(|| v.as_str().and_then(|s| s.parse().ok()));
            match name.as_str() {
                "pause" => {
                    if !self.cmd_paused {
                        self.cmd_paused = true;
                        self.pause_sim(true);
                        self.sim_paused_by_us = true;
                        self.pause_reason = "paused by you".into();
                    }
                }
                "resume" => self.resume(),
                "divert" => {
                    self.request_divert(false);
                }
                "stop" => self.abort("stopped from dashboard"),
                "kill" => {
                    self.reason = "killed from dashboard".into();
                    self.yielded = true; // controls are simply released
                }
                "set_sim_rate_max" => self.o.rate.max_rate = number.unwrap_or(self.o.rate.max_rate),
                "set_sim_rate" => {
                    if self.o.rate.mode != "unlocked" {
                        self.o.rate.mode = "manual".into();
                    }
                    self.o.rate.user_rate = number.unwrap_or(self.o.rate.user_rate);
                    self.o.rate.last_change = -1e9;
                }
                "rate_mode" => {
                    self.o.rate.mode = v.as_str().unwrap_or_default().to_string();
                    if self.o.rate.mode == "auto" {
                        self.clear_alarm("rate_forced");
                        self.clear_alarm("rate_warning");
                    }
                }
                "skip_to_phase" => {
                    let target = v.as_str().and_then(|s| match s.to_lowercase().as_str() {
                        "taxi_out" => Some(Phase::TaxiOut),
                        "takeoff" => Some(Phase::Takeoff),
                        "taxi_in" => Some(Phase::TaxiIn),
                        "shutdown" => Some(Phase::Shutdown),
                        _ => None,
                    });
                    match target {
                        Some(t) if GROUND_PHASES.contains(&self.phase) => {
                            if t == Phase::Takeoff {
                                self.ctl = None;
                            }
                            self.goto(t, "skipped from dashboard");
                        }
                        _ if v.is_null() && self.phase == Phase::TaxiOut && self.sub == "drive" => {}
                        _ => {
                            let text = format!("skip to {v} not possible in {}", self.phase.as_str());
                            self.push("warn", &text);
                        }
                    }
                }
                _ => {}
            }
        }
    }

    fn publish(&mut self, st: &State) {
        if self.o.bus.is_none() {
            return;
        }
        let over = matches!(self.phase, Phase::Done | Phase::Abort);
        if !over && self.last_pub.is_some_and(|t| t.elapsed().as_secs_f64() < 1.0 / self.o.publish_hz) {
            return;
        }
        self.last_pub = Some(Instant::now());
        self.mind_update(st);
        let mut extra = json!({
            "go_arounds": self.go_arounds, "engine_out": self.engine_out, "sub": self.sub,
            "paused_cmd": self.cmd_paused, "sim_elapsed_s": logbook::round_to(self.sim_elapsed, 1),
            "touchdown": if self.touchdown.is_empty() { Value::Null } else { self.touchdown.clone().into() },
            "pause_reason": self.pause_reason,
        });
        if !self.setup_sent {
            self.setup_sent = true;
            extra["connection"] = "connected".into();
            extra["aircraft"] = self.ac.name.clone().into();
            extra["profile"] = self.ac.name.clone().into();
            extra["capabilities"] = json!(self.o.caps);
        }
        let status = self.active_status();
        let mut rate = json!({
            "mode": self.o.rate.mode, "user_rate": self.o.rate.user_rate, "actual": st.sim_rate,
            "paused_reason": self.pause_reason, "auto_max": self.o.rate.max_rate,
        });
        if let (Some(r), Some(i)) = (rate.as_object_mut(), self.rate_info.as_object()) {
            r.extend(i.clone());
        }
        if let Some(bus) = &mut self.o.bus {
            bus.publish(st, self.phase, status.as_ref(), extra);
            bus.set_rate_state(rate);
            bus.set_mind(self.mind.snapshot());
        }
        let progress = self.progress.get_or_insert_with(|| FlightProgress::new(&self.plan, &self.arr_rw, &self.dep_rw));
        progress.arr_rw = self.arr_rw.clone();
        let value = progress.update(st, self.phase, st.sim_rate);
        if let Some(bus) = &mut self.o.bus {
            bus.set_progress(value);
        }
    }

    fn mind_update(&mut self, st: &State) {
        let status = self.active_status().unwrap_or_default();
        let paused = if self.cmd_paused && self.pause_reason == "paused by you" { "pause.cmd" } else { &self.pause_reason };
        let ctx = Ctx {
            ac: &self.ac,
            plan: &self.plan,
            dep_rw: &self.dep_rw,
            arr_rw: &self.arr_rw,
            sub: self.sub,
            ap_ok: (self.wx_checked || self.phase != Phase::Preflight).then_some(self.ap_ok),
            engine_out: self.engine_out,
            manual: self.yielded || self.takeover_quiet_t.is_some(),
            go_arounds: self.go_arounds,
            rate: &self.rate_info,
            safety_alerts: &self.alerts,
            paused_reason: paused,
            start_attempt: self.start_attempt,
            reason: &self.reason,
            wind: self.wind,
        };
        self.mind.update(st, self.phase, &status, &ctx);
    }

    pub fn active_status(&self) -> Option<Map<String, Value>> {
        if matches!(self.phase, Phase::TaxiOut | Phase::TaxiIn) {
            match serde_json::to_value(self.taxi.as_ref()?.status()) {
                Ok(Value::Object(m)) => Some(m),
                _ => None,
            }
        } else {
            self.ctl.as_ref().map(|c| c.status().clone())
        }
    }

    fn read(&mut self) -> Option<State> {
        match self.sim.read() {
            Ok(st) => {
                self.disc_tries = 0;
                Some(st)
            }
            Err(e) => {
                self.disc_tries += 1;
                let t = self.now();
                self.o.logger.event(t, "disconnect", json!({"n": self.disc_tries, "err": e.to_string()}));
                if self.disc_tries > 8 {
                    self.abort("sim disconnected");
                    return None;
                }
                sleep((0.5 * 2f64.powi(self.disc_tries as i32)).min(10.0));
                let _ = self.sim.reconnect(); // a failure shows up at the next read
                None
            }
        }
    }

    // ================================================================== generic checks
    fn check_phase_timeout(&mut self) {
        use Phase::*;
        let limit = match self.phase {
            Preflight => 60.0,
            EngineStart => 400.0,
            TaxiOut | TaxiIn => 2400.0,
            Takeoff => 300.0,
            Climb | Descent => 3600.0,
            Cruise => 6.0 * 3600.0,
            Approach => 1500.0,
            Landing => 600.0,
            Shutdown => 200.0,
            _ => return,
        };
        // "blocked": waiting for the user to taxi, no time limit.
        if self.phase_t <= limit || self.sub == "blocked" {
            return;
        }
        self.event("timeout", json!({"limit": limit}));
        match self.phase {
            TaxiIn => self.goto(Shutdown, "taxi-in timeout"),
            Preflight | EngineStart | TaxiOut | Takeoff => {
                let why = format!("{} timeout", self.phase.as_str());
                self.abort(&why);
            }
            Shutdown => self.finish(true, "shutdown timeout (engine may still run)"),
            _ => self.phase_t = 0.0, // airborne: never give up flying, just record it
        }
    }

    fn detect_touchdown(&mut self, prev: Option<&State>, st: &State) {
        let Some(prev) = prev.filter(|_| !self.td_done) else { return };
        if !prev.on_ground && st.on_ground && matches!(self.phase, Phase::Approach | Phase::Landing) {
            let (along, cross) = RunwayFrame::new(self.arr_rw.clone()).locate(st.lat, st.lon);
            let td = json!({
                "sink_fpm": (-prev.vs_fpm).max(0.0), "ias_kt": st.ias_kt, "pitch": st.pitch_deg,
                "bank": st.bank_deg, "along_m": along, "cross_m": cross,
                "hdg_err": geo::wrap180(self.arr_rw.heading_true - st.heading_true),
            });
            self.touchdown = td.as_object().cloned().unwrap_or_default();
            self.td_done = true;
            self.o.logger.touchdown(st.t, td);
            self.push_touchdown();
        }
    }

    fn push_touchdown(&mut self) {
        let get = |k: &str| self.touchdown.get(k).and_then(Value::as_f64).unwrap_or(0.0);
        let text = format!(
            "Touchdown: sink {:.0} fpm, {:.0} kt, {:.1} m off centre",
            get("sink_fpm"),
            get("ias_kt"),
            get("cross_m")
        );
        self.push("info", &text);
    }

    fn engine_watch(&mut self, st: &State, dt: f64) {
        if !AIR_PHASES.contains(&self.phase) || st.on_ground || st.engine_running {
            self.eng_off_t = 0.0;
            return;
        }
        self.eng_off_t += dt;
        if self.eng_off_t > 3.0 && !self.engine_out {
            self.engine_out = true;
            self.event("engine_failure", json!({"engines": self.ac.engines, "agl": st.alt_agl_ft}));
            if self.ac.engines <= 1 {
                self.engine_out_landing(st);
            }
        }
    }

    fn engine_out_landing(&mut self, st: &State) {
        let dist = |r: &Runway| geo::distance_m(st.lat, st.lon, r.threshold_lat, r.threshold_lon);
        let rw = [&self.arr_rw, &self.dep_rw]
            .into_iter()
            .chain(self.o.emergency_runways.iter())
            .min_by(|a, b| dist(a).total_cmp(&dist(b)))
            .cloned()
            .unwrap_or_else(|| self.arr_rw.clone());
        let d_nm = dist(&rw) / NM;
        self.arr_rw = rw;
        let _ = self.sim.event("ENGINE_AUTO_START", None); // one restart attempt, harmless otherwise
        self.ctl = Some(self.make_glide());
        self.td_done = false;
        self.o.rate.force_one(st.t);
        let why = format!("engine failure: glide to {} ({d_nm:.1} nm)", self.arr_rw.ident);
        self.goto(Phase::Approach, &why);
        self.sub = "glide";
    }

    // ================================================================== rate management
    fn time_to_tod(&self, st: &State) -> f64 {
        let d = geo::distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon);
        let loss_ft = (st.alt_msl_ft - self.arr_rw.elevation_ft - 2000.0).max(0.0);
        let descent_m = loss_ft / 1000.0 * 3.0 * NM + 5.0 * NM;
        (d - descent_m) / (st.gs_kt.max(40.0) * geo::KT_TO_MS)
    }

    fn turn_pending(&mut self, st: &State) -> bool {
        let wps = &self.plan.waypoints;
        if wps.is_empty() {
            return false;
        }
        while self.wp_i < wps.len() - 1
            && geo::distance_m(st.lat, st.lon, wps[self.wp_i].lat, wps[self.wp_i].lon) < 2.0 * NM
        {
            self.wp_i += 1;
        }
        let wp = &wps[self.wp_i.min(wps.len() - 1)];
        let tgo = geo::distance_m(st.lat, st.lon, wp.lat, wp.lon) / (st.gs_kt.max(40.0) * geo::KT_TO_MS);
        let next =
            wps.get(self.wp_i + 1).map_or((self.arr_rw.threshold_lat, self.arr_rw.threshold_lon), |n| (n.lat, n.lon));
        let c1 = geo::bearing_deg(st.lat, st.lon, wp.lat, wp.lon);
        let c2 = geo::bearing_deg(wp.lat, wp.lon, next.0, next.1);
        (geo::wrap180(c2 - c1).abs() > self.o.rate.turn_deg && tgo < self.o.rate.turn_lookahead_s)
            || geo::wrap180(c1 - st.track_true).abs() > 12.0
    }

    fn rate_ctx(&mut self, st: &State) -> RateCtx {
        let ap_mode = self.ctl.as_ref().is_some_and(Ctl::uses_ap);
        let enroute = matches!(self.phase, Phase::Climb | Phase::Cruise | Phase::Descent);
        let tod = matches!(self.phase, Phase::Climb | Phase::Cruise).then(|| self.time_to_tod(st));
        let fin = enroute.then(|| {
            let d = geo::distance_m(st.lat, st.lon, self.arr_rw.threshold_lat, self.arr_rw.threshold_lon);
            (d - self.o.rate.final_lead_nm * NM) / (st.gs_kt.max(40.0) * geo::KT_TO_MS)
        });
        RateCtx {
            ap_engaged: st.ap_master && ap_mode,
            hand_fly: !ap_mode,
            turn_pending: self.phase == Phase::Cruise && self.turn_pending(st),
            time_to_tod_s: tod,
            time_to_final_s: fin,
            atc_pending: false, // radio calls are synchronous here
            recent_go_around: st.t < self.rate_urgent_until,
            engine_out: self.engine_out,
            diverting: self.diverting,
            taxi_fast: self.taxi_fast(st),
        }
    }

    /// Rolling straight with room ahead: the sim may run faster.
    fn taxi_fast(&self, st: &State) -> bool {
        if !matches!(self.phase, Phase::TaxiOut | Phase::TaxiIn) || self.sub != "drive" || st.gs_kt < 3.0 {
            return false;
        }
        let Some(s) = self.taxi.as_ref().map(TaxiController::status) else { return false };
        s.heading_err_deg.abs() < 8.0
            && s.xtk_m.abs() < 2.0
            && s.remaining_m > 60.0
            && s.target_kt >= 0.95 * self.ac.v_taxi_kt
    }

    fn manage_rate(&mut self, st: &State) -> SimResult<()> {
        let x = self.rate_ctx(st);
        let (cap, why) = self.o.rate.safety_cap(st, self.phase, &x);
        let (engine_out, diverting) = (self.engine_out, self.diverting);
        let urgent_go_around = st.t < self.rate_urgent_until;
        let phase = self.phase;
        let pol = &mut self.o.rate;
        let mut forced = false;
        let mut want = 1.0;
        let urgent = engine_out || diverting || urgent_go_around;
        let mut eff;
        if pol.mode == "unlocked" && matches!(phase, Phase::Climb | Phase::Cruise | Phase::Descent) && !urgent {
            // The user lifted the advisory limits; approach, ground and emergencies still slow down.
            eff = RatePolicy::snap(if pol.user_rate > 1.0 { pol.user_rate } else { pol.max_rate });
        } else if pol.mode == "manual" || pol.mode == "unlocked" {
            want = RatePolicy::snap(pol.user_rate);
            if want > cap + 1e-6 {
                eff = RatePolicy::floor(cap);
                forced = true;
            } else {
                eff = want;
            }
            let dwell = if x.taxi_fast { 4.0 } else { pol.min_dwell_s };
            if eff > st.sim_rate + 1e-6 && !forced && st.t - pol.last_change < dwell {
                eff = st.sim_rate; // a hazard just passed: wait before speeding up again
            }
        } else {
            let climbing = matches!(phase, Phase::Climb | Phase::Descent) && x.ap_engaged;
            if x.taxi_fast && !urgent {
                eff = 2.0;
            } else if !(phase == Phase::Cruise || climbing) || urgent {
                eff = 1.0;
                pol.force_one(st.t);
            } else {
                eff = pol.target(st, phase, &x, false);
            }
            eff = eff.min(RatePolicy::floor(cap));
        }
        if (eff - st.sim_rate).abs() > 1e-6 && (eff < st.sim_rate || st.t - self.rate_set_t >= 1.5) {
            self.sim.set_sim_rate(eff)?;
            self.rate_set_t = st.t;
            if eff > st.sim_rate {
                self.o.rate.last_change = st.t;
            }
            self.o.rate.current = eff;
            let reason = if forced { why.clone() } else { self.o.rate.mode.clone() };
            self.event("rate", json!({"rate": eff, "why": reason}));
        }
        self.rate_info = json!({"target": eff, "cap": cap, "cap_reason": why, "forced": forced});
        if self.o.bus.is_none() {
            return Ok(());
        }
        if forced {
            let text = format!("Sim rate lowered from {want}x to {eff}x: {why}");
            self.alarm("rate_forced", "warn", &text, true);
        } else {
            self.clear_alarm("rate_forced");
        }
        let warn = if self.o.rate.mode == "manual" && !forced {
            self.o.rate.lead_warning(st.sim_rate, x.time_to_tod_s, x.time_to_final_s)
        } else {
            String::new()
        };
        if warn.is_empty() {
            self.clear_alarm("rate_warning");
        } else {
            let text = format!("Sim rate {}x: {warn}", st.sim_rate);
            self.alarm("rate_warning", "warn", &text, false);
        }
        Ok(())
    }

    // ================================================================== user takeover (optional)
    fn takeover_check(&mut self, st: &State) {
        if self.o.takeover == "off"
            || matches!(self.phase, Phase::Preflight | Phase::EngineStart | Phase::TaxiOut)
            || st.t - self.yoke_t < 1.0
        {
            return;
        }
        self.yoke_t = st.t;
        if st.ap_master && self.ctl.as_ref().is_some_and(Ctl::uses_ap) {
            return; // the AP may move the yoke itself
        }
        let x = self.sim.read_var("YOKE X POSITION", "percent over 100");
        let y = self.sim.read_var("YOKE Y POSITION", "percent over 100");
        let (Some(x), Some(y)) = (x, y) else { return };
        let ax = self.last_cmd.aileron.unwrap_or(0.0);
        let ey = self.last_cmd.elevator.unwrap_or(0.0);
        let off = (x - ax).abs() > 0.5 || (-y - ey).abs().min((y - ey).abs()) > 0.5;
        self.takeover_hits = if off { self.takeover_hits + 1 } else { 0 };
        if self.takeover_hits >= 3 {
            self.event("takeover", json!({"x": x, "y": y}));
            if self.o.takeover == "yield" {
                self.reason = "user takeover".into();
                self.yielded = true;
            } else {
                self.takeover_quiet_t = Some(st.t);
            }
        }
    }

    fn takeover_pause(&mut self, st: &State) -> bool {
        let Some(since) = self.takeover_quiet_t else { return false };
        if st.t - since > 10.0 {
            self.takeover_quiet_t = None;
            self.takeover_hits = 0;
            self.event("takeover_end", json!({}));
            return false;
        }
        true
    }

    /// An axis keeps its last value in the sim: send centre once when we stop steering it.
    fn centre_released_axes(&mut self, cmd: &mut Controls) {
        for (axis, last) in [&mut cmd.elevator, &mut cmd.aileron, &mut cmd.rudder].into_iter().zip(&mut self.axes) {
            if axis.is_none() && *last != 0.0 {
                *axis = Some(0.0);
            }
            if let Some(v) = *axis {
                *last = v;
            }
        }
    }
}

/// Stopped: idle, both brakes.
fn hold() -> Controls {
    Controls { throttle: Some(0.0), brake_left: Some(1.0), brake_right: Some(1.0), ..Controls::default() }
}

fn sleep(seconds: f64) {
    std::thread::sleep(Duration::from_secs_f64(seconds.max(0.0)));
}
