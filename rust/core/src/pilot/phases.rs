//! The `_ph_*` handlers, emergency landing, go-around and taxi planning.

use serde_json::{json, Value};

use super::parts::{auto_shutdown, auto_start, Sequence};
use super::services::*;
use super::{hold, Ctl, DivertFound, Pilot, AIR_PHASES};
use crate::ctrl::approach::{default_final_fix_nm, glide_alt_ft, plan_arrival, GoAround};
use crate::ctrl::common::{extra_f64, RunwayFrame, NM};
use crate::ctrl::enroute::{max_descent_for, FlightPhase};
use crate::ctrl::takeoff::Takeoff;
use crate::ctrl::taxi::TaxiController;
use crate::geo;
use crate::nav::taxi_graph::{fillet_latlon, norm_name, TaxiGraph};
use crate::types::{Controls, Phase, Runway, SimResult, State, Waypoint};

fn parked() -> Controls {
    Controls { parking_brake: Some(false), ..Controls::default() }
}

impl<S: PilotSim> Pilot<S> {
    pub(super) fn fly(&mut self, st: &State, dt: f64) -> SimResult<Controls> {
        Ok(match self.phase {
            Phase::Preflight => self.ph_preflight(st),
            Phase::EngineStart => self.ph_engine_start(st),
            Phase::TaxiOut => self.ph_taxi_out(st, dt),
            Phase::Takeoff => self.ph_takeoff(st, dt)?,
            Phase::Climb | Phase::Cruise | Phase::Descent => self.ph_enroute(st, dt)?,
            Phase::Approach => self.ph_approach(st, dt)?,
            Phase::Landing => self.ph_landing(st, dt)?,
            Phase::Rollout => self.ph_rollout(st, dt)?,
            Phase::TaxiIn => self.ph_taxi_in(st, dt),
            Phase::Shutdown => self.ph_shutdown(st),
            Phase::Done | Phase::Abort => Controls::default(),
        })
    }

    fn step_ctl(&mut self, st: &State, dt: f64) -> SimResult<Controls> {
        match &mut self.ctl {
            Some(c) => c.step(st, dt, &mut self.sim),
            None => Err("no active controller in this phase".into()),
        }
    }

    fn ctl_done(&self) -> bool {
        self.ctl.as_ref().is_some_and(Ctl::done)
    }

    fn ctl_value(&self, key: &str) -> Option<&Value> {
        self.ctl.as_ref().and_then(|c| c.status().get(key))
    }

    fn ctl_text(&self, key: &str, default: &str) -> String {
        self.ctl_value(key).and_then(Value::as_str).unwrap_or(default).to_string()
    }

    // ---------------------------------------------------------------- PREFLIGHT
    fn ph_preflight(&mut self, st: &State) -> Controls {
        if self.o.caps.is_none() {
            self.o.caps = self.sim.capabilities();
        }
        self.ap_ok = self.o.caps.as_ref().map_or(self.ac.has_gps_ap, |c| c.ap_available);
        self.hand_fly = !self.ap_ok;
        if !self.wx_checked {
            let kw = json!({"ap": self.ap_ok, "caps": self.o.caps, "on_ground": st.on_ground, "fuel": st.fuel_gal});
            self.event("preflight", kw);
        }
        if st.on_ground && self.o.weather_rules.check {
            match self.preflight_weather(st, false) {
                "wait" if !st.engine_running => {
                    return Controls { parking_brake: Some(true), throttle: Some(0.0), ..Controls::default() };
                }
                "wait" | "abort" => return Controls::default(),
                _ => {}
            }
        } else if !st.on_ground {
            self.preflight_weather(st, true);
        }
        if !st.on_ground {
            // Airborne start (the user is already flying): join the enroute, never start by descending.
            let alt = if st.alt_ind_ft != 0.0 { st.alt_ind_ft } else { st.alt_msl_ft };
            let here = 100.0 * (alt / 100.0).round_ties_even();
            self.plan.cruise_alt_ft = (100.0 * (self.plan.cruise_alt_ft / 100.0).round_ties_even()).max(here);
            self.enter_enroute(st, true);
            self.goto(Phase::Cruise, "airborne start");
            return Controls::default();
        }
        if st.fuel_gal <= 0.01 && !st.engine_running {
            self.abort("no fuel");
            return Controls::default();
        }
        self.goto(Phase::EngineStart, "preflight ok");
        if st.gs_kt < 1.0 && !st.engine_running {
            Controls { parking_brake: Some(true), throttle: Some(0.0), ..Controls::default() }
        } else {
            Controls::default()
        }
    }

    /// No terrain data: at a mountain destination stay at least 4000 ft above it until the arrival.
    fn raise_cruise_for_high_field(&mut self) {
        let elev = self.arr_rw.elevation_ft;
        let safe = 500.0 * ((elev + 4000.0) / 500.0).ceil();
        if elev > 3000.0 && self.plan.cruise_alt_ft < safe {
            self.plan.cruise_alt_ft = safe;
            self.event("cruise_raised", json!({"cruise_ft": safe}));
        }
    }

    /// Weather, route and fuel check: "ok", "wait" or "abort".
    fn preflight_weather(&mut self, st: &State, airborne: bool) -> &'static str {
        let rules = self.o.weather_rules.clone();
        if self.wx_checked && self.phase_t % rules.poll_s > self.o.dt * 1.5 && self.phase_t > self.o.dt * 2.0 {
            return "wait";
        }
        let first = !self.wx_checked;
        self.wx_checked = true;
        let report = match &mut self.o.weather {
            Some(w) => Some(w.assess(&mut self.sim, &self.ac, &self.plan, &rules)),
            None => None,
        };
        let mut steps = [
            ("weather", "skipped", "no weather data".to_string()),
            ("route", "pending", String::new()),
            ("fuel", "pending", String::new()),
            ("engine", "pending", "starts next".to_string()),
        ];
        let mut go = report.as_ref().map_or(Go::Yes, |r| r.go);
        let reasons = report.as_ref().map_or_else(String::new, |r| r.reasons.join("; "));
        if let Some(w) = report.as_ref().filter(|w| w.valid) {
            self.wind = Some((w.wind_dir, w.wind_kt));
            let (state, verdict) = match go {
                Go::Yes => ("ok", "go"),
                Go::Caution => ("warn", "caution"),
                Go::No => ("fail", "no-go"),
            };
            steps[0] = ("weather", state, format!("{verdict}: {}", reasons.chars().take(160).collect::<String>()));
            if first {
                let text = format!(
                    "Weather {verdict}: wind {:.0}/{:.0} kt, vis {:.0} km; {reasons}",
                    w.wind_dir,
                    w.wind_kt,
                    w.visibility_m / 1000.0
                );
                self.push(if go == Go::Yes { "info" } else { "warn" }, &text);
                let kw = json!({"go": verdict, "reasons": reasons, "wind_kt": w.wind_kt,
                                "wind_dir": w.wind_dir, "v_app_add": w.v_app_add});
                self.event("weather", kw);
            }
        }
        // Someone is watching: warn and try it anyway instead of cancelling.
        if go == Go::No && !airborne && self.o.bus.is_some() && rules.warn_only {
            self.event("weather_override", json!({"reasons": reasons}));
            let text = format!("Riskanter Flug, der Pilot versucht es trotzdem: {reasons}");
            self.alarm("risk", "warn", &text, true);
            go = Go::Caution;
        }
        if !airborne && rules.warn_only {
            self.raise_cruise_for_high_field();
        }
        if go == Go::No && !airborne {
            self.checklist(&steps);
            if rules.wait_for_weather && self.phase_t <= rules.wait_max_s {
                if first {
                    self.push("warn", "Waiting for the weather to improve");
                }
                return "wait";
            }
            self.abort(&format!("weather no-go: {reasons}"));
            return "abort";
        }
        // route and fuel
        let mut points = vec![(self.dep_rw.threshold_lat, self.dep_rw.threshold_lon)];
        points.extend(self.plan.waypoints.iter().map(|w| (w.lat, w.lon)));
        points.push((self.arr_rw.threshold_lat, self.arr_rw.threshold_lon));
        let dist_nm: f64 =
            points.windows(2).map(|p| geo::distance_m(p[0].0, p[0].1, p[1].0, p[1].1)).sum::<f64>() / 1852.0;
        steps[1] = (
            "route",
            "ok",
            format!(
                "{} to {}, {dist_nm:.0} nm, {} waypoints",
                self.plan.origin,
                self.plan.destination,
                self.plan.waypoints.len()
            ),
        );
        let burn = extra_f64(&self.ac, "fuel_burn_gph", 0.0);
        steps[2] = if burn != 0.0 {
            let need = (dist_nm / self.ac.v_cruise.max(1.0) + 0.75) * burn;
            let state = if st.fuel_gal >= need { "ok" } else { "warn" };
            ("fuel", state, format!("{:.0} gal, need about {need:.0}", st.fuel_gal))
        } else {
            let state = if st.fuel_gal > 0.01 || st.engine_running { "ok" } else { "fail" };
            ("fuel", state, format!("{:.0} gal", st.fuel_gal))
        };
        self.checklist(&steps);
        // Approach speed additive for gusts and headwind.
        let add = report.as_ref().filter(|r| r.valid).map_or(0.0, |r| r.v_app_add);
        if add > 0.0 && !self.ac.extra.contains_key("v_app_add") {
            let add = add.min((self.ac.v_flap_extend - 5.0 - self.ac.v_app).max(0.0));
            self.ac.v_app += add;
            self.ac.v_ref += add;
            self.ac.extra.insert("v_app_add".into(), add.into());
            self.event("approach_speed", json!({"add_kt": add, "v_app": self.ac.v_app}));
        }
        "ok"
    }

    fn checklist(&mut self, items: &[(&'static str, &'static str, String)]) {
        self.mind.set_preflight(items);
        if let Some(bus) = &mut self.o.bus {
            bus.set_preflight(items);
        }
    }

    // ---------------------------------------------------------------- ENGINE START
    fn start_steps(&self) -> Vec<Value> {
        if self.start_attempt >= 1 {
            let mut steps = vec![json!({"event": "ENGINE_AUTO_START", "value": null, "wait": 10.0})];
            if let Some(more) = self.ac.extra.get("start_fallback").and_then(Value::as_array) {
                steps.extend(more.iter().cloned());
            }
            steps
        } else if self.ac.start_sequence.is_empty() {
            auto_start()
        } else {
            self.ac.start_sequence.clone()
        }
    }

    fn ph_engine_start(&mut self, st: &State) -> Controls {
        let mut c = Controls { throttle: Some(0.0), ..Controls::default() };
        if st.engine_running {
            if self.engine_ok_t.is_none() {
                self.engine_ok_t = Some(st.t);
                self.event("engine_running", json!({}));
            }
            c.mixture = Some(1.0);
            if st.t - self.engine_ok_t.unwrap_or(st.t) > 3.0 {
                self.goto(Phase::TaxiOut, "engine running");
            }
            return c;
        }
        if self.seq.is_none() {
            self.seq = Some(Sequence::new(self.start_steps()));
        }
        let Some(seq) = &mut self.seq else { return c };
        seq.tick(&mut self.sim, st.t);
        let verify = extra_f64(&self.ac, "start_verify_s", 45.0);
        if seq.finished() && st.t - seq.next_t.unwrap_or(st.t) > verify {
            self.start_attempt += 1;
            self.event("retry", json!({"what": "engine start", "attempt": self.start_attempt}));
            if self.start_attempt > 2 {
                self.abort("engine did not start");
                return c;
            }
            self.seq = Some(Sequence::new(self.start_steps()));
        }
        c
    }

    // ---------------------------------------------------------------- TAXI OUT
    fn taxi_radius(&self) -> f64 {
        extra_f64(&self.ac, "turn_radius_m", 15.0)
    }

    /// Nearest taxi node, preferring one ahead of the aircraft within 150 m.
    fn start_node(g: &TaxiGraph, st: &State) -> Option<i64> {
        let mut best: Option<(f64, i64)> = None;
        for n in g.nodes().iter().filter(|n| n.kind == "point") {
            let (id, lat, lon) = (n.id, n.lat, n.lon);
            let d = geo::distance_m(st.lat, st.lon, lat, lon);
            if d > 400.0 {
                continue;
            }
            let brg = geo::bearing_deg(st.lat, st.lon, lat, lon);
            let behind = d > 15.0 && geo::wrap180(brg - st.heading_true).abs() > 100.0;
            let score = d + if behind { 150.0 } else { 0.0 };
            if best.is_none_or(|(b, _)| score < b) {
                best = Some((score, id));
            }
        }
        best.map(|(_, id)| id).or_else(|| g.nearest_node(st.lat, st.lon, None).map(|n| n.0))
    }

    fn lined_up(&self, st: &State) -> bool {
        let (al, cr) = RunwayFrame::new(self.dep_rw.clone()).locate(st.lat, st.lon);
        cr.abs() <= (self.dep_rw.width_m / 2.0).min(8.0)
            && (-40.0..=400.0).contains(&al)
            && geo::wrap180(self.dep_rw.heading_true - st.heading_true).abs() <= 12.0
    }

    fn runway_tail_points(&self) -> [(f64, f64); 2] {
        let frame = RunwayFrame::new(self.dep_rw.clone());
        [frame.point(30.0, 0.0), frame.point(70.0, 0.0)]
    }

    /// Queue of (name, path); empty when already lined up.
    fn plan_taxi_out(&mut self, st: &State) -> Vec<(&'static str, Vec<(f64, f64)>)> {
        let pos = (st.lat, st.lon);
        let radius = self.taxi_radius();
        if self.lined_up(st) {
            return Vec::new();
        }
        if let Some(g) = self.o.graph.clone().filter(|g| !g.nodes().is_empty()) {
            let mut ident = norm_name(self.clearance_runway.as_deref().unwrap_or(&self.dep_rw.ident));
            let has_runway = |ident: &str| g.runways.iter().any(|r| r.ident == ident);
            if !has_runway(&ident) {
                ident = norm_name(&self.dep_rw.ident);
            }
            if let Some(start) = Self::start_node(&g, st).filter(|_| has_runway(&ident)) {
                let holds = g.runway_holds.get(&ident).cloned().unwrap_or_default();
                let mut route = Vec::new();
                if !self.clearance_taxiways.is_empty() {
                    let until = Some(holds.as_slice()).filter(|h| !h.is_empty());
                    route = g.route_by_names(start, &self.clearance_taxiways, until);
                    if !holds.is_empty() && route.last().is_some_and(|l| !holds.contains(l)) {
                        route.clear();
                    }
                }
                if route.is_empty() {
                    route = g.route_to_runway(start, &ident, false);
                }
                if let Some(&end) = route.last() {
                    let leg = g.route_waypoints(&route, radius, 2.0, Some(pos), None);
                    let mut tail = vec![end];
                    if let Some(entry) = g.runway_entry(&ident).filter(|e| *e != end) {
                        let t = g.route_with(end, entry, 1.0);
                        if !t.is_empty() {
                            tail = t;
                        }
                    }
                    let mut points = g.route_latlon(&tail);
                    points.extend(self.runway_tail_points());
                    return vec![("hold", short_of_line(leg, 8.0)), ("lineup", fillet_latlon(&points, radius, 2.0))];
                }
            }
            self.event("taxi_fallback", json!({"why": "runway/route not in graph"}));
        }
        // No graph: a straight segment is only safe right next to the runway, facing roughly along it.
        let frame = RunwayFrame::new(self.dep_rw.clone());
        let (al, cr) = frame.locate(pos.0, pos.1);
        if !(cr.abs() <= 60.0
            && (-120.0..=400.0).contains(&al)
            && geo::wrap180(self.dep_rw.heading_true - st.heading_true).abs() <= 60.0)
        {
            return vec![("blocked", Vec::new())];
        }
        let mut points = vec![pos];
        if !(cr.abs() < 15.0 && al > -60.0) {
            points.push(frame.point(-45.0, 0.0));
        }
        points.extend(self.runway_tail_points());
        vec![("lineup", fillet_latlon(&points, radius, 2.0))]
    }

    /// True while the game's mission panel still asks for Enter.
    fn prompted(&mut self) -> bool {
        self.o.prompts.as_mut().is_some_and(|p| p.pending())
    }

    fn announce(&mut self) {
        if let Some(f) = &mut self.o.intercom {
            f();
        }
    }

    fn ph_taxi_out(&mut self, st: &State, dt: f64) -> Controls {
        match self.sub {
            "" => {
                self.ask_atc("clearance");
                self.ask_atc("taxi");
                self.taxi_queue = self.plan_taxi_out(st).into();
                self.taxi = Some(TaxiController::new(&self.ac));
                self.sub = if self.o.intercom.is_some() { "announce" } else { "next" };
                self.said = 0;
                self.say_t = 0.0;
                Controls { parking_brake: Some(false), ..hold() }
            }
            "announce" => {
                // Stand still: welcome the passengers, announce taxi.
                self.say_t += dt;
                if self.said < 2 && self.say_t >= 1.0 + 5.0 * f64::from(self.said) {
                    self.said += 1;
                    self.event("announce", json!({"n": self.said}));
                    self.announce();
                }
                if self.said >= 2 && self.say_t >= 10.0 && (!self.prompted() || self.say_t >= 45.0) {
                    self.sub = "next";
                }
                hold()
            }
            "next" => {
                if self.taxi_name == "hold" && self.phase == Phase::TaxiOut {
                    self.taxi_name = "";
                    self.hold_t = 0.0;
                    self.sub = "holdshort";
                    return hold();
                }
                let Some((name, path)) = self.taxi_queue.pop_front() else {
                    self.goto(Phase::Takeoff, "lined up");
                    return parked();
                };
                if name == "blocked" {
                    self.event("taxi_blocked", json!({"why": "no taxiway data for this airport"}));
                    self.emergency(
                        "taxi_blocked",
                        "Kein Rollweg bekannt. Bitte selbst zur Piste rollen (oder ALT+N im Spiel), dann \
                         uebernimmt der Pilot.",
                        false,
                    );
                    self.sub = "blocked";
                    return hold();
                }
                if name == "lineup" && !self.lineup_asked {
                    self.lineup_asked = true;
                    self.ask_atc("lineup");
                    self.ask_atc("takeoff");
                    self.announce();
                }
                if path.len() < 2 {
                    return Controls::default();
                }
                if let Some(taxi) = &mut self.taxi {
                    taxi.set_route(&path, &[], &[]);
                }
                self.taxi_name = name;
                self.taxi_stuck_t = 0.0;
                self.sub = "drive";
                parked()
            }
            "holdshort" => {
                self.hold_t = if st.gs_kt < 0.5 { self.hold_t + dt } else { 0.0 };
                if self.hold_t >= 6.0 && (!self.prompted() || self.hold_t >= 30.0) {
                    self.event("holdshort", json!({"stopped_s": self.hold_t.round_ties_even() as i64}));
                    self.sub = "next";
                }
                hold()
            }
            "blocked" => {
                // Hands off: the user taxis, we watch for line-up.
                if self.lined_up(st) {
                    self.goto(Phase::Takeoff, "lined up");
                    return parked();
                }
                Controls::default()
            }
            "drive" => {
                let Some(taxi) = &mut self.taxi else { return Controls::default() };
                let mut c = taxi.update(st, dt);
                if taxi.done() {
                    self.sub = "next";
                    return hold();
                }
                self.taxi_watch(st, dt);
                if st.gs_kt < 0.5 && c.throttle.unwrap_or(0.0) > 0.3 && c.brake_left.unwrap_or(0.0) <= 0.05 {
                    self.breakaway_t += dt;
                    if self.breakaway_t > 16.0 {
                        // Still stuck: something is in the way, stop pushing.
                        c.throttle = Some(0.0);
                        c.brake_left = Some(1.0);
                        c.brake_right = Some(1.0);
                        if self.breakaway_t > 45.0 {
                            self.breakaway_t = 0.0;
                        }
                    } else if self.breakaway_t > 6.0 {
                        // Not moving: a little more power (thin air, friction).
                        c.throttle = c.throttle.map(|t| (t + 0.03 * (self.breakaway_t - 6.0)).min(0.6));
                        c.parking_brake = Some(false);
                    }
                } else {
                    self.breakaway_t = 0.0;
                }
                c
            }
            _ => Controls::default(),
        }
    }

    fn taxi_watch(&mut self, st: &State, dt: f64) {
        let Some(status) = self.taxi.as_ref().map(TaxiController::status) else { return };
        let (held, remaining) = (status.held, status.remaining_m);
        self.taxi_stuck_t = if st.gs_kt < 0.5 && !held { self.taxi_stuck_t + dt } else { 0.0 };
        if self.taxi_stuck_t <= 40.0 {
            return;
        }
        self.taxi_stuck_t = 0.0;
        self.taxi_replans += 1;
        self.event("taxi_stuck", json!({"n": self.taxi_replans, "remaining": remaining}));
        if self.taxi_replans > 3 {
            self.abort("taxi stuck");
            return;
        }
        self.taxi_queue =
            if self.phase == Phase::TaxiOut { self.plan_taxi_out(st) } else { self.plan_taxi_in(st) }.into();
        self.sub = "next";
    }

    // ---------------------------------------------------------------- TAKEOFF
    fn ph_takeoff(&mut self, st: &State, dt: f64) -> SimResult<Controls> {
        if self.o.prompts.is_some() && self.ctl.is_none() && st.on_ground && st.gs_kt < 3.0 {
            self.takeoff_wait += dt; // lined up: let "announce takeoff" appear and be answered
            if self.takeoff_wait < 6.0 || (self.prompted() && self.takeoff_wait < 30.0) {
                return Ok(hold());
            }
        }
        if self.ctl.is_none() || self.sub.is_empty() {
            self.ctl = Some(Ctl::Takeoff(Takeoff::new(&self.ac, &self.dep_rw)));
            self.sub = "roll";
            self.td_done = false;
        }
        let c = self.step_ctl(st, dt)?;
        if let Some(Ctl::Takeoff(t)) = &self.ctl {
            if t.done {
                if t.failed || t.rejected {
                    let kind = if t.rejected { "rejected: " } else { "failed: " };
                    let why = format!("takeoff {kind}{}", self.ctl_text("reason", ""));
                    self.abort(&why);
                } else {
                    self.enter_enroute(st, false);
                    self.goto(Phase::Climb, "airborne");
                }
            }
        }
        Ok(c)
    }

    // ---------------------------------------------------------------- ENROUTE
    /// ATC / mission steps name another altitude: fly that one (not while descending).
    fn follow_assigned_altitude(&mut self) {
        let Some(alt) = self.o.prompts.as_mut().and_then(|p| p.altitude_ft()) else { return };
        if self.diverting {
            return;
        }
        if alt != 0.0
            && Some(alt) != self.assigned_ft
            && (1500.0..=45000.0).contains(&alt)
            && matches!(self.phase, Phase::Climb | Phase::Cruise)
        {
            if let Some(Ctl::Enroute(e)) = &mut self.ctl {
                self.assigned_ft = Some(alt);
                self.plan.cruise_alt_ft = alt;
                e.set_cruise_alt(alt);
                self.event("assigned_altitude", json!({"alt_ft": alt}));
            }
        }
    }

    /// Plan waypoints still ahead: those closer to the destination than we are.
    fn waypoints_ahead(&self, st: &State) -> Vec<Waypoint> {
        let dest = (self.arr_rw.threshold_lat, self.arr_rw.threshold_lon);
        let here = geo::distance_m(st.lat, st.lon, dest.0, dest.1);
        let wps = &self.plan.waypoints;
        wps.iter()
            .position(|w| geo::distance_m(w.lat, w.lon, dest.0, dest.1) < here - 1852.0)
            .map_or_else(Vec::new, |i| wps[i..].to_vec())
    }

    fn enter_enroute(&mut self, st: &State, from_here: bool) {
        let mut wps = if from_here { self.waypoints_ahead(st) } else { self.plan.waypoints.clone() };
        let kept = wps.len();
        let from = wps.last().map_or((st.lat, st.lon), |w| (w.lat, w.lon));
        wps.extend(plan_arrival(&self.ac, &self.arr_rw, from.0, from.1, None));
        if let Some(bus) = &mut self.o.bus {
            bus.set_route_fixes(&wps[kept..]);
        }
        self.ctl = Some(self.make_enroute(&wps, self.plan.cruise_alt_ft, None));
        self.wp_i = 0;
    }

    fn ph_enroute(&mut self, st: &State, dt: f64) -> SimResult<Controls> {
        self.follow_assigned_altitude();
        let err = self.ctl_value("alt_err_ft").and_then(Value::as_f64).unwrap_or(0.0); // target minus altitude
        if self.phase == Phase::Cruise && err.abs() > 300.0 && st.vs_fpm * if err > 0.0 { 1.0 } else { -1.0 } < -300.0 {
            self.rate_urgent_until = self.rate_urgent_until.max(st.t + 15.0); // 1x while flying away from it
        }
        let c = self.step_ctl(st, dt)?;
        let Some(Ctl::Enroute(e)) = &self.ctl else { return Ok(c) };
        let done = e.done;
        let phase = match e.phase {
            FlightPhase::Climb => Phase::Climb,
            FlightPhase::Cruise => Phase::Cruise,
            FlightPhase::Descent => Phase::Descent,
            #[allow(unreachable_patterns)]
            _ => self.phase,
        };
        if phase != self.phase && matches!(self.phase, Phase::Climb | Phase::Cruise | Phase::Descent) {
            self.goto(phase, "enroute");
            if phase == Phase::Descent {
                self.ask_atc("approach");
            }
        }
        if done {
            self.ctl = Some(self.make_approach());
            self.td_done = false;
            self.ask_atc("landing");
            self.goto(Phase::Approach, "final fix reached");
        }
        Ok(c)
    }

    // ---------------------------------------------------------------- forced / emergency landing
    /// Land at the nearest suitable airport. False when a divert is already pending or the flight is over.
    pub fn request_divert(&mut self, emergency: bool) -> bool {
        if matches!(self.phase, Phase::Done | Phase::Abort) || self.divert_req.is_some() || self.divert_found.is_some()
        {
            return false;
        }
        self.divert_req = Some(emergency);
        true
    }

    fn divert_say(&mut self, level: &str, text: &str) {
        let t = self.now();
        let kw = json!({"phase": self.phase.as_str(), "text": text});
        self.o.logger.event(t, "divert_info", kw);
        let short: String = text.chars().take(200).collect();
        self.push(level, &short);
        self.alarm("divert", "warn", &short, true);
    }

    pub(super) fn divert_tick(&mut self, st: &State) -> SimResult<()> {
        let request = self.divert_req.take();
        if let Some(found) = self.divert_found.take() {
            self.divert_apply(st, found);
        }
        let Some(request) = request else { return Ok(()) };
        if st.on_ground || !AIR_PHASES.contains(&self.phase) {
            if self.phase == Phase::Takeoff {
                self.divert_req = Some(request); // ask again as soon as we are flying
                return Ok(());
            }
            self.divert_say("warn", "Notlandung nicht möglich: das Flugzeug ist am Boden.");
            return Ok(());
        }
        if self.phase == Phase::Landing && st.alt_agl_ft < 300.0 {
            let text = format!("Schon kurz vor dem Aufsetzen, ich lande hier auf Piste {}.", self.arr_rw.ident);
            self.divert_say("warn", &text);
            return Ok(());
        }
        let emergency = request || self.engine_out;
        self.diverting = true;
        self.o.rate.force_one(st.t);
        self.o.rate.user_rate = self.o.rate.user_rate.min(1.0);
        if st.sim_rate > 1.0 + 1e-6 {
            self.sim.set_sim_rate(1.0)?;
        }
        self.divert_say("warn", "Notlandung: ich suche den nächsten geeigneten Flughafen.");
        self.divert_search(st, emergency);
        Ok(())
    }

    /// Candidates, then the radio; the result is applied on the next tick.
    fn divert_search(&mut self, st: &State, emergency: bool) {
        let rules = self.o.weather_rules.clone();
        let wind = match &mut self.o.weather {
            Some(w) => Some(w.assess(&mut self.sim, &self.ac, &self.plan, &rules))
                .filter(|r| r.valid)
                .map(|r| (r.wind_dir, r.wind_kt)),
            None => None,
        };
        let extra = [self.plan.arr_runway.clone(), self.plan.dep_runway.clone()];
        let ground_ft = st.alt_msl_ft - st.alt_agl_ft;
        let mut cands = match &mut self.o.airports {
            Some(a) => a.candidates(&self.ac, st.lat, st.lon, wind, ground_ft, &extra),
            None => Vec::new(),
        };
        let mut found = DivertFound { cand: None, radio: String::new(), emergency, asked: Vec::new() };
        if !cands.is_empty() {
            found.radio = "none".into();
            let mut pick = 0;
            if emergency {
                // Fly there first, tell ATC afterwards.
                let (icao, answer) = (cands[0].icao.clone(), self.ask_divert_radio(&cands[0].icao, true).0);
                self.event("divert_radio", json!({"icao": icao, "answer": answer}));
            } else {
                for (i, c) in cands.iter().take(3).enumerate() {
                    if c.too_short && i != 0 {
                        break;
                    }
                    let icao = c.icao.clone();
                    let (status, text) = self.ask_divert_radio(&icao, false);
                    found.asked.push((icao.clone(), status.clone()));
                    self.event("divert_radio", json!({"icao": icao, "answer": status, "text": text}));
                    found.radio = status;
                    if found.radio == "approved" {
                        pick = i;
                        break;
                    }
                    if self.o.atc.is_none() {
                        break;
                    }
                }
            }
            found.cand = Some(cands.swap_remove(pick));
        }
        self.divert_found = Some(found);
    }

    fn ask_divert_radio(&mut self, icao: &str, emergency: bool) -> (String, Option<String>) {
        let Some(atc) = &mut self.o.atc else { return ("no_answer".into(), None) };
        let mut menus: Vec<String> = Vec::new();
        let answer = atc.ask_divert(icao, emergency, &mut |options| menus.push(options.join(" | ")));
        for options in menus {
            let short: String = options.chars().take(160).collect();
            self.event("divert_menu", json!({"icao": icao, "options": short}));
        }
        answer
    }

    fn divert_apply(&mut self, st: &State, found: DivertFound) {
        let cand = found.cand;
        self.divert_result = Some((
            cand.as_ref().map(|c| c.icao.clone()),
            cand.as_ref().map(|c| c.runway.ident.clone()),
            found.radio.clone(),
        ));
        if st.on_ground || !AIR_PHASES.contains(&self.phase) {
            return;
        }
        let Some(c) = cand.filter(|c| !c.too_short || found.emergency) else {
            let to = if self.plan.destination.is_empty() { &self.arr_rw.icao } else { &self.plan.destination };
            let text = format!("Kein Flughafen mit ausreichend langer Piste gefunden. Ich fliege weiter nach {to}.");
            self.divert_say("warn", &text);
            return;
        };
        let rw = c.runway;
        let radio = match found.radio.as_str() {
            "approved" => "Landung genehmigt",
            "refused" => "Funk hat abgelehnt, ich lande trotzdem",
            "not_listed" => "Flughafen nicht im Funkmenü, ich lande trotzdem",
            "no_option" => "Keine passende Funkoption, ich lande trotzdem",
            "no_answer" => "Keine Antwort vom Funk, ich lande trotzdem",
            "none" => "Funkmeldung folgt, ich fliege sofort hin",
            _ => "ohne Funkantwort",
        };
        if self.engine_out && self.ac.engines <= 1 {
            let reach = st.alt_agl_ft * geo::M_PER_FT * extra_f64(&self.ac, "glide_ratio", 9.0) * 0.8;
            if geo::distance_m(st.lat, st.lon, rw.threshold_lat, rw.threshold_lon) > reach {
                let text = format!(
                    "{} ist im Gleitflug nicht erreichbar, ich gleite weiter zur Piste {}.",
                    c.icao, self.arr_rw.ident
                );
                self.divert_say("warn", &text);
                return;
            }
        }
        let text = format!(
            "Notlandung in {}, {:.0} NM, Piste {} ({:.0} m). Funk: {radio}.",
            c.icao, c.dist_nm, rw.ident, c.length_m
        );
        self.divert_say("warn", &text);
        let same = rw.ident == self.arr_rw.ident
            && geo::distance_m(
                rw.threshold_lat,
                rw.threshold_lon,
                self.arr_rw.threshold_lat,
                self.arr_rw.threshold_lon,
            ) < 100.0;
        if same && matches!(self.phase, Phase::Descent | Phase::Approach | Phase::Landing) {
            return; // already on the way down to exactly this runway
        }
        self.event("divert", json!({"to": rw.ident, "icao": c.icao}));
        self.arr_rw = rw.clone();
        self.plan.arr_runway = rw.clone();
        self.plan.destination = c.icao.clone();
        self.plan.parking_lat = 0.0;
        self.plan.parking_lon = 0.0;
        self.o.arr_graph = c.graph.clone();
        self.clearance_runway = None;
        self.clearance_taxiways.clear();
        self.go_arounds = 0;
        self.sub = "";
        self.td_done = false;
        self.plan.waypoints.clear();
        if self.engine_out && self.ac.engines <= 1 {
            self.ctl = Some(self.make_glide());
            self.goto(Phase::Approach, &format!("emergency glide to {}", c.icao));
            self.sub = "glide";
        } else {
            let alt = 100.0 * (st.alt_msl_ft / 100.0).round_ties_even();
            let fix_nm = default_final_fix_nm(&self.ac);
            let fix_alt = glide_alt_ft(&self.ac, &rw, -fix_nm * NM);
            self.plan.cruise_alt_ft = alt.max(100.0 * (fix_alt / 100.0).ceil());
            self.plan.waypoints = self.divert_extension(st, &rw, fix_nm, (alt - fix_alt).max(0.0));
            self.enter_enroute(st, false);
            self.goto(Phase::Cruise, &format!("emergency landing at {}", c.icao));
            self.phase_t = 0.0;
        }
        if let Some(bus) = &mut self.o.bus {
            bus.set_plan(&self.plan);
        }
    }

    /// Too close to get down on a straight line: one extra waypoint further out.
    fn divert_extension(&self, st: &State, rw: &Runway, fix_nm: f64, loss_ft: f64) -> Vec<Waypoint> {
        let gs = st.gs_kt.max(60.0);
        let vs = (5.3 * gs).min(0.85 * max_descent_for(&self.ac)).max(300.0);
        let need_nm = loss_ft / vs * gs / 60.0 + 2.0;
        let frame = RunwayFrame::new(rw.clone());
        let fix = frame.point(-fix_nm * NM, 0.0);
        let have_nm = geo::distance_m(st.lat, st.lon, fix.0, fix.1) / NM;
        if need_nm <= have_nm + 1.0 {
            return Vec::new();
        }
        let out_nm = ((need_nm - have_nm) / 2.0 + 2.0).max(3.0).min(25.0);
        let (_, cross) = frame.locate(st.lat, st.lon);
        let brg = geo::wrap360(rw.heading_true + 180.0 + if cross >= 0.0 { -45.0 } else { 45.0 });
        let (lat, lon) = geo::offset(fix.0, fix.1, brg, out_nm * NM);
        vec![Waypoint { lat, lon, alt_ft: None, name: "DESC".into() }]
    }

    // ---------------------------------------------------------------- APPROACH / go-around
    pub fn go_around(&mut self, reason: &str) {
        let st = self.state.clone();
        if self.sub == "goaround" || self.engine_out {
            return;
        }
        let t = st.as_ref().map_or(0.0, |s| s.t);
        self.go_arounds += 1;
        self.event("go_around", json!({"reason": reason, "n": self.go_arounds}));
        self.o.rate.force_one(t);
        self.rate_urgent_until = t + 90.0;
        if st.as_ref().is_some_and(|s| s.sim_rate > 1.0 + 1e-6) {
            self.emergency("go_around", "Go-around, sim rate lowered to 1x", false);
        }
        if self.go_arounds > self.o.max_go_arounds {
            if let (Some(hook), Some(st)) = (&mut self.o.divert_hook, &st) {
                if let Some(new) = hook(st, &self.arr_rw) {
                    self.divert_to(new, st);
                    return;
                }
            }
        }
        if self.go_arounds > self.o.hard_go_around_limit {
            if self.o.bus.is_none() {
                self.abort("go-around limit reached");
                return;
            }
            let text = format!(
                "Landung nach {} Versuchen nicht gelungen. Spiel pausiert: jetzt landest du selbst.",
                self.go_arounds
            );
            self.emergency("handover", &text, true);
            self.finish(true, "handover: land it yourself");
            return;
        }
        self.ctl = Some(Ctl::GoAround(GoAround::new(&self.ac, &self.arr_rw, 2000.0)));
        self.td_done = false;
        if matches!(self.phase, Phase::Landing | Phase::Rollout) {
            self.goto(Phase::Approach, "go-around");
        }
        self.sub = "goaround";
    }

    /// The hook returned an alternate runway: fly a fresh arrival to it.
    fn divert_to(&mut self, new: Runway, st: &State) {
        self.event("divert", json!({"to": new.ident, "icao": new.icao}));
        self.arr_rw = new.clone();
        if !new.icao.is_empty() {
            self.plan.destination = new.icao.clone();
        }
        self.plan.arr_runway = new;
        self.plan.waypoints.clear();
        self.go_arounds = 0;
        self.sub = "";
        self.enter_enroute(st, false);
        self.goto(Phase::Climb, "divert");
    }

    /// After a go-around: fly a fresh arrival back to the glidepath.
    fn start_pattern(&mut self, st: &State) {
        let wps = plan_arrival(&self.ac, &self.arr_rw, st.lat, st.lon, None);
        let fix_alt =
            wps.last().and_then(|w| w.alt_ft).filter(|a| *a != 0.0).unwrap_or(self.arr_rw.elevation_ft + 2000.0);
        self.ctl = Some(self.make_enroute(&wps, st.alt_msl_ft.max(fix_alt), Some(fix_alt)));
        self.sub = "pattern";
        self.event("pattern", json!({"n": self.go_arounds, "fix_alt": fix_alt}));
    }

    fn ph_approach(&mut self, st: &State, dt: f64) -> SimResult<Controls> {
        let c = self.step_ctl(st, dt)?;
        if !self.ctl_done() {
            return Ok(c);
        }
        match self.sub {
            "goaround" => self.start_pattern(st),
            "glide" => {
                self.sub = "";
                self.ctl = Some(self.make_landing());
                self.goto(Phase::Landing, "engine out: handover to landing");
            }
            "pattern" => {
                self.sub = "";
                self.ctl = Some(self.make_approach());
                self.event("reapproach", json!({"n": self.go_arounds}));
            }
            _ if self.ctl.as_ref().is_some_and(Ctl::go_around) => {
                let why = self.ctl_text("go_around_reason", "unstable");
                self.go_around(&why);
            }
            _ => {
                self.ctl = Some(self.make_landing());
                self.goto(Phase::Landing, "stabilised");
            }
        }
        Ok(c)
    }

    fn ph_landing(&mut self, st: &State, dt: f64) -> SimResult<Controls> {
        let c = self.step_ctl(st, dt)?;
        if self.ctl_done() {
            if self.ctl.as_ref().is_some_and(Ctl::go_around) {
                if self.engine_out {
                    self.ctl = Some(self.make_landing()); // no power for a go-around: land it
                } else {
                    let why = self.ctl_text("go_around_reason", "landing");
                    self.go_around(&why);
                }
                return Ok(c);
            }
            self.collect_touchdown();
            self.goto(Phase::Rollout, "touchdown");
        } else if self.ctl_text("phase", "") == "rollout" {
            self.collect_touchdown();
            self.goto(Phase::Rollout, "touchdown");
        }
        Ok(c)
    }

    fn collect_touchdown(&mut self) {
        let Some(s) = self.ctl.as_ref().map(Ctl::status).filter(|s| s.contains_key("td_sink_fpm")) else { return };
        let bounced = s.get("bounces").and_then(Value::as_f64).is_some_and(|b| b != 0.0);
        let mut new = vec![("sink_fpm", s["td_sink_fpm"].clone())];
        for (to, from) in [
            ("ias_kt", "td_ias"),
            ("pitch", "td_pitch"),
            ("bank", "td_bank"),
            ("along_m", "td_along_m"),
            ("cross_m", "td_cross_m"),
            ("hdg_err", "td_hdg_err"),
        ] {
            new.push((to, s.get(from).cloned().unwrap_or(Value::Null)));
        }
        new.push(("bounced", bounced.into()));
        for (k, v) in new {
            self.touchdown.insert(k.into(), v);
        }
        if !self.td_done {
            self.td_done = true;
            let t = self.now();
            self.o.logger.touchdown(t, self.touchdown.clone().into());
            self.push_touchdown();
        }
    }

    // ---------------------------------------------------------------- ROLLOUT
    fn ph_rollout(&mut self, st: &State, dt: f64) -> SimResult<Controls> {
        let mut c = self.step_ctl(st, dt)?;
        self.collect_touchdown();
        if self.ctl_value("bounces").and_then(Value::as_f64).is_some_and(|b| b != 0.0) {
            self.touchdown.insert("bounced".into(), true.into());
        }
        if self.ctl.as_ref().is_some_and(Ctl::go_around) && !st.on_ground {
            self.go_around("bounce/float");
            return Ok(c);
        }
        if self.ctl_done() || (st.on_ground && st.gs_kt < 1.0 && self.phase_t > 3.0) {
            c = Controls { flaps: Some(0.0), ..hold() };
            let next = if self.o.taxi_in { Phase::TaxiIn } else { Phase::Shutdown };
            self.goto(next, "rollout complete");
        }
        Ok(c)
    }

    // ---------------------------------------------------------------- TAXI IN
    fn plan_taxi_in(&mut self, st: &State) -> Vec<(&'static str, Vec<(f64, f64)>)> {
        let Some(g) = self.o.arr_graph.clone().filter(|g| !g.nodes().is_empty()) else { return Vec::new() };
        let Some(start) = Self::start_node(&g, st) else { return Vec::new() };
        let mut spot = None;
        if self.plan.parking_lat != 0.0 || self.plan.parking_lon != 0.0 {
            let (lat, lon) = (self.plan.parking_lat, self.plan.parking_lon);
            spot = g
                .parking_spots()
                .map(|n| (geo::distance_m(lat, lon, n.lat, n.lon), n))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .filter(|(d, _)| *d < 200.0)
                .map(|(_, n)| n.id);
        }
        let mut route = spot.map_or_else(Vec::new, |id| g.route(start, id));
        if route.is_empty() {
            route = g.route_to_parking(start, None);
        }
        if route.is_empty() {
            return Vec::new();
        }
        vec![("parking", g.route_waypoints(&route, self.taxi_radius(), 2.0, Some((st.lat, st.lon)), None))]
    }

    fn ph_taxi_in(&mut self, st: &State, dt: f64) -> Controls {
        match self.sub {
            "" => {
                self.taxi = Some(TaxiController::new(&self.ac));
                self.sub = "wait";
                self.ask_atc("vacated");
                self.ask_atc("parking");
                self.taxi_queue = self.plan_taxi_in(st).into();
                if self.taxi_queue.is_empty() {
                    self.event("no_taxi_in", json!({"why": "no graph/route: stopping where we are"}));
                }
                Controls { flaps: Some(0.0), parking_brake: Some(false), ..hold() }
            }
            "wait" => {
                let Some((_, path)) = self.taxi_queue.pop_front() else {
                    if st.gs_kt < 1.0 {
                        self.goto(Phase::Shutdown, "stopped (no taxi route)");
                    }
                    return hold();
                };
                if path.len() < 2 {
                    self.goto(Phase::Shutdown, "no route");
                    return Controls::default();
                }
                if let Some(taxi) = &mut self.taxi {
                    taxi.set_route(&path, &[], &[]);
                }
                self.taxi_stuck_t = 0.0;
                self.sub = "drive";
                Controls { flaps: Some(0.0), ..parked() }
            }
            "drive" => {
                let Some(taxi) = &mut self.taxi else { return Controls::default() };
                let c = taxi.update(st, dt);
                if taxi.done() {
                    self.goto(Phase::Shutdown, "parked");
                    return hold();
                }
                self.taxi_watch(st, dt);
                c
            }
            _ => Controls::default(),
        }
    }

    // ---------------------------------------------------------------- SHUTDOWN
    fn ph_shutdown(&mut self, st: &State) -> Controls {
        let c = Controls { parking_brake: Some(true), ..hold() };
        if self.seq.is_none() || self.sub.is_empty() {
            let steps =
                if self.ac.shutdown_sequence.is_empty() { auto_shutdown() } else { self.ac.shutdown_sequence.clone() };
            self.seq = Some(Sequence::new(steps));
            self.sub = "seq";
        }
        let Some(seq) = &mut self.seq else { return c };
        seq.tick(&mut self.sim, st.t);
        if seq.finished() {
            if !st.engine_running {
                self.finish(true, "shutdown complete");
            } else if self.phase_t > 60.0 {
                self.finish(true, "engine still running after shutdown sequence");
            } else if (self.phase_t as i64) % 15 == 0 && self.sub == "seq" {
                let _ = self.sim.event("ENGINE_AUTO_SHUTDOWN", None);
            }
        }
        c
    }
}

/// End the path `back_m` before the hold-short node, so the nose stays behind the painted line.
fn short_of_line(mut points: Vec<(f64, f64)>, back_m: f64) -> Vec<(f64, f64)> {
    let dist = |a: (f64, f64), b: (f64, f64)| geo::distance_m(a.0, a.1, b.0, b.1);
    let mut left = back_m;
    while points.len() > 2 {
        let d = dist(points[points.len() - 2], points[points.len() - 1]);
        if d >= left {
            break;
        }
        left -= d;
        points.pop();
    }
    if let [.., a, last] = points.as_mut_slice() {
        let d = dist(*a, *last);
        if d > left {
            let f = 1.0 - left / d;
            *last = (a.0 + (last.0 - a.0) * f, a.1 + (last.1 - a.1) * f);
        }
    }
    points
}
