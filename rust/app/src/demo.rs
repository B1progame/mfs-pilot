//! Demo mode: the Rust pilot flies the fake sim in real time, over and over. No game involved.

use crate::store::{lock, now, Shared};
use mfs_core::pilot::services::{Bus, WeatherRules};
use mfs_core::pilot::{Pilot, PilotOptions};
use mfs_core::sim::fake::{FakeOptions, FakeSim};
use mfs_core::types::{Phase, Plan, Runway, State, Waypoint};
use serde_json::{json, Map, Value};
use std::time::Duration;

struct StoreBus(Shared);

impl Bus for StoreBus {
    fn pop_commands(&mut self) -> Vec<(String, Value)> {
        lock(&self.0).pop_commands()
    }
    fn push_event(&mut self, level: &str, text: &str) {
        lock(&self.0).push_event(level, text);
    }
    fn raise_alarm(&mut self, key: &str, level: &str, text: &str, sound: bool) {
        lock(&self.0).raise_alarm(key, level, text, sound);
    }
    fn clear_alarm(&mut self, key: &str) {
        lock(&self.0).clear_alarm(key);
    }
    fn set_plan(&mut self, plan: &Plan) {
        lock(&self.0).set_plan(plan);
    }
    fn set_route_fixes(&mut self, fixes: &[Waypoint]) {
        lock(&self.0).set_route(fixes);
    }
    fn publish(&mut self, st: &State, phase: Phase, status: Option<&Map<String, Value>>, extra: Value) {
        lock(&self.0).publish(st, json!(phase), status, extra);
    }
    fn set_mind(&mut self, mind: Value) {
        lock(&self.0).mind = mind;
    }
    fn set_progress(&mut self, progress: Value) {
        lock(&self.0).progress = progress;
    }
    fn set_rate_state(&mut self, state: Value) {
        lock(&self.0).set_rate_state(state);
    }
}

pub fn start(store: Shared) {
    std::thread::spawn(move || loop {
        if let Err(e) = fly(&store) {
            lock(&store).push_event("error", &format!("Demo: {e}"));
        }
        std::thread::sleep(Duration::from_secs(20));
    });
}

fn fly(store: &Shared) -> Result<(), String> {
    let dep = Runway::new("DEMA", "09", 47.0, 11.0, 90.0, 1400.0);
    let arr = Runway::new("DEMB", "09", 47.03, 11.35, 90.0, 1400.0);
    let options = FakeOptions {
        parking_brake: Some(true),
        runways: vec![dep.clone(), arr.clone()],
        ils_runway: Some(arr.clone()),
        wind_kt: 6.0,
        ..FakeOptions::default()
    };
    let sim = FakeSim::new(dep.threshold_lat, dep.threshold_lon, 90.0, options);
    let ac = sim.ac.clone();
    let plan = Plan {
        origin: "DEMA".into(),
        destination: "DEMB".into(),
        dep_runway: dep,
        arr_runway: arr,
        cruise_alt_ft: 3500.0,
        waypoints: vec![Waypoint { lat: 47.06, lon: 11.14, alt_ft: None, name: "MID".into() }],
        parking_lat: 0.0,
        parking_lon: 0.0,
    };
    {
        let mut s = lock(store);
        s.new_flight();
        s.setup.insert("aircraft".into(), json!(ac.name));
        s.setup.insert("connection".into(), json!("demo"));
        s.profile = serde_json::to_value(&ac).unwrap_or_default();
        s.session = json!({"status": "running", "message": "Demo flight (simulated)"});
        s.set_plan(&plan);
    }
    let o = PilotOptions {
        bus: Some(Box::new(StoreBus(store.clone()))),
        weather_rules: WeatherRules { check: false, ..WeatherRules::default() },
        write_note: false,
        realtime: 1.0,
        ..PilotOptions::default()
    };
    let name = ac.name.clone();
    let summary = Pilot::new(sim, ac, plan, o)?.run(None);
    let mut s = lock(store);
    s.session = json!({"status": if summary.ok { "complete" } else { "error" }, "message": summary.reason});
    s.flights.insert(0, json!({"wall": now(), "origin": "DEMA", "destination": "DEMB", "aircraft": name,
        "duration_s": summary.sim_s.round(), "distance_nm": 14.6,
        "result": if summary.ok { "ok" } else { "failed" }, "reason": summary.reason}));
    s.flights.truncate(10);
    Ok(())
}
