//! The Rust fake sim against recordings of the Python one (`tests/data/sim_traces.json`).

use mfs_core::sim::fake::{FakeOptions, FakeSim};
use mfs_core::types::{Controls, Runway, Sim, Waypoint};
use serde_json::Value;

fn traces() -> Value {
    serde_json::from_str(include_str!("data/sim_traces.json")).unwrap()
}

fn assert_same(got: &Value, want: &Value, at: &str) {
    match (got, want) {
        (Value::Number(a), Value::Number(b)) => {
            let (a, b) = (a.as_f64().unwrap(), b.as_f64().unwrap());
            assert!((a - b).abs() <= 1e-6 * b.abs().max(1.0), "{at}: {a} != {b}");
        }
        (Value::Object(a), Value::Object(b)) => {
            let mut ka: Vec<_> = a.keys().collect();
            let mut kb: Vec<_> = b.keys().collect();
            ka.sort();
            kb.sort();
            assert_eq!(ka, kb, "{at}: keys");
            for (k, v) in b {
                assert_same(&a[k], v, &format!("{at}.{k}"));
            }
        }
        (Value::Array(a), Value::Array(b)) => {
            assert_eq!(a.len(), b.len(), "{at}: length");
            for (i, (a, b)) in a.iter().zip(b).enumerate() {
                assert_same(a, b, &format!("{at}[{i}]"));
            }
        }
        _ => assert_eq!(got, want, "{at}"),
    }
}

fn call(sim: &mut FakeSim, c: &Value) {
    let a = c.as_array().unwrap();
    let num = |i: usize| a.get(i).and_then(Value::as_f64);
    let text = || a[1].as_str().unwrap();
    match a[0].as_str().unwrap() {
        "event" => sim.event(text(), a.get(2).and_then(Value::as_i64)).unwrap(),
        "set_var" => sim.set_var(text(), num(2).unwrap(), "number").unwrap(),
        "apply" => sim.apply(&serde_json::from_value::<Controls>(a[1].clone()).unwrap()).unwrap(),
        "set_ap_targets" => sim.set_ap_targets(num(1), num(2), num(3), num(4)).unwrap(),
        "set_sim_rate" => sim.set_sim_rate(num(1).unwrap()).unwrap(),
        "waypoints" => {
            let w: Vec<(f64, f64)> = serde_json::from_value(a[1].clone()).unwrap();
            let w: Vec<Waypoint> = w.into_iter().map(|(lat, lon)| Waypoint { lat, lon, ..Default::default() }).collect();
            sim.set_waypoints(&w, None);
        }
        other => panic!("unknown call {other}"),
    }
}

fn fly(name: &str, mut sim: FakeSim) {
    let t = &traces()["fake"][name];
    let (steps, every) = (t["steps"].as_u64().unwrap(), t["every"].as_u64().unwrap());
    let dt = t["dt"].as_f64().unwrap();
    let mut frames = t["frames"].as_array().unwrap().iter();
    for i in 0..steps {
        for c in t["script"][i.to_string()].as_array().into_iter().flatten() {
            call(&mut sim, c);
        }
        sim.tick(dt).unwrap();
        if i % every == 0 || i == steps - 1 {
            let got = serde_json::to_value(sim.read().unwrap()).unwrap();
            assert_same(&got, frames.next().unwrap(), &format!("{name} step {i}"));
        }
    }
}

fn rw() -> Runway {
    let mut r = Runway::new("TEST", "09", 47.0, 11.0, 90.0, 1400.0);
    r.elevation_ft = 500.0;
    r
}

#[test]
fn ground_wind_noise_and_takeoff_match_python() {
    let o = FakeOptions { seed: 3, wind_kt: 8.0, wind_from_deg: 140.0, turbulence_kt: 2.0, noise: 1.0, mag_var_deg: 3.0, ..Default::default() };
    fly("ground", FakeSim::at_runway(&rw(), 0.0, 0.0, true, 0.0, o));
}

#[test]
fn autopilot_matches_python() {
    let o = FakeOptions { ground_elev_ft: 500.0, seed: 5, turbulence_kt: 1.0, ..Default::default() };
    let mut sim = FakeSim::airborne(47.0, 10.75, 3000.0, 80.0, 100.0, 0.0, None, o);
    sim.set_ils(Some(rw()));
    fly("autopilot", sim);
}

#[test]
fn jet_matches_python() {
    let o = FakeOptions { aircraft: "jet".into(), ..Default::default() };
    fly("jet", FakeSim::airborne(10.0, 20.0, 8000.0, 200.0, 220.0, 0.0, None, o));
}

#[test]
fn stall_and_crash_match_python() {
    let o = FakeOptions { aircraft: "turboprop".into(), seed: 11, ..Default::default() };
    fly("stall", FakeSim::airborne(0.0, 0.0, 2500.0, 10.0, 130.0, 0.0, None, o));
}

#[test]
fn weather_and_capabilities_match_python() {
    let t = traces();
    let o = FakeOptions { wind_kt: 7.0, wind_from_deg: 250.0, ..Default::default() };
    let got = Value::Object(FakeSim::new(0.0, 0.0, 0.0, o).read_weather_vars());
    assert_same(&got, &t["weather"], "weather");
    for (name, want) in t["caps"].as_object().unwrap() {
        let o = FakeOptions { aircraft: name.as_str().into(), ..Default::default() };
        let got = serde_json::to_value(FakeSim::new(0.0, 0.0, 0.0, o).capabilities()).unwrap();
        assert_same(&got, want, name);
    }
}

mod msfs {
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    use mfs_core::sim::msfs::{Backend, MsfsOptions, MsfsSim, SimConnectError, VARS};
    use mfs_core::types::{Controls, Sim, SimResult};
    use serde_json::{json, Value};

    use super::{assert_same, traces};

    #[derive(Default)]
    struct Script {
        log: Vec<Value>,
        sample: Option<(i64, Vec<Option<f64>>)>,
        fresh: bool,
        title: String,
        vars: HashMap<String, f64>,
        invalid: Vec<usize>,
        open_error: Option<&'static str>,
    }

    impl Backend for Script {
        fn open(&mut self) -> Result<(), SimConnectError> {
            self.open_error.map_or(Ok(()), |c| Err(SimConnectError::new(c, "scripted")))
        }
        fn close(&mut self) {}
        fn alive(&mut self) -> bool {
            true
        }
        fn define(&mut self, vars: &[(&str, &str)]) -> Result<Vec<bool>, SimConnectError> {
            Ok((0..vars.len()).map(|i| !self.invalid.contains(&i)).collect())
        }
        fn latest(&mut self, after_seq: i64, _timeout: f64) -> SimResult<Option<(i64, Vec<Option<f64>>)>> {
            Ok(if after_seq >= 0 && !self.fresh { None } else { self.sample.clone() })
        }
        fn send_event(&mut self, name: &str, value: u32) -> bool {
            self.log.push(json!(["event", name, value]));
            if name.starts_with("SIM_RATE_") {
                let i = VARS.iter().position(|v| v.0 == "sim_rate").unwrap();
                let rate = self.sample.as_mut().unwrap().1[i].as_mut().unwrap();
                *rate *= if name.ends_with("INCR") { 2.0 } else { 0.5 };
            }
            true
        }
        fn set_var(&mut self, name: &str, unit: &str, value: f64) -> bool {
            self.log.push(json!(["var", name, unit, value]));
            true
        }
        fn read_string(&mut self, name: &str) -> String {
            if name == "TITLE" { self.title.clone() } else { String::new() }
        }
        fn read_var(&mut self, name: &str, _unit: &str) -> Option<f64> {
            self.vars.get(name).copied()
        }
        fn set_input_event(&mut self, _name: &str, _value: f64) -> bool {
            false
        }
        fn list_input_events(&mut self) -> Vec<String> {
            Vec::new()
        }
    }

    fn options(now: &Arc<Mutex<f64>>) -> MsfsOptions {
        let (a, b) = (now.clone(), now.clone());
        MsfsOptions {
            clock: Box::new(move || *a.lock().unwrap()),
            sleep: Box::new(move |s| *b.lock().unwrap() += s),
            ..Default::default()
        }
    }

    fn values(v: &Value) -> Vec<Option<f64>> {
        serde_json::from_value(v.clone()).unwrap()
    }

    #[test]
    fn variable_list_matches_python() {
        let got = serde_json::to_value(VARS.to_vec()).unwrap();
        assert_eq!(got, traces()["msfs"]["vars"]);
    }

    #[test]
    fn states_events_and_vars_match_python() {
        for (r, run) in traces()["msfs"]["runs"].as_array().unwrap().iter().enumerate() {
            let now = Arc::new(Mutex::new(100.0));
            let backend = Script {
                invalid: serde_json::from_value(run["invalid"].clone()).unwrap(),
                sample: Some((1, values(&run["first"]))),
                fresh: true,
                ..Default::default()
            };
            let mut sim = MsfsSim::new(backend, options(&now));
            sim.profile.retractable_gear = run["retractable"].as_bool().unwrap();
            sim.profile.extra = run["extra"].as_object().unwrap().clone();
            sim.connect().unwrap();
            for (n, op) in run["ops"].as_array().unwrap().iter().enumerate() {
                let at = format!("run {r} op {n}");
                *now.lock().unwrap() = op["now"].as_f64().unwrap();
                sim.backend.fresh = op["fresh"].as_bool().unwrap();
                sim.backend.sample = Some((op["seq"].as_i64().unwrap(), values(&op["values"])));
                let st = serde_json::to_value(sim.read().unwrap()).unwrap();
                assert_same(&st, &op["state"], &at);
                sim.backend.log.clear();
                if op["controls"].is_object() {
                    let c: Controls = serde_json::from_value(op["controls"].clone()).unwrap();
                    assert_eq!(sim.send_controls(&c) as u64, op["sent"].as_u64().unwrap(), "{at}");
                }
                if let Some(t) = op["targets"].as_array() {
                    sim.set_ap_targets(t[0].as_f64(), t[1].as_f64(), t[2].as_f64(), t[3].as_f64()).unwrap();
                }
                if let Some(rate) = op["rate"].as_f64() {
                    sim.set_sim_rate(rate).unwrap();
                }
                assert_same(&Value::Array(sim.backend.log.clone()), &op["log"], &at);
            }
        }
    }

    #[test]
    fn capabilities_match_python() {
        let t = traces();
        let sets: [&[(&str, f64)]; 2] = [&[], &[
            ("NUMBER OF ENGINES", 2.0), ("AUTOPILOT AVAILABLE", 0.0),
            ("AUTOPILOT THROTTLE ARM", 1.0), ("IS GEAR RETRACTABLE", 1.0),
        ]];
        for (i, vars) in sets.iter().enumerate() {
            let backend = Script {
                title: format!("Plane {}", ["A", "B"][i]),
                vars: vars.iter().map(|(n, v)| (n.to_string(), *v)).collect(),
                ..Default::default()
            };
            let got = serde_json::to_value(MsfsSim::new(backend, MsfsOptions::default()).capabilities()).unwrap();
            assert_same(&got, &t["msfs"]["caps"][i], "caps");
        }
    }

    #[test]
    fn connect_reports_the_reason_and_gives_up() {
        for (code, waits) in [("dll", false), ("refused", true)] {
            let now = Arc::new(Mutex::new(0.0));
            let mut sim = MsfsSim::new(Script { open_error: Some(code), ..Default::default() }, options(&now));
            assert_eq!(sim.connect_within(Some(20.0)).unwrap_err().code, code);
            assert_eq!(*now.lock().unwrap() > 20.0, waits);
            assert_eq!(sim.read_state().unwrap_err().code, "disconnected");
        }
    }
}
