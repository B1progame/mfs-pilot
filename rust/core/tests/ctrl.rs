//! Replays traces recorded from the Python controllers (flying the Python fake sim) and checks that
//! the Rust controllers give the same commands, status values and sim calls for the same states.

use mfs_core::ctrl::approach::{plan_arrival, Approach, ApproachOptions, GoAround};
use mfs_core::ctrl::enroute::{Enroute, Mode, Options};
use mfs_core::ctrl::landing::{Landing, LandingOptions};
use mfs_core::ctrl::takeoff::Takeoff;
use mfs_core::ctrl::taxi::TaxiController;
use mfs_core::types::{Aircraft, Controls, Runway, Sim, SimResult, State, Waypoint};
use serde_json::{json, Map, Value};

#[derive(Default)]
struct Rec {
    step: usize,
    calls: Vec<Value>,
}

impl Sim for Rec {
    fn connect(&mut self) -> SimResult<()> {
        Ok(())
    }
    fn read(&mut self) -> SimResult<State> {
        Ok(State::default())
    }
    fn apply(&mut self, _: &Controls) -> SimResult<()> {
        Ok(())
    }
    fn event(&mut self, name: &str, _: Option<i64>) -> SimResult<()> {
        self.calls.push(json!([self.step, name]));
        Ok(())
    }
    fn set_var(&mut self, _: &str, _: f64, _: &str) -> SimResult<()> {
        Ok(())
    }
    fn set_ap_targets(&mut self, hdg: Option<f64>, alt: Option<f64>, vs: Option<f64>, _: Option<f64>) -> SimResult<()> {
        self.calls.push(json!([self.step, "targets", hdg, alt, vs]));
        Ok(())
    }
    fn set_sim_rate(&mut self, _: f64) -> SimResult<()> {
        Ok(())
    }
    fn tick(&mut self, _: f64) -> SimResult<()> {
        Ok(())
    }
    fn close(&mut self) -> SimResult<()> {
        Ok(())
    }
}

fn traces() -> Value {
    serde_json::from_str(include_str!("data/ctrl_traces.json")).unwrap()
}

fn parse<T: serde::de::DeserializeOwned>(v: &Value) -> T {
    serde_json::from_value(v.clone()).unwrap()
}

fn assert_same(got: &Value, want: &Value, at: &str) {
    match (got, want) {
        (Value::Number(a), Value::Number(b)) => {
            let (a, b) = (a.as_f64().unwrap(), b.as_f64().unwrap());
            assert!((a - b).abs() <= 1e-6 * b.abs().max(1.0), "{at}: got {a}, Python {b}");
        }
        (Value::Object(a), Value::Object(b)) => {
            let keys = |m: &Map<String, Value>| {
                let mut k: Vec<_> = m.keys().cloned().collect();
                k.sort();
                k
            };
            assert_eq!(keys(a), keys(b), "{at}: keys");
            for (k, v) in a {
                assert_same(v, &b[k], &format!("{at}.{k}"));
            }
        }
        (Value::Array(a), Value::Array(b)) => {
            assert_eq!(a.len(), b.len(), "{at}: length, got {a:?}, Python {b:?}");
            for (i, (x, y)) in a.iter().zip(b).enumerate() {
                assert_same(x, y, &format!("{at}[{i}]"));
            }
        }
        _ => assert_eq!(got, want, "{at}"),
    }
}

/// Feed every recorded state to `step` and compare wherever Python's output was recorded.
fn replay(name: &str, trace: &Value, mut step: impl FnMut(usize, &State, f64, &mut Rec) -> (Controls, Value)) {
    let dt = trace["dt"].as_f64().unwrap();
    let mut rec = Rec::default();
    let mut state = Map::new();
    for (i, frame) in trace["frames"].as_array().unwrap().iter().enumerate() {
        for (k, v) in frame["s"].as_object().unwrap() {
            state.insert(k.clone(), v.clone());
        }
        let st: State = parse(&Value::Object(state.clone()));
        rec.step = i;
        let (c, status) = step(i, &st, dt, &mut rec);
        if let Some(want) = frame.get("c") {
            let mut got = serde_json::to_value(c).unwrap();
            got.as_object_mut().unwrap().retain(|_, v| !v.is_null());
            assert_same(&got, want, &format!("{name} step {i} controls"));
            assert_same(&status, &frame["st"], &format!("{name} step {i} status"));
        }
    }
    assert_same(&Value::Array(rec.calls), &trace["calls"], &format!("{name} sim calls"));
}

#[test]
fn takeoff_matches_python() {
    let t = &traces()["takeoff"];
    let mut ctl = Takeoff::new(&parse::<Aircraft>(&t["aircraft"]), &parse::<Runway>(&t["runway"]));
    replay("takeoff", t, |_, st, dt, sim| {
        let c = ctl.step(st, dt, Some(sim));
        (c, Value::Object(ctl.status.clone()))
    });
    assert!(ctl.done && !ctl.failed);
}

#[test]
fn taxi_matches_python() {
    let t = &traces()["taxi"];
    let mut ctl = TaxiController::new(&parse::<Aircraft>(&t["aircraft"]));
    let route: Vec<(f64, f64)> = parse(&t["route"]);
    ctl.set_route(&route, &parse::<Vec<usize>>(&t["hold_short"]), &[]);
    replay("taxi", t, |i, st, dt, _| {
        match t["actions"].get(i.to_string()).and_then(Value::as_str) {
            Some("stop") => ctl.stop_hold(),
            Some("resume") => ctl.resume(),
            Some("release") => ctl.release_hold(),
            _ => {}
        }
        let c = ctl.update(st, dt);
        (c, serde_json::to_value(ctl.status()).unwrap())
    });
    assert!(ctl.done());
}

fn enroute(name: &str) -> Enroute {
    let t = &traces()[name];
    let wps: Vec<Waypoint> = parse(&t["waypoints"]);
    let mode = if t["mode"] == "hand" { Mode::Hand } else { Mode::Auto };
    let mut ctl = Enroute::new(
        &parse::<Aircraft>(&t["aircraft"]),
        &wps,
        t["cruise"].as_f64().unwrap(),
        Options { mode, ..Options::default() },
    );
    replay(name, t, |_, st, dt, sim| {
        let c = ctl.step(st, dt, Some(sim)).unwrap();
        (c, Value::Object(ctl.status.clone()))
    });
    ctl
}

#[test]
fn enroute_hand_matches_python() {
    assert!(enroute("enroute_hand").done);
}

#[test]
fn enroute_autopilot_matches_python() {
    let ctl = enroute("enroute_ap");
    assert!(ctl.done && ctl.mode == Mode::Ap);
}

#[test]
fn enroute_autopilot_failure_matches_python() {
    assert!(enroute("enroute_ap_fail").ap_fail_reason.is_some());
}

#[test]
fn approach_matches_python() {
    let t = &traces()["approach"];
    let mut ctl =
        Approach::new(&parse::<Aircraft>(&t["aircraft"]), &parse::<Runway>(&t["runway"]), ApproachOptions::default());
    replay("approach", t, |_, st, dt, sim| {
        let c = ctl.step(st, dt, Some(sim));
        (c, Value::Object(ctl.status.clone()))
    });
    assert!(ctl.done && !ctl.go_around);
}

#[test]
fn go_around_matches_python() {
    let t = &traces()["goaround"];
    let mut ctl = GoAround::new(&parse::<Aircraft>(&t["aircraft"]), &parse::<Runway>(&t["runway"]), 2200.0);
    replay("goaround", t, |_, st, dt, sim| {
        let c = ctl.step(st, dt, Some(sim));
        (c, Value::Object(ctl.status.clone()))
    });
    assert!(ctl.done);
}

fn landing(name: &str, opts: LandingOptions) {
    let t = &traces()[name];
    let mut ctl = Landing::new(&parse::<Aircraft>(&t["aircraft"]), &parse::<Runway>(&t["runway"]), opts);
    replay(name, t, |_, st, dt, sim| {
        let c = ctl.step(st, dt, Some(sim));
        (c, Value::Object(ctl.status.clone()))
    });
    assert!(ctl.done && !ctl.go_around);
}

#[test]
fn landing_matches_python() {
    landing("landing", LandingOptions::default());
}

#[test]
fn deadstick_landing_matches_python() {
    landing("deadstick", LandingOptions { deadstick: true, ..LandingOptions::default() });
}

#[test]
fn arrival_plan_matches_python() {
    let t = traces();
    let trace = &t["deadstick"];
    let wps = plan_arrival(&parse(&trace["aircraft"]), &parse(&trace["runway"]), 47.05, 11.05, None);
    assert_same(&serde_json::to_value(wps).unwrap(), &t["plan_arrival"], "plan_arrival");
}
