//! Whole flights of the pilot on the fake sim, compared with recordings of the Python pilot
//! (`tests/data/gen_pilot_traces.py`).

use mfs_core::nav::taxi_graph::TaxiGraph;
use mfs_core::pilot::services::WeatherRules;
use mfs_core::pilot::services::{AirportSource, Candidate};
use mfs_core::pilot::{Pilot, PilotOptions, RatePolicy};
use mfs_core::sim::fake::{FakeOptions, FakeSim};
use mfs_core::types::{Aircraft, Phase, Plan, Runway, Waypoint};
use serde_json::{json, Value};
use std::sync::Arc;

fn f(v: &Value) -> f64 {
    v.as_f64().unwrap()
}

/// Always offers the one alternate of the recording.
struct Alternate(Runway);

impl AirportSource for Alternate {
    fn candidates(
        &mut self,
        _: &Aircraft,
        _: f64,
        _: f64,
        _: Option<(f64, f64)>,
        _: f64,
        _: &[Runway],
    ) -> Vec<Candidate> {
        vec![Candidate {
            icao: "DEMC".into(),
            runway: self.0.clone(),
            dist_nm: 10.8,
            length_m: 1400.0,
            paved: Some(true),
            headwind_kt: 4.0,
            too_short: false,
            graph: None,
        }]
    }
}

fn check(run: &Value, every: u64) {
    let name = run["name"].as_str().unwrap();
    let dep: Runway = serde_json::from_value(run["dep"].clone()).unwrap();
    let arr: Runway = serde_json::from_value(run["arr"].clone()).unwrap();
    let o = FakeOptions {
        aircraft: run["model"].as_str().unwrap().into(),
        ap_available: run["ap"].as_bool(),
        ground_elev_ft: run["ground"].as_f64().unwrap_or(500.0),
        seed: run["seed"].as_u64().unwrap(),
        wind_kt: f(&run["wind"]),
        wind_from_deg: run["wind_from"].as_f64().unwrap_or(130.0),
        parking_brake: Some(true),
        runways: vec![dep.clone(), arr.clone()],
        ils_runway: Some(arr.clone()),
        ..FakeOptions::default()
    };
    let heading = run["start"][2].as_f64().unwrap_or(90.0);
    let mut sim = FakeSim::new(f(&run["start"][0]), f(&run["start"][1]), heading, o);
    if !run["paved"].is_null() {
        sim.paved = serde_json::from_value(run["paved"].clone()).unwrap();
    }
    assert!(run["ticks"].as_u64().unwrap() > 1000, "{name}");
    let demo = run["plan"].is_null();
    let mid = if demo { &run["mid"] } else { &run["plan"]["mid"] };
    let plan = Plan {
        origin: "DEMA".into(),
        destination: "DEMB".into(),
        dep_runway: dep,
        arr_runway: arr,
        cruise_alt_ft: f(if demo { &run["cruise"] } else { &run["plan"]["cruise"] }),
        waypoints: vec![Waypoint { lat: f(&mid[0]), lon: f(&mid[1]), alt_ft: None, name: "MID".into() }],
        parking_lat: run["parking"][0].as_f64().unwrap_or(0.0),
        parking_lon: run["parking"][1].as_f64().unwrap_or(0.0),
    };
    let graph = |key: &str| {
        let g = &run[key];
        (!g.is_null()).then(|| Arc::new(TaxiGraph::from_json(&g.to_string()).unwrap()))
    };
    let mut rate = RatePolicy::default();
    if f(&run["manual"]) != 0.0 {
        rate.mode = "manual".into();
        rate.user_rate = f(&run["manual"]);
    }
    let alternate: Option<Runway> = serde_json::from_value(run["divert"].clone()).unwrap();
    let divert = alternate.is_some();
    let options = PilotOptions {
        graph: graph("graph"),
        arr_graph: graph("arr_graph"),
        airports: alternate.map(|rw| Box::new(Alternate(rw)) as Box<dyn AirportSource>),
        rate,
        weather_rules: WeatherRules { check: false, ..WeatherRules::default() },
        write_note: false,
        ..PilotOptions::default()
    };
    let ac = sim.ac.clone();
    let mut pilot = Pilot::new(sim, ac, plan, options).unwrap();
    let frames = run["frames"].as_array().unwrap();
    let (mut forced, mut asked, mut ticks, mut next) = (false, false, 0, 0);
    for tick in 0..200_000u64 {
        ticks = tick;
        pilot.step().unwrap();
        if tick % every == 0 {
            let st = pilot.state.as_ref().unwrap();
            let want = &frames[next];
            next += 1;
            let at =
                format!("{name} tick {tick}: got {:?}/{} alt {} want {want}", pilot.phase, pilot.sub, st.alt_msl_ft);
            assert_eq!(json!(pilot.phase), want[1], "{at}");
            assert_eq!(json!(pilot.sub), want[2], "{at}");
            for (i, (got, tol)) in [
                (st.lat, 2e-4),
                (st.lon, 3e-4),
                (st.alt_msl_ft, 30.0),
                (st.ias_kt, 3.0),
                (st.heading_true, 4.0),
                (st.sim_rate, 0.0),
            ]
            .into_iter()
            .enumerate()
            {
                assert!((got - f(&want[3 + i])).abs() <= tol, "{at} (column {i}: {got})");
            }
        }
        if run["go_around"].as_bool().unwrap()
            && !forced
            && pilot.phase == Phase::Approach
            && pilot.sub.is_empty()
            && pilot.state.as_ref().unwrap().alt_agl_ft < 900.0
        {
            pilot.go_around("test");
            forced = true;
        }
        if divert && !asked && pilot.phase == Phase::Cruise {
            asked = pilot.request_divert(false);
        }
        if matches!(pilot.phase, Phase::Done | Phase::Abort) {
            break;
        }
    }
    let s = pilot.summary();
    assert_eq!(json!(s.phase), run["phase"], "{name}: {}", s.reason);
    assert_eq!((s.ok, s.reason.as_str()), (run["ok"].as_bool().unwrap(), run["reason"].as_str().unwrap()), "{name}");
    assert_eq!(s.go_arounds as u64, run["go_arounds"].as_u64().unwrap(), "{name}");
    let got: Vec<(String, f64, String)> = pilot
        .o
        .logger
        .events
        .iter()
        .filter(|e| ["event", "phase", "touchdown"].contains(&e["k"].as_str().unwrap()))
        .map(|e| {
            let label = e["name"].as_str().or(e["to"].as_str()).unwrap_or("touchdown");
            (e["k"].as_str().unwrap().to_string(), f(&e["t"]), label.to_string())
        })
        .collect();
    let want = run["events"].as_array().unwrap();
    for (g, w) in got.iter().zip(want) {
        assert_eq!((g.0.as_str(), g.2.as_str()), (w[0].as_str().unwrap(), w[2].as_str().unwrap()), "{name}: {g:?} {w}");
        assert!((g.1 - f(&w[1])).abs() < 1.0, "{name}: {g:?} {w}");
    }
    assert_eq!(got.len(), want.len(), "{name}");
    let off = ticks.abs_diff(run["ticks"].as_u64().unwrap());
    assert!(off <= 20, "{name}: {ticks} ticks");
}

#[test]
fn flights_match_python() {
    let traces: Value = serde_json::from_str(include_str!("data/pilot_traces.json")).unwrap();
    for run in traces["runs"].as_array().unwrap() {
        check(run, traces["every"].as_u64().unwrap());
    }
}

/// Parked away from the runway with no taxi graph: hold still and wait for the user.
#[test]
fn never_drives_blind_without_a_graph() {
    let dep = Runway::new("DEMA", "09", 47.0, 11.0, 90.0, 1400.0);
    let options = FakeOptions { parking_brake: Some(true), ..FakeOptions::default() };
    let sim = FakeSim::new(47.003, 11.0, 0.0, options);
    let plan = Plan {
        origin: "DEMA".into(),
        destination: "DEMA".into(),
        dep_runway: dep.clone(),
        arr_runway: dep,
        cruise_alt_ft: 3000.0,
        waypoints: Vec::new(),
        parking_lat: 0.0,
        parking_lon: 0.0,
    };
    let ac = sim.ac.clone();
    let o = PilotOptions { stop_after: Some("taxi_out".into()), ..PilotOptions::default() };
    let mut pilot = Pilot::new(sim, ac, plan, o).unwrap();
    for _ in 0..3000 {
        pilot.step().unwrap();
    }
    assert_eq!((pilot.phase, pilot.sub), (Phase::TaxiOut, "blocked"));
    let st = pilot.state.as_ref().unwrap();
    assert!((st.lat - 47.003).abs() < 1e-5 && (st.lon - 11.0).abs() < 1e-5);
}
