//! Safety watchdog and logbook against recordings of the Python modules
//! (`tests/data/gen_safety_traces.py`).

use std::fs;
use std::path::PathBuf;

use mfs_core::logbook::{self, Logbook};
use mfs_core::safety::SafetyMonitor;
use mfs_core::types::{Aircraft, Controls, Phase, State};
use serde_json::{json, Value};

fn traces() -> Value {
    serde_json::from_str(include_str!("data/safety_log_traces.json")).unwrap()
}

fn phase(v: &Value) -> Phase {
    serde_json::from_value(v.clone()).unwrap()
}

#[test]
fn safety_matches_python() {
    for (n, run) in traces()["safety"].as_array().unwrap().iter().enumerate() {
        let ac = Aircraft {
            retractable_gear: run["retract"].as_bool().unwrap(),
            extra: run["extra"].as_object().unwrap().clone(),
            ..Aircraft::default()
        };
        let mut mon = SafetyMonitor::new(&ac);
        assert_eq!(mon.vne, run["vne"].as_f64().unwrap());
        for (i, s) in run["steps"].as_array().unwrap().iter().enumerate() {
            let st: State = serde_json::from_value(s["state"].clone()).unwrap();
            let cmd: Option<Controls> = serde_json::from_value(s["cmd"].clone()).unwrap();
            let r = mon.check(&st, phase(&s["phase"]), cmd.as_ref(), s["hand"].as_bool().unwrap());
            let want: Controls = serde_json::from_value(s["controls"].clone()).unwrap();
            assert_eq!(r.controls, want, "run {n} step {i}");
            assert_eq!(json!(r.alerts), s["alerts"], "run {n} step {i}");
            assert_eq!(r.go_around, s["go_around"].as_bool().unwrap(), "run {n} step {i}");
            assert_eq!(r.overrides, s["override"].as_bool().unwrap(), "run {n} step {i}");
        }
    }
}

fn temp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("mfs-log-{}-{name}", std::process::id()));
    let _ = fs::remove_dir_all(&d);
    fs::create_dir_all(&d).unwrap();
    d
}

/// The date lines depend on the machine's time zone and the recording time.
fn without_dates(s: &str) -> String {
    s.lines()
        .map(|l| if l.starts_with("- Date:") { "- Date:".to_string() } else { l.to_string() })
        .map(|l| match (l.starts_with("- 2"), l.split_once(" | ")) {
            (true, Some((_, rest))) => format!("- | {}", rest.split(" | [").next().unwrap()),
            _ => l,
        })
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn reports_match_python() {
    for case in traces()["logs"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let d = temp(name);
        let path = d.join(format!("{name}.jsonl"));
        let body: String = case["records"].as_array().unwrap().iter().map(|r| format!("{r}\n")).collect();
        fs::write(&path, body + "{\"k\": \"trunc").unwrap();
        assert_eq!(logbook::summarize(&path).unwrap(), case["summary"].as_str().unwrap());
        let extra = case["extra"].as_object().unwrap();
        let (note, _) = logbook::build_flight_note(&path, extra).unwrap();
        assert_eq!(without_dates(&note), without_dates(case["note"].as_str().unwrap()));
        let notes = d.join("notes");
        let first = logbook::write_flight_note(&path, Some(&notes), extra, None).unwrap();
        let second = logbook::write_flight_note(&path, Some(&notes), extra, None).unwrap();
        assert_ne!(first, second);
        let index = fs::read_to_string(notes.join("INDEX.md")).unwrap();
        assert_eq!(without_dates(&index), without_dates(case["index"].as_str().unwrap()));
        assert_eq!(logbook::recent_notes(&notes, 5).len(), 2);
        fs::remove_dir_all(&d).unwrap();
    }
}

#[test]
fn writes_the_same_records() {
    let d = temp("write");
    let mut log = Logbook::create(&d, Some("run")).unwrap();
    log.meta(json!({"aircraft": "Cessna 172 (G1000)", "origin": "LOWI", "destination": "LOWS"}));
    log.phase(1.0, Phase::Preflight, Phase::Takeoff, "go");
    let st =
        State { t: 2.0, ias_kt: 62.4, on_ground: false, alt_msl_ft: 1900.1234567, fuel_gal: 40.0, ..State::default() };
    log.sample(&st, Phase::Takeoff, false);
    log.sample(&st, Phase::Takeoff, false); // inside the sample period
    let status = json!({"cross_m": -3.25, "phase": "roll"});
    log.status(3.0, Phase::Takeoff, status.as_object().unwrap());
    let cmd = Controls { throttle: Some(0.12345), ..Controls::default() };
    log.command(41.0, Phase::Done, &State::default(), &cmd, json!({"xtk_m": 1.5}).as_object().unwrap());
    log.close();
    let got = logbook::read(log.path.as_ref().unwrap()).unwrap();
    assert_eq!(got.len(), 5);
    assert_eq!(log.events.len(), 3);
    let want = &traces()["logs"][0]["records"];
    for (g, w) in [(1, 1), (2, 2), (3, 5)] {
        assert_eq!(got[g], want[w]);
    }
    assert_eq!(got[4]["c_throttle"], json!(0.123));
    assert_eq!(Logbook::create(&d, Some("run")).unwrap().path.unwrap(), d.join("run_1.jsonl"));
    fs::remove_dir_all(&d).unwrap();
}
