use std::fs;
use std::path::{Path, PathBuf};

use mfs_core::profile::*;
use mfs_core::types::{Aircraft, Controls, Phase};
use serde_json::{json, Value};

fn profiles() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../profiles")
}

fn temp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("mfs-core-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&d);
    fs::create_dir_all(&d).unwrap();
    d
}

fn dict(v: Value) -> Result<Aircraft, ProfileError> {
    from_dict(v.as_object().unwrap())
}

#[test]
fn every_shipped_profile_loads() {
    let count = fs::read_dir(profiles())
        .unwrap()
        .filter(|e| e.as_ref().unwrap().path().extension().is_some_and(|x| x == "json"))
        .count();
    let all = load_all(profiles()).unwrap_or_else(|e| panic!("{e}"));
    assert!(count >= 5);
    assert_eq!(all.len(), count);
}

#[test]
fn matches_titles_like_python() {
    let name = |t: &str| load_for_title(t, profiles()).name;
    assert_eq!(name("Cessna 172 Skyhawk G1000"), "Cessna 172 Skyhawk (G1000 NXi / steam)");
    assert_eq!(name("Airbus A320neo"), "Airbus A320neo (stock)");
    assert_eq!(name("Zzz"), "generic");
    assert_eq!(load_for_title("Zzz", "does-not-exist"), generic());
}

#[test]
fn from_dict_rules() {
    let ac = dict(json!({"name": "x", "title_match": "Foo", "engines": 2.0, "_comment": 1})).unwrap();
    assert_eq!(ac.title_match, vec!["Foo".to_string()]);
    assert_eq!(ac.engines, 2);
    assert_eq!(match_score(&ac, "a FOO b"), 3);
    let err = |v| dict(v).unwrap_err().to_string();
    assert!(err(json!({"name": "x", "title_match": [], "zz": 1, "aa": 2}))
        .contains(r#"["aa", "zz"]"#));
    assert!(err(json!({"name": "x"})).contains("needs 'name' and 'title_match'"));
    assert!(err(json!({"name": "x", "title_match": [], "vr": "fast"})).contains("vr"));
    let e = err(json!({"name": "x", "title_match": [], "flaps_takeoff": 2, "elevator_sign": 0,
                       "start_sequence": [{"wait": 1}]}));
    for part in ["flaps_takeoff must be within", "elevator_sign must be", "start_sequence[0]"] {
        assert!(e.contains(part), "{e}");
    }
}

#[test]
fn derived_values_match_python() {
    let a = build_derived("T", "piston", &DesignData::default()).unwrap();
    assert_eq!((a.vr, a.v_climb, a.v_app, a.v_ref, a.v_flap_extend), (60.0, 70.0, 63.2, 55.2, 76.5));
    let d = DesignData { vs0: 101.3, vs1: 123.7, flap_positions: 5, engines: 2, ..Default::default() };
    let j = build_derived("J", "jet", &d).unwrap();
    assert_eq!(
        (j.vr, j.v_climb, j.v_app, j.v_ref, j.v_flap_extend),
        (148.4, 204.1, 141.7, 131.7, 182.3)
    );
    assert!(j.has_autothrottle);
}

struct FakeSim;

impl AircraftData for FakeSim {
    fn detect_aircraft_title(&mut self) -> String {
        "Some New Jet! 900".into()
    }
    fn read_var(&mut self, name: &str, _unit: &str) -> Option<f64> {
        match name {
            "ENGINE TYPE" => Some(1.0),
            "DESIGN SPEED VS1" => Some(120.0),
            _ => None,
        }
    }
}

#[test]
fn derive_caches_and_reloads() {
    let dir = temp("derive");
    let first = derive_profile(&mut FakeSim, &dir, true, false).unwrap();
    assert!(first.has_autothrottle && first.has_gps_ap);
    let cache = dir.join("auto").join("some_new_jet_900.json");
    assert_eq!(load(&cache).unwrap(), first);
    assert_eq!(derive_profile(&mut FakeSim, &dir, true, false).unwrap(), first);
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn types_basics() {
    let a = Controls { elevator: Some(0.1), gear: Some(true), ..Default::default() };
    let b = Controls { elevator: Some(0.5), ..Default::default() };
    assert_eq!(a.merged(&b), Controls { elevator: Some(0.5), ..a });
    assert_eq!(serde_json::to_value(Phase::EngineStart).unwrap(), json!("engine_start"));
    assert_eq!(Phase::TaxiIn.as_str(), "taxi_in");
}

struct Titled(&'static str, f64);

impl AircraftData for Titled {
    fn detect_aircraft_title(&mut self) -> String {
        self.0.into()
    }
    fn read_var(&mut self, name: &str, _unit: &str) -> Option<f64> {
        (name == "DESIGN SPEED VS1").then_some(self.1)
    }
}

#[test]
fn sim_speeds_beat_only_unverified_profiles() {
    let written = load_for_title("Cessna 208", profiles());
    let ac = derive_profile(&mut Titled("Cessna 208", 65.0), profiles(), false, false).unwrap();
    assert_eq!(ac.v_stall_clean, 65.0);
    assert_eq!((ac.v_ref, ac.v_app), (written.v_ref, written.v_app));
    let ac = derive_profile(&mut Titled("Cessna 172", 65.0), profiles(), false, false).unwrap();
    assert_eq!(ac, load_for_title("Cessna 172", profiles()));
}
