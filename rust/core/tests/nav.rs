//! The Rust navigation and divert code against results of the Python one (`tests/data/nav_traces.json`).

use std::path::{Path, PathBuf};

use mfs_core::divert::{min_runway_m, parse_airport_list, AirportSource, Candidate};
use mfs_core::nav::facility::{
    build_graph, decode_facility_record, load_cached, Facility, FacilityCollector, FacilityError, FacilityRead,
};
use mfs_core::nav::taxi_graph::{fillet_path, parse_taxi_clearance, TaxiGraph};
use mfs_core::types::{Aircraft, Runway};
use serde_json::{json, Value};

fn traces() -> Value {
    serde_json::from_str(include_str!("data/nav_traces.json")).unwrap()
}

fn assert_same(got: &Value, want: &Value, at: &str) {
    match (got, want) {
        (Value::Number(a), Value::Number(b)) => {
            let (a, b) = (a.as_f64().unwrap(), b.as_f64().unwrap());
            assert!((a - b).abs() <= 1e-10 * b.abs().max(1.0), "{at}: {a} != {b}");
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
            assert_eq!(a.len(), b.len(), "{at}: length {got} != {want}");
            for (i, (a, b)) in a.iter().zip(b).enumerate() {
                assert_same(a, b, &format!("{at}[{i}]"));
            }
        }
        _ => assert_eq!(got, want, "{at}"),
    }
}

fn hex(v: &Value) -> Vec<u8> {
    let s = v.as_str().unwrap();
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

fn list<T: serde::de::DeserializeOwned>(v: &Value) -> T {
    serde_json::from_value(v.clone()).unwrap()
}

fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("mfs-nav-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn clearances_and_fillets() {
    let t = traces();
    for c in t["clearances"].as_array().unwrap() {
        let text = c["text"].as_str().unwrap();
        let (names, hold) = parse_taxi_clearance(text);
        assert_eq!(json!([names, hold]), c["out"], "{text:?}");
    }
    for (i, f) in t["fillets"].as_array().unwrap().iter().enumerate() {
        let pts: Vec<(f64, f64)> = list(&f["pts"]);
        let out = fillet_path(&pts, f["radius"].as_f64().unwrap(), f["step"].as_f64().unwrap());
        assert_same(&json!(out), &f["out"], &format!("fillet{i}"));
    }
}

#[test]
fn facility_records_and_airport_list() {
    let t = traces();
    for (i, r) in t["records"].as_array().unwrap().iter().enumerate() {
        match decode_facility_record(r["type"].as_u64().unwrap() as u32, &hex(&r["hex"])) {
            Ok(rec) => assert_same(&serde_json::to_value(rec).unwrap(), &r["out"], &format!("record{i}")),
            Err(e) => assert_eq!(Some(e.0.as_str()), r["error"].as_str(), "record{i}"),
        }
    }
    for (i, l) in t["lists"].as_array().unwrap().iter().enumerate() {
        assert_same(&json!(parse_airport_list(&hex(&l["hex"]))), &l["out"], &format!("list{i}"));
    }
}

fn run_queries(g: &TaxiGraph, queries: &Value, at: &str) {
    for (i, q) in queries.as_array().unwrap().iter().enumerate() {
        let at = format!("{at} query{i} {}", q["op"]);
        let start = || q["start"].as_i64().unwrap();
        let got = match q["op"].as_str().unwrap() {
            "to_runway" => json!(g.route_to_runway(start(), q["ident"].as_str().unwrap(), q["line_up"].as_bool().unwrap())),
            "to_parking" => json!(g.route_to_parking(start(), q["spot"].as_str())),
            "route" => json!(g.route(start(), q["goal"].as_i64().unwrap())),
            "by_names" => {
                let names: Vec<String> = list(&q["names"]);
                let until: Option<Vec<i64>> = list(&q["until"]);
                json!(g.route_by_names(start(), &names, until.as_deref()))
            }
            "waypoints" => {
                let route: Vec<i64> = list(&q["route"]);
                let wp = g.route_waypoints(&route, 15.0, 2.0, Some(list(&q["start"])), None);
                assert_eq!(wp.len() as u64, q["count"].as_u64().unwrap(), "{at}");
                let mut sample: Vec<_> = wp.iter().step_by(25).copied().collect();
                sample.push(*wp.last().unwrap());
                json!(sample)
            }
            "nearest" => {
                let p: (f64, f64) = list(&q["at"]);
                json!(g.nearest_node(p.0, p.1, Some(300.0)))
            }
            op => panic!("unknown {op}"),
        };
        assert_same(&got, &q["out"], &at);
    }
}

fn collect(airport: &Value) -> FacilityCollector {
    let mut col = FacilityCollector::default();
    for p in airport["packets"].as_array().unwrap() {
        col.add_packet(&hex(p)).unwrap();
    }
    col
}

#[test]
fn made_up_airports() {
    for (i, a) in traces()["synth"].as_array().unwrap().iter().enumerate() {
        let col = collect(a);
        let fac = col.result();
        assert_eq!(col.complete(), a["complete"].as_bool().unwrap());
        assert!(col.errors.is_empty());
        let mut got = serde_json::to_value(&fac).unwrap();
        // Python's dicts carry the record type
        for (key, kind) in [("runways", "runway"), ("taxi_points", "taxi_point"), ("taxi_parkings", "taxi_parking"), ("taxi_paths", "taxi_path")] {
            got[key].as_array_mut().unwrap().iter_mut().for_each(|r| r["type"] = json!(kind));
        }
        got["airport"]["type"] = json!("airport");
        got["taxi_names"] = fac.taxi_names.iter().map(|n| json!({"type": "taxi_name", "name": n})).collect();
        assert_same(&got, &a["facility"], &format!("synth{i} facility"));

        let g = build_graph(&fac).unwrap();
        assert_same(&g.to_value(), &a["graph"], &format!("synth{i} graph"));
        assert_same(&json!(g.runway_holds), &a["holds"], &format!("synth{i} holds"));
        run_queries(&g, &a["queries"], &format!("synth{i}"));

        // through the JSON file and back
        let path = temp_dir(&format!("save{i}")).join("x.json");
        g.save(&path).unwrap();
        let back = TaxiGraph::load(&path).unwrap();
        assert_same(&back.to_value(), &a["graph"], &format!("synth{i} reloaded"));
        run_queries(&back, &a["queries"], &format!("synth{i} reloaded"));
        std::fs::remove_dir_all(path.parent().unwrap()).unwrap();
    }
}

fn fnv(data: &[u8]) -> String {
    let h = data.iter().fold(0xcbf29ce484222325u64, |h, &b| (h ^ b as u64).wrapping_mul(0x100000001b3));
    format!("{h:016x}")
}

/// The cached airports of this PC. They are not in git: missing or changed files are skipped.
#[test]
fn cached_airports() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../profiles/airports");
    let mut checked = 0;
    for a in traces()["real"].as_array().unwrap() {
        let file = a["file"].as_str().unwrap();
        let Ok(data) = std::fs::read(root.join(file)) else { continue };
        if fnv(&data) != a["hash"].as_str().unwrap() {
            continue;
        }
        let g = load_cached(file.trim_end_matches(".json"), &root).unwrap();
        assert_eq!(g.edges().len() as u64, a["edges"].as_u64().unwrap(), "{file}");
        assert_same(&json!(g.runway_holds), &a["holds"], file);
        run_queries(&g, &a["queries"], file);
        checked += 1;
    }
    println!("checked {checked} cached airports");
}

struct Reader {
    airports: Vec<Facility>,
    surfaces: Value,
}

impl FacilityRead for Reader {
    fn read_airport(&self, icao: &str, _: f64) -> Result<Facility, FacilityError> {
        let found = self.airports.iter().find(|f| f.airport.as_ref().is_some_and(|a| a.ident == icao));
        found.cloned().ok_or_else(|| FacilityError("unknown airport".into()))
    }
    fn read_surfaces(&self, icao: &str) -> Result<Vec<Option<i32>>, FacilityError> {
        Ok(list(&self.surfaces[icao]))
    }
}

fn summary(cands: &[Candidate]) -> Value {
    cands
        .iter()
        .map(|c| {
            json!({"icao": c.icao, "ident": c.runway.ident, "dist_nm": c.dist_nm, "length_m": c.length_m,
                   "paved": c.paved, "headwind_kt": c.headwind_kt, "too_short": c.too_short,
                   "elevation_ft": c.runway.elevation_ft, "width_m": c.runway.width_m, "heading": c.runway.heading_true})
        })
        .collect()
}

#[test]
fn divert_candidates() {
    let t = traces();
    let airports: Vec<Facility> = t["synth"].as_array().unwrap().iter().map(|a| collect(a).result()).collect();
    let extra: Vec<Runway> = list(&t["extra"]);
    for (i, d) in t["divert"].as_array().unwrap().iter().enumerate() {
        let mut ac = Aircraft::default();
        ac.v_ref = d["v_ref"].as_f64().unwrap();
        if !d["need"].is_null() {
            ac.extra.insert("min_runway_m".into(), d["need"].clone());
        }
        assert_same(&json!(min_runway_m(&ac)), &d["min_m"], "min_runway_m");
        let wind: Option<(f64, f64)> = list(&d["wind"]);
        let (lat, want) = (d["lat"].as_f64().unwrap(), d["want"].as_u64().unwrap() as usize);
        let root = temp_dir(&format!("divert{i}"));

        let mut source = AirportSource::new(&root);
        source.reader = Some(Box::new(Reader { airports: airports.clone(), surfaces: t["surfaces"].clone() }));
        let mut positions: Vec<_> = airports
            .iter()
            .map(|f| f.airport.as_ref().map(|a| (a.ident.clone(), a.lat, a.lon, 500.0)).unwrap())
            .collect();
        positions.push(("NONE".into(), 47.01, 11.0, 0.0));
        source.list = Some(Box::new(move || Ok(positions.clone())));
        let first = source.candidates(&ac, lat, 11.0, wind, 123.0, &extra, want, 10);
        assert_same(&summary(&first), &d["first"], &format!("divert{i} first"));

        let again = AirportSource::new(&root).candidates(&ac, lat, 11.0, wind, 123.0, &extra, want, 10);
        assert_same(&summary(&again), &d["cached"], &format!("divert{i} cached"));
        std::fs::remove_dir_all(&root).unwrap();
    }
}
