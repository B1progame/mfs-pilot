//! Compares the Rust radio logic with Python results (tests/data/gen_atc_traces.py).
use mfs_core::atc::commbus::{parse_payload, Choice, CommBusAtcReader, FragmentAssembler};
use mfs_core::atc::menu::{detect_region, parse_options, pick_ack_option, AtcMenu, AtcOption, MenuIo};
use mfs_core::atc::policy::{choose_any, choose_option, goals_for, parse_clearance, score_option, AtcGoal, PRIORITY};
use mfs_core::atc::agent::{AgentIo, AtcAgent};
use mfs_core::ui::ocr::{group_rows, normalize, partial_similarity, similarity, Ocr, OcrItem};
use mfs_core::ui::Image;
use serde_json::Value;

fn data() -> Value {
    serde_json::from_str(include_str!("data/atc_traces.json")).unwrap()
}

fn list<'a>(v: &'a Value, key: &str) -> &'a Vec<Value> {
    v[key].as_array().unwrap()
}

fn goal(name: &str) -> AtcGoal {
    AtcGoal::ALL.into_iter().find(|g| g.name() == name).unwrap()
}

fn options(v: &Value) -> Vec<AtcOption> {
    v.as_array().unwrap().iter().map(|o| AtcOption::new(o[0].as_u64().unwrap() as u32, o[1].as_str().unwrap())).collect()
}

fn items(v: &Value) -> Vec<OcrItem> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|i| {
            let b = |k: usize| i[1][k].as_f64().unwrap();
            OcrItem::new(i[0].as_str().unwrap(), [b(0), b(1), b(2), b(3)], i[2].as_f64().unwrap())
        })
        .collect()
}

#[test]
fn similarity_and_scores_match_python() {
    let d = data();
    for s in list(&d, "sims") {
        let (a, b) = (s[0].as_str().unwrap(), s[1].as_str().unwrap());
        assert_eq!(similarity(a, b), s[2].as_f64().unwrap(), "{a:?} {b:?}");
        assert_eq!(partial_similarity(a, b), s[3].as_f64().unwrap(), "{a:?} {b:?}");
    }
    for s in list(&d, "scores") {
        let text = s["text"].as_str().unwrap();
        for (g, want) in AtcGoal::ALL.into_iter().zip(list(s, "scores")) {
            assert_eq!(score_option(text, g), want.as_f64().unwrap(), "{text:?} {g:?}");
        }
    }
}

#[test]
fn choices_match_python() {
    for c in list(&data(), "choices") {
        let opts = options(&c["options"]);
        let g = goal(c["goal"].as_str().unwrap());
        let idx = |v: &Value| v.as_u64().map(|x| x as u32);
        assert_eq!(choose_option(&opts, g, true), idx(&c["choose"]), "{c}");
        assert_eq!(choose_option(&opts, g, false), idx(&c["strict"]), "{c}");
        let any = (!c["any"].is_null()).then(|| (goal(c["any"][0].as_str().unwrap()), idx(&c["any"][1]).unwrap()));
        assert_eq!(choose_any(&opts, &PRIORITY), any, "{c}");
        assert_eq!(pick_ack_option(&opts, normalize).map(|o| o.index), idx(&c["ack"]), "{c}");
    }
}

#[test]
fn clearances_match_python() {
    for c in list(&data(), "clearances") {
        let r = parse_clearance(c["raw"].as_str().unwrap());
        let got = serde_json::json!({
            "runway": r.runway, "taxiways": r.taxiways, "hold_short": r.hold_short,
            "hold_short_target": r.hold_short_target, "altitude_ft": r.altitude_ft, "flight_level": r.flight_level,
            "squawk": r.squawk, "frequency_mhz": r.frequency_mhz, "heading": r.heading,
            "cleared_takeoff": r.cleared_takeoff, "cleared_land": r.cleared_land, "line_up_wait": r.line_up_wait,
            "raw": r.raw, "target": r.target_altitude_ft(),
        });
        assert_eq!(&got, c);
    }
}

#[test]
fn menu_parsing_matches_python() {
    for m in list(&data(), "menus") {
        let it = items(&m["items"]);
        let rows: Vec<Value> = group_rows(&it, 0.6).into_iter().map(|(y, t)| serde_json::json!([y, t])).collect();
        assert_eq!(&rows, list(m, "rows"));
        assert_eq!(parse_options(&it), options(&m["options"]), "{m}");
        let region = detect_region(&it, 12.0).map(|r| serde_json::json!(r)).unwrap_or(Value::Null);
        assert_eq!(region, m["region"], "{m}");
    }
}

#[test]
fn payload_validation_matches_python() {
    for p in list(&data(), "payloads") {
        let got = parse_payload(p[0].as_str().unwrap().as_bytes()).err();
        assert_eq!(got, p[1].as_str(), "{p}");
    }
}

#[test]
fn commbus_reader_keeps_the_newest_snapshot() {
    let msg = br#"{"schema":"MFS_PILOT.ATC","v":1,"seq":3,"session":"s","kind":"atc","options":[{"text":"Request taxi","active":true,"menu_number":2},{"text":"off","active":false,"menu_number":3}]}"#;
    let mut r = CommBusAtcReader::new();
    assert_eq!(r.choose(1, 0.0), Choice::Fallback(1));
    assert!(!r.ingest_fragment(0, 2, &msg[..20], 0.0));
    assert!(r.ingest_fragment(1, 2, &msg[20..], 0.0));
    assert!(!r.ingest(msg, 1.0));
    assert_eq!(r.stale_dropped, 1);
    assert_eq!(r.options(4.0), Some(vec![AtcOption::new(2, "Request taxi")]));
    assert_eq!(r.options(6.0), None);
    assert_eq!(r.choose(2, 1.0), Choice::Panel(r#"{"seq":3,"index":2}"#.to_string()));
    let mut a = FragmentAssembler::default();
    assert_eq!(a.add(1, 2, b"x"), Err("fragment_sequence"));
    assert_eq!(a.add(0, 65, b"x"), Err("fragment_bounds"));
}

#[derive(Default)]
struct Fake {
    time: f64,
    keys: Vec<String>,
    menus: Vec<Vec<AtcOption>>,
    chosen: Vec<u32>,
}

impl MenuIo for Fake {
    fn grab(&mut self) -> Option<Image> {
        Some(Image::new(800, 600))
    }
    fn press_key(&mut self, key: &str) -> Result<(), String> {
        self.keys.push(key.to_string());
        Ok(())
    }
    fn sleep(&mut self, s: f64) {
        self.time += s;
    }
    fn now(&mut self) -> f64 {
        self.time
    }
}

impl AgentIo for Fake {
    fn read(&mut self) -> Result<Vec<AtcOption>, String> {
        Ok(self.menus.first().cloned().unwrap_or_default())
    }
    fn choose(&mut self, index: u32) {
        self.chosen.push(index);
        self.menus.remove(0);
    }
    fn sleep(&mut self, s: f64) {
        self.time += s;
    }
    fn now(&mut self) -> f64 {
        self.time
    }
}

struct FakeOcr;
impl Ocr for FakeOcr {
    fn read(&mut self, _: &Image) -> Vec<OcrItem> {
        vec![
            OcrItem::new("1. Request Taxi", [100.0, 100.0, 300.0, 120.0], 1.0),
            OcrItem::new("2. Exit menu", [100.0, 130.0, 300.0, 150.0], 1.0),
        ]
    }
}

#[test]
fn menu_reads_calibrates_and_presses_digits() {
    let path = std::env::temp_dir().join(format!("mfs-atc-{}.json", std::process::id()));
    let mut m = AtcMenu::new(Fake::default(), FakeOcr, Some(path.clone()));
    m.open().unwrap();
    assert_eq!(m.wait_for_menu(6.0, 0.4).len(), 2);
    assert_eq!(m.region, Some([88, 88, 312, 162]));
    assert_eq!(AtcMenu::new(Fake::default(), FakeOcr, Some(path.clone())).region, m.region);
    let _ = std::fs::remove_file(path);
    m.choose(10).unwrap();
    assert!(m.choose(11).is_err());
    m.close();
    assert_eq!(m.io.keys, ["`", "0", "`"]);
    assert!(m.wait_for_menu_change(1.0, 0.4, None).is_none());
}

#[test]
fn agent_chooses_and_acknowledges() {
    let fake = Fake {
        menus: vec![
            vec![AtcOption::new(1, "Request Taxi")],
            vec![AtcOption::new(3, "Roger, taxi via A")],
        ],
        ..Default::default()
    };
    let mut a = AtcAgent::new(fake);
    assert_eq!(a.request("taxi", goals_for("taxi")), None);
    assert_eq!(a.io.chosen, [1, 3]);
    assert_eq!(a.history, ["taxi: choose 1 'Request Taxi'", "taxi: ack 3"]);
    a.request("taxi", goals_for("taxi"));
    assert_eq!(a.history.last().unwrap(), "taxi: no options visible");
}

struct Blind;
impl Ocr for Blind {
    fn read(&mut self, _: &Image) -> Vec<OcrItem> {
        Vec::new()
    }
}

#[test]
fn menu_that_never_opens_is_left_alone_for_a_while() {
    let mut m = AtcMenu::new(Fake::default(), Blind, None);
    for _ in 0..2 {
        m.open().unwrap();
        assert!(m.wait_for_menu(3.0, 0.25).is_empty());
        m.close();
    }
    let (keys, time) = (m.io.keys.len(), m.io.time);
    assert!(m.unavailable());
    m.open().unwrap();
    assert!(m.wait_for_menu(3.0, 0.25).is_empty());
    assert_eq!((m.io.keys.len(), m.io.time), (keys, time));
    m.io.time += 601.0;
    assert!(!m.unavailable());
}
