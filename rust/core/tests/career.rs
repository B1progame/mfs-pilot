//! Compares the Rust career logic with Python results (tests/data/gen_career_traces.py).
use mfs_core::career::ui::*;
use mfs_core::ui::ocr::{Ocr, OcrItem};
use mfs_core::ui::Image;
use serde_json::{json, Value};

fn data() -> Value {
    serde_json::from_str(include_str!("data/career_traces.json")).unwrap()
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
fn text_parsing_matches_python() {
    for c in data()["texts"].as_array().unwrap() {
        let t = c["t"].as_str().unwrap();
        let got = json!({
            "t": t, "money": parse_money(t), "all": parse_all_money(t), "min": parse_minutes(t),
            "nm": parse_distance_nm(t), "num": parse_number(t, true), "dec": parse_number(t, false),
            "reward": parse_reward_text(t), "grade": parse_grade_text(t),
        });
        let norm = |v: &Value| v.as_object().unwrap().iter().map(|(k, v)| (k.clone(), v.as_f64().map(|f| json!(f)).unwrap_or(v.clone()))).collect::<std::collections::BTreeMap<_, _>>();
        assert_eq!(norm(&got), norm(c));
    }
}

#[test]
fn screens_and_cards_match_python() {
    for s in data()["screens"].as_array().unwrap() {
        let it = items(&s["items"]);
        assert_eq!(recognise_items(&it, false).name(), s["screen"], "{s}");
        assert_eq!(recognise_items(&it, true).name(), s["hint"], "{s}");
        assert_eq!(parse_reward(&it), s["reward"].as_i64(), "{s}");
        assert_eq!(parse_grade(&it).as_deref(), s["grade"].as_str(), "{s}");
        let cards = rank_contracts(cards_from_ocr(&it));
        let want = s["cards"].as_array().unwrap();
        assert_eq!(cards.len(), want.len());
        for (c, w) in cards.iter().zip(want) {
            assert_eq!(c.text, w[0].as_str().unwrap(), "{s}");
            assert_eq!(c.pay, w[1].as_i64());
            assert_eq!(c.minutes, w[2].as_f64());
            assert_eq!(c.distance_nm, w[3].as_f64());
            assert_eq!(Some(c.center.0), w[4][0].as_f64());
            assert_eq!(Some(c.center.1), w[4][1].as_f64());
            assert_eq!(c.pay_per_hour, w[5].as_f64());
            assert_eq!(c.estimated_time, w[6].as_bool().unwrap());
        }
    }
}

#[test]
fn watchdog_matches_python() {
    let mut dog = Watchdog::new(10.0, 3);
    for w in data()["watch"].as_array().unwrap() {
        let id = if w[0] == "loading" { ScreenId::Loading } else { ScreenId::Results };
        let got = format!("{:?}", dog.update(id, w[1].as_f64().unwrap())).to_lowercase();
        assert_eq!(got, w[2].as_str().unwrap(), "{w}");
    }
}

struct Fake {
    time: f64,
    clicks: Vec<(f64, f64)>,
}

impl CareerIo for Fake {
    fn grab(&mut self) -> Option<Image> {
        Some(Image::new(10, 10))
    }
    fn click(&mut self, x: f64, y: f64) {
        self.clicks.push((x, y));
    }
    fn press_key(&mut self, _: &str) {}
    fn sleep(&mut self, s: f64) {
        self.time += s;
    }
    fn now(&mut self) -> f64 {
        self.time
    }
}

struct Menu;
impl Ocr for Menu {
    fn read(&mut self, _: &Image) -> Vec<OcrItem> {
        ["Karriere", "Freier Flug", "Weltkarte"]
            .iter()
            .enumerate()
            .map(|(i, t)| OcrItem::new(t, [0.0, i as f64 * 40.0, 100.0, i as f64 * 40.0 + 20.0], 1.0))
            .collect()
    }
}

#[test]
fn driver_clicks_career_from_the_main_menu() {
    let mut ui = CareerUi::new(Fake { time: 0.0, clicks: Vec::new() }, Menu, None);
    assert_eq!(ui.step_toward_contract_board(), "career");
    assert_eq!(ui.io.clicks, [(50.0, 10.0)]);
    assert_eq!(ui.wait_for_screen(&[ScreenId::Results], 3.0, 1.0, false), None);
}
