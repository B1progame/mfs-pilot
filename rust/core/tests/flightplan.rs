//! Compares the Rust planner logic with Python results (tests/data/gen_flightplan_traces.py).
use mfs_core::career::flightplan_ui::*;
use mfs_core::ui::ocr::{Ocr, OcrItem};
use mfs_core::ui::Image;
use serde_json::{json, Value};

fn data() -> Value {
    serde_json::from_str(include_str!("data/flightplan_traces.json")).unwrap()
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
fn planner_read_out_matches_python() {
    for s in data()["screens"].as_array().unwrap() {
        let it = items(&s["items"]);
        assert_eq!(recognise_fp(&it).name(), s["screen"], "{s}");
        assert_eq!(parse_fuel_pct(&it), s["fuel"].as_f64(), "{s}");
        let p = parse_plan(&it);
        let w = &s["plan"];
        let got = json!([p.origin, p.destination, p.dep_runway, p.arr_runway, p.cruise_alt_ft, p.rules, p.waypoints, p.loaded]);
        let want = json!([w["origin"], w["destination"], w["dep_runway"], w["arr_runway"], w["cruise_alt_ft"], w["rules"], w["waypoints"], w["loaded"]]);
        assert_eq!(got, want, "{s}");
        assert_eq!(p.distance_nm, w["distance_nm"].as_f64(), "{s}");
        assert_eq!(p.fuel_pct, w["fuel_pct"].as_f64(), "{s}");
    }
}

struct Buttons(Vec<String>);
impl FpControls for Buttons {
    fn click(&mut self, button: &str) -> bool {
        self.0.iter().any(|b| b == button)
    }
}

#[test]
fn state_machine_matches_python() {
    for m in data()["machines"].as_array().unwrap() {
        let mut buttons = Buttons(serde_json::from_value(m["visible"].clone()).unwrap());
        let mut sm = FlightplanStateMachine::new(m["rules"].as_str().unwrap(), None);
        sm.stuck_limit = 2;
        for s in m["steps"].as_array().unwrap() {
            let got = sm.step(&items(&s["items"]), &mut buttons);
            assert_eq!(
                (got.screen.name(), got.action.as_str(), got.reason.as_str()),
                (s["screen"].as_str().unwrap(), s["action"].as_str().unwrap(), s["reason"].as_str().unwrap()),
                "{s}"
            );
        }
    }
}

#[test]
fn fms_strategy_matches_python() {
    for t in data()["fms"].as_array().unwrap() {
        assert_eq!(pick_fms_strategy(t[0].as_str().unwrap()).name, t[1], "{t}");
    }
}

/// A planner whose departure and destination change when a search result is clicked.
#[derive(Default)]
struct Planner {
    time: f64,
    typed: String,
    field: f64,
    values: [String; 2],
    text: String,
}

impl PlannerIo for Planner {
    fn grab(&mut self) -> Option<Image> {
        Some(Image::new(4, 4))
    }
    fn click(&mut self, _x: f64, y: f64) {
        if y > 200.0 {
            self.values[(self.field > 40.0) as usize] = std::mem::take(&mut self.typed);
        } else {
            self.field = y;
        }
    }
    fn press_key(&mut self, _: &str, _: bool) {}
    fn type_text(&mut self, text: &str) {
        self.typed = text.to_string();
        self.text = text.to_string();
    }
    fn sleep(&mut self, s: f64) {
        self.time += s;
    }
    fn now(&mut self) -> f64 {
        self.time
    }
}

/// Reads the planner state that the test copies in before each look.
struct Screen(std::rc::Rc<std::cell::RefCell<Planner>>);
struct Shared(std::rc::Rc<std::cell::RefCell<Planner>>);

impl PlannerIo for Shared {
    fn grab(&mut self) -> Option<Image> {
        self.0.borrow_mut().grab()
    }
    fn click(&mut self, x: f64, y: f64) {
        self.0.borrow_mut().click(x, y)
    }
    fn press_key(&mut self, k: &str, c: bool) {
        self.0.borrow_mut().press_key(k, c)
    }
    fn type_text(&mut self, t: &str) {
        self.0.borrow_mut().type_text(t)
    }
    fn sleep(&mut self, s: f64) {
        self.0.borrow_mut().sleep(s)
    }
    fn now(&mut self) -> f64 {
        self.0.borrow_mut().now()
    }
}

impl Ocr for Screen {
    fn read(&mut self, _: &Image) -> Vec<OcrItem> {
        let p = self.0.borrow();
        let row = |t: String, y: f64| OcrItem::new(&t, [0.0, y, 100.0, y + 20.0], 1.0);
        let mut v = vec![row(format!("Departure {}", p.values[0]), 0.0), row(format!("Destination {}", p.values[1]), 50.0)];
        if !p.typed.is_empty() {
            v.push(row(p.typed.clone(), 300.0));
        }
        v
    }
}

#[test]
fn route_setter_sets_both_airports() {
    let planner = std::rc::Rc::new(std::cell::RefCell::new(Planner::default()));
    let mut setter = RouteSetter::new(Shared(planner.clone()), Screen(planner));
    let goal = RouteGoal { origin: "eddf".into(), destination: "EDDM".into(), ..Default::default() };
    let res = setter.ensure_route(&goal);
    assert!(res.ok, "{}", res.reason);
    assert_eq!(res.plan.unwrap().destination, "EDDM");
}
