//! The career loop with a scripted game screen, and the plan builder.
use std::path::PathBuf;

use mfs_core::career::flightplan_ui::PlanInfo;
use mfs_core::career::plan::{best_runway_for_wind, PlanBuilder};
use mfs_core::career::run::{parse_balance, CareerConfig, CareerLoop, Flyer, LoopUi, ServerSync};
use mfs_core::career::ui::{ContractCard, ScreenId, Verdict};
use mfs_core::nav::taxi_graph::TaxiGraph;
use mfs_core::pilot::FlightSummary;
use mfs_core::types::State;
use mfs_core::ui::ocr::OcrItem;

#[derive(Default)]
struct Game {
    time: f64,
    balance: i64,
    pays: bool,
    loading: bool,
}

fn row(text: &str) -> OcrItem {
    OcrItem::new(text, [0.0, 0.0, 100.0, 20.0], 1.0)
}

impl LoopUi for Game {
    fn step_toward_contract_board(&mut self) -> &'static str {
        "at_board"
    }
    fn accept_best_contract(&mut self) -> Option<ContractCard> {
        self.loading = false;
        Some(ContractCard { text: "Cargo 5,000 cr".into(), ..Default::default() })
    }
    fn look(&mut self) -> Vec<OcrItem> {
        // the planner shows "Fly" until it was clicked, then the loading screen
        vec![row(if self.loading { "Loading" } else { "Ready to Fly" })]
    }
    fn click(&mut self, _: f64, _: f64) {
        self.loading = true;
    }
    fn press_key(&mut self, _: &str) {}
    fn click_button(&mut self, _: &str) -> bool {
        false
    }
    fn current_screen(&mut self, _: bool) -> ScreenId {
        ScreenId::InFlight
    }
    fn service_watchdog(&mut self, _: ScreenId) -> Verdict {
        Verdict::Ok
    }
    fn wait_for_results(&mut self, _: f64) -> bool {
        true
    }
    fn read_reward(&mut self) -> Option<i64> {
        if self.pays {
            self.balance += 5000;
        }
        Some(5000)
    }
    fn read_grade(&mut self) -> Option<String> {
        Some("A".into())
    }
    fn read_balance(&mut self) -> Option<i64> {
        Some(self.balance)
    }
    fn killed(&mut self) -> bool {
        false
    }
    fn sleep(&mut self, s: f64) {
        self.time += s;
    }
    fn now(&mut self) -> f64 {
        self.time
    }
}

struct Pilot(bool);
impl Flyer for Pilot {
    fn in_flight_hint(&mut self) -> bool {
        true
    }
    fn fly(&mut self, _: &PlanInfo) -> Result<FlightSummary, String> {
        if !self.0 {
            return Err("boom".into());
        }
        let v = serde_json::json!({"sink_fpm": -120.0});
        Ok(FlightSummary {
            ok: true,
            reason: "done".into(),
            phase: mfs_core::types::Phase::Preflight,
            sim_s: 600.0,
            touchdown: v.as_object().unwrap().clone(),
            go_arounds: 0,
            log_path: None,
            alerts: Vec::new(),
            crashed: false,
        })
    }
}

fn config() -> CareerConfig {
    CareerConfig { stop_file: None, max_flights: Some(2), ..Default::default() }
}

#[test]
fn flies_until_the_flight_limit() {
    let journal = std::env::temp_dir().join(format!("mfs-career-{}.jsonl", std::process::id()));
    let mut run = CareerLoop::new(
        Game { pays: true, ..Default::default() },
        Pilot(true),
        CareerConfig { journal: Some(journal.clone()), ..config() },
    );
    let stats = run.run();
    assert_eq!((stats.ok, stats.credits, stats.stop_reason.as_str()), (2, 10000, "max flights reached"));
    assert_eq!(stats.results[0].synced, Some(true));
    assert_eq!((run.ingame_grade.as_str(), run.last_grade.as_str()), ("A", "A"));
    assert_eq!(std::fs::read_to_string(&journal).unwrap().lines().count(), 2);
    let _ = std::fs::remove_file(journal);
}

#[test]
fn stops_on_missing_reward_and_on_errors() {
    let mut run = CareerLoop::new(Game::default(), Pilot(true), config());
    assert!(run.run().stop_reason.starts_with("server sync"));
    let off = CareerConfig { server_sync: ServerSync::Off, ..config() };
    assert_eq!(CareerLoop::new(Game::default(), Pilot(true), off).run().ok, 2);
    let many = CareerConfig { max_flights: None, stop_file: None::<PathBuf>, ..config() };
    let mut run = CareerLoop::new(Game::default(), Pilot(false), many);
    assert_eq!(run.run().stop_reason, "4 consecutive errors: boom");
}

#[test]
fn balance_prefers_the_labelled_line() {
    let items = [row("Balance 1,200 cr"), OcrItem::new("9,999 cr", [0.0, 100.0, 90.0, 120.0], 1.0)];
    assert_eq!(parse_balance(&items), Some(1200));
}

#[test]
fn plan_uses_graph_runways_and_gps() {
    let graph = TaxiGraph::from_json(&serde_json::json!({
        "icao": "AAAA", "reference": {"lat": 50.0, "lon": 8.0}, "nodes": [], "edges": [], "runway_holds": {},
        "runways": [
            {"ident": "09", "lat": 50.0, "lon": 8.0, "heading": 90.0, "length_m": 2000.0},
            {"ident": "27", "lat": 50.0, "lon": 8.03, "heading": 270.0, "length_m": 2000.0}
        ]
    })
    .to_string())
    .unwrap();
    assert_eq!(best_runway_for_wind(&graph, Some(260.0)).as_deref(), Some("27"));
    assert_eq!(best_runway_for_wind(&graph, None).as_deref(), Some("09"));
    let mut builder = PlanBuilder::default();
    builder.graphs.insert("AAAA".into(), Some(graph));
    let info = PlanInfo { origin: "AAAA".into(), destination: "BBBB".into(), ..Default::default() };
    let st = State { lat: 50.0, lon: 8.0, ..Default::default() };
    assert!(builder.build(&info, &st, &mut |_, _| None).is_err());
    let plan = builder
        .build(&info, &st, &mut |name, _| match name {
            "GPS FLIGHT PLAN WP DEST LAT" => Some(51.0),
            "GPS FLIGHT PLAN WP DEST LON" => Some(9.0),
            _ => None,
        })
        .unwrap();
    assert_eq!((plan.dep_runway.ident.as_str(), plan.arr_runway.ident.as_str()), ("09", "00"));
    assert_eq!((plan.arr_runway.threshold_lat, plan.cruise_alt_ft), (51.0, 5500.0));
}
