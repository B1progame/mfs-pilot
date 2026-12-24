//! The career loop (Python: `CareerLoop` in career/loop.py): board -> contract -> planner -> flight ->
//! results -> server-sync check. The UI half has never been checked against the game. The dashboard
//! bus and its commands are not ported (they belong to the web UI).

use std::io::Write;
use std::path::PathBuf;

use serde_json::{json, Map, Value};

use super::flightplan_ui::{fp_button_labels, FlightplanStateMachine, FpControls, PlanInfo};
use super::ui::{parse_all_money, CareerIo, CareerUi, ContractCard, ScreenId, Verdict};
use crate::logbook::{grade_touchdown, recent_notes, write_flight_note};
use crate::pilot::FlightSummary;
use crate::ui::ocr::{find_text, group_rows, Ocr, OcrItem};

const BALANCE_KEYWORDS: [&str; 8] =
    ["balance", "funds", "credits", "cash", "guthaben", "kontostand", "kredit", "vermogen"];

/// Best-effort account balance: money on a line with a balance word, else the largest amount.
pub fn parse_balance(items: &[OcrItem]) -> Option<i64> {
    let (mut keyed, mut any) = (Vec::new(), Vec::new());
    for (_, row) in group_rows(items, 0.6) {
        let values = parse_all_money(&row);
        any.extend_from_slice(&values);
        let low = row.to_lowercase();
        if BALANCE_KEYWORDS.iter().any(|k| low.contains(k)) {
            keyed.extend(values);
        }
    }
    if keyed.is_empty() { any } else { keyed }.into_iter().max()
}

/// The game screen as the loop needs it; `CareerUi` implements it.
pub trait LoopUi {
    fn step_toward_contract_board(&mut self) -> &'static str;
    fn accept_best_contract(&mut self) -> Option<ContractCard>;
    fn look(&mut self) -> Vec<OcrItem>;
    fn click(&mut self, x: f64, y: f64);
    fn press_key(&mut self, key: &str);
    fn click_button(&mut self, name: &str) -> bool;
    fn current_screen(&mut self, in_flight_hint: bool) -> ScreenId;
    fn service_watchdog(&mut self, screen: ScreenId) -> Verdict;
    fn wait_for_results(&mut self, timeout: f64) -> bool;
    fn read_reward(&mut self) -> Option<i64>;
    fn read_grade(&mut self) -> Option<String>;
    fn read_balance(&mut self) -> Option<i64> {
        parse_balance(&self.look())
    }
    /// The kill switch was hit.
    fn killed(&mut self) -> bool;
    fn sleep(&mut self, seconds: f64);
    fn now(&mut self) -> f64;
}

impl<I: CareerIo, O: Ocr> LoopUi for CareerUi<I, O> {
    fn step_toward_contract_board(&mut self) -> &'static str {
        CareerUi::step_toward_contract_board(self)
    }
    fn accept_best_contract(&mut self) -> Option<ContractCard> {
        CareerUi::accept_best_contract(self)
    }
    fn look(&mut self) -> Vec<OcrItem> {
        CareerUi::look(self)
    }
    fn click(&mut self, x: f64, y: f64) {
        self.io.click(x, y)
    }
    fn press_key(&mut self, key: &str) {
        self.io.press_key(key)
    }
    fn click_button(&mut self, name: &str) -> bool {
        CareerUi::click_button(self, name)
    }
    fn current_screen(&mut self, in_flight_hint: bool) -> ScreenId {
        CareerUi::current_screen(self, in_flight_hint)
    }
    fn service_watchdog(&mut self, screen: ScreenId) -> Verdict {
        CareerUi::service_watchdog(self, screen)
    }
    fn wait_for_results(&mut self, timeout: f64) -> bool {
        self.wait_for_screen(&[ScreenId::Results], timeout, 1.0, false).is_some()
    }
    fn read_reward(&mut self) -> Option<i64> {
        CareerUi::read_reward(self)
    }
    fn read_grade(&mut self) -> Option<String> {
        CareerUi::read_grade(self)
    }
    fn killed(&mut self) -> bool {
        self.io.killed()
    }
    fn sleep(&mut self, seconds: f64) {
        self.io.sleep(seconds)
    }
    fn now(&mut self) -> f64 {
        self.io.now()
    }
}

/// The simulator side: whoever owns the sim, the `PlanBuilder` and the pilot.
pub trait Flyer {
    /// The sim reports a position and is not paused.
    fn in_flight_hint(&mut self) -> bool;
    /// Build the plan and fly it.
    fn fly(&mut self, info: &PlanInfo) -> Result<FlightSummary, String>;
    /// Last resort when screen recovery failed.
    fn restart(&mut self) {}
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServerSync {
    /// Stop when the balance did not rise.
    Strict,
    Warn,
    Off,
}

#[derive(Clone, Debug)]
pub struct CareerConfig {
    pub stop_file: Option<PathBuf>,
    pub max_flights: Option<usize>,
    pub max_hours: Option<f64>,
    /// JSON lines, one per flight.
    pub journal: Option<PathBuf>,
    pub notes_dir: Option<PathBuf>,
    pub max_errors: u32,
    pub server_sync: ServerSync,
    pub sync_timeout: f64,
    pub inflight_timeout: f64,
    pub planner_steps: u32,
    pub board_steps: u32,
    pub results_timeout: f64,
    pub poll: f64,
}

impl Default for CareerConfig {
    fn default() -> Self {
        CareerConfig {
            stop_file: Some(PathBuf::from("STOP")),
            max_flights: None,
            max_hours: None,
            journal: None,
            notes_dir: None,
            max_errors: 4,
            server_sync: ServerSync::Strict,
            sync_timeout: 90.0,
            inflight_timeout: 300.0,
            planner_steps: 80,
            board_steps: 40,
            results_timeout: 120.0,
            poll: 1.0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct FlightResult {
    pub ok: bool,
    pub reason: String,
    pub reward: Option<i64>,
    pub minutes: f64,
    pub contract: String,
    pub synced: Option<bool>,
}

#[derive(Clone, Debug, Default)]
pub struct CareerStats {
    pub flights: usize,
    pub ok: usize,
    pub failed: usize,
    pub credits: i64,
    pub wall_s: f64,
    pub stop_reason: String,
    pub results: Vec<FlightResult>,
}

impl CareerStats {
    pub fn credits_per_hour(&self) -> f64 {
        if self.wall_s > 1.0 { self.credits as f64 / (self.wall_s / 3600.0) } else { 0.0 }
    }
}

enum Halt {
    Killed,
    Failed(String),
}

fn fail<T>(message: &str) -> Result<T, Halt> {
    Err(Halt::Failed(message.to_string()))
}

struct PlannerClicks<'a, U: LoopUi> {
    ui: &'a mut U,
    items: &'a [OcrItem],
}

impl<U: LoopUi> FpControls for PlannerClicks<'_, U> {
    fn click(&mut self, name: &str) -> bool {
        let own = [name];
        let labels: &[&str] = fp_button_labels(name).unwrap_or(&own);
        let Some(hit) = labels.iter().find_map(|l| find_text(self.items, l, 0.85)) else { return false };
        self.ui.click(hit.cx(), hit.cy());
        true
    }
}

pub struct CareerLoop<U: LoopUi, F: Flyer> {
    pub ui: U,
    pub flyer: F,
    pub config: CareerConfig,
    pub stats: CareerStats,
    pub stop_requested: bool,
    pub ingame_grade: String,
    pub last_grade: String,
    pub notes: Vec<String>,
    start: f64,
}

impl<U: LoopUi, F: Flyer> CareerLoop<U, F> {
    pub fn new(ui: U, flyer: F, config: CareerConfig) -> Self {
        CareerLoop {
            ui,
            flyer,
            config,
            stats: CareerStats::default(),
            stop_requested: false,
            ingame_grade: String::new(),
            last_grade: String::new(),
            notes: Vec::new(),
            start: 0.0,
        }
    }

    pub fn should_stop(&mut self) -> Option<String> {
        if self.stop_requested {
            return Some("stop requested".into());
        }
        if let Some(f) = self.config.stop_file.as_ref().filter(|f| f.exists()) {
            return Some(format!("stop file {} present", f.display()));
        }
        if self.config.max_flights.is_some_and(|m| self.stats.flights >= m) {
            return Some("max flights reached".into());
        }
        let now = self.ui.now();
        if self.config.max_hours.is_some_and(|h| (now - self.start) / 3600.0 >= h) {
            return Some("max hours reached".into());
        }
        None
    }

    fn check_kill(&mut self) -> Result<(), Halt> {
        if self.ui.killed() { Err(Halt::Killed) } else { Ok(()) }
    }

    pub fn run(&mut self) -> &CareerStats {
        self.start = self.ui.now();
        let mut errors = 0;
        let reason = loop {
            if let Some(reason) = self.should_stop() {
                break reason;
            }
            if self.check_kill().is_err() {
                break "kill switch".into();
            }
            match self.run_one() {
                Ok(res) => {
                    errors = 0;
                    let unsynced = res.synced == Some(false) && self.config.server_sync == ServerSync::Strict;
                    self.record(res);
                    if unsynced {
                        break "server sync not confirmed (reward not visible in the hub)".into();
                    }
                }
                Err(Halt::Killed) => break "kill switch".into(),
                Err(Halt::Failed(message)) => {
                    eprintln!("flight failed: {message}");
                    errors += 1;
                    self.record(FlightResult { reason: message.clone(), ..Default::default() });
                    if errors >= self.config.max_errors {
                        break format!("{errors} consecutive errors: {message}");
                    }
                    if self.recover().is_err() {
                        break "kill switch".into();
                    }
                }
            }
        };
        self.stats.stop_reason = reason;
        self.stats.wall_s = self.ui.now() - self.start;
        &self.stats
    }

    fn record(&mut self, res: FlightResult) {
        self.stats.flights += 1;
        if res.ok {
            self.stats.ok += 1;
            self.stats.credits += res.reward.unwrap_or(0);
        } else {
            self.stats.failed += 1;
        }
        self.stats.wall_s = self.ui.now() - self.start;
        let wall = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
        let line = json!({
            "wall": wall, "flight": self.stats.flights, "ok": res.ok, "reason": res.reason, "reward": res.reward,
            "minutes": (res.minutes * 10.0).round_ties_even() / 10.0,
            "contract": res.contract.chars().take(200).collect::<String>(), "synced": res.synced,
            "credits_total": self.stats.credits,
            "credits_per_hour": self.stats.credits_per_hour().round_ties_even() as i64,
        });
        self.stats.results.push(res);
        let Some(path) = &self.config.journal else { return };
        let written = path.parent().map_or(Ok(()), std::fs::create_dir_all).and_then(|_| {
            let mut f = std::fs::OpenOptions::new().create(true).append(true).open(path)?;
            writeln!(f, "{line}")
        });
        if let Err(e) = written {
            eprintln!("career journal not written: {e}");
        }
    }

    fn run_one(&mut self) -> Result<FlightResult, Halt> {
        let started = self.ui.now();
        let before = self.ui.read_balance();
        self.goto_board()?;
        let Some(card) = self.ui.accept_best_contract() else { return fail("no contract found on the board") };
        let info = self.run_planner()?;
        self.wait_in_flight()?;
        let summary = self.flyer.fly(&info).map_err(Halt::Failed)?;
        let td = &summary.touchdown;
        if let Some(sink) = td.get("sink_fpm").and_then(Value::as_f64) {
            let bounced = td.get("bounced").and_then(Value::as_bool).unwrap_or(false);
            self.last_grade = grade_touchdown(sink, td.get("cross_m").and_then(Value::as_f64), bounced).to_string();
        }
        if !summary.ok {
            return Err(Halt::Failed(format!("pilot did not finish cleanly: {}", summary.reason)));
        }
        let mut res = FlightResult {
            ok: true,
            reason: summary.reason.clone(),
            minutes: (self.ui.now() - started) / 60.0,
            contract: card.text,
            ..Default::default()
        };
        self.ingame_grade.clear();
        res.reward = self.collect_results()?;
        res.synced = self.confirm_sync(before, res.reward)?;
        self.finish_note(&summary, res.reward);
        Ok(res)
    }

    /// Rewrite the flight note with career data.
    fn finish_note(&mut self, summary: &FlightSummary, reward: Option<i64>) {
        let Some(path) = &summary.log_path else { return };
        let hours = f64::max(self.ui.now() - self.start, 1.0) / 3600.0;
        let hourly = ((self.stats.credits + reward.unwrap_or(0)) as f64 / hours).round_ties_even() as i64;
        let mut extra = Map::new();
        extra.insert("career".into(), true.into());
        let grade = Some(self.ingame_grade.as_str()).filter(|g| !g.is_empty());
        extra.insert("ingame_grade".into(), grade.into());
        extra.insert("credits".into(), reward.map_or("unknown".into(), Value::from));
        extra.insert("hourly_rate".into(), hourly.into());
        if let Some(p) = write_flight_note(path, self.config.notes_dir.as_deref(), &extra, None) {
            if let Some(dir) = p.parent() {
                self.notes = recent_notes(dir, 5);
            }
        }
    }

    fn goto_board(&mut self) -> Result<(), Halt> {
        let mut stuck = 0;
        for _ in 0..self.config.board_steps {
            self.check_kill()?;
            match self.ui.step_toward_contract_board() {
                "at_board" => return Ok(()),
                "stuck" => {
                    stuck += 1;
                    if stuck % 3 == 0 {
                        self.ui.press_key("esc");
                    }
                }
                _ => {}
            }
            self.ui.sleep(self.config.poll);
        }
        fail("could not reach the contract board")
    }

    fn run_planner(&mut self) -> Result<PlanInfo, Halt> {
        let mut planner = FlightplanStateMachine::new("", None);
        for _ in 0..self.config.planner_steps {
            self.check_kill()?;
            let items = self.ui.look();
            let step = planner.step(&items, &mut PlannerClicks { ui: &mut self.ui, items: &items });
            match step.action.as_str() {
                "done" => return Ok(planner.plan),
                "need_plan" => return fail("planner incomplete (departure/destination not set by the contract)"),
                // Python only looks for "stuck", so a "failed" step runs out the step limit too.
                _ => self.ui.sleep(self.config.poll),
            }
        }
        fail("planner did not finish")
    }

    fn wait_in_flight(&mut self) -> Result<(), Halt> {
        let end = self.ui.now() + self.config.inflight_timeout;
        while self.ui.now() < end {
            self.check_kill()?;
            let hint = self.flyer.in_flight_hint();
            let screen = self.ui.current_screen(hint);
            if screen == ScreenId::InFlight || (hint && screen == ScreenId::Unknown) {
                return Ok(());
            }
            self.ui.service_watchdog(screen);
            self.ui.sleep(self.config.poll);
        }
        fail("flight did not start (timeout)")
    }

    fn collect_results(&mut self) -> Result<Option<i64>, Halt> {
        let seen = self.ui.wait_for_results(self.config.results_timeout);
        let reward = if seen { self.ui.read_reward() } else { None };
        if seen {
            self.ingame_grade = self.ui.read_grade().unwrap_or_default();
        }
        for _ in 0..self.config.board_steps {
            self.check_kill()?;
            if ["at_board", "freelance", "career"].contains(&self.ui.step_toward_contract_board()) {
                break;
            }
            self.ui.sleep(self.config.poll);
        }
        Ok(reward)
    }

    fn confirm_sync(&mut self, before: Option<i64>, reward: Option<i64>) -> Result<Option<bool>, Halt> {
        let (Some(before), Some(reward)) = (before, reward.filter(|&r| r != 0)) else { return Ok(None) };
        if self.config.server_sync == ServerSync::Off {
            return Ok(None);
        }
        let end = self.ui.now() + self.config.sync_timeout;
        loop {
            self.check_kill()?;
            let now = self.ui.read_balance();
            if now.is_some_and(|n| n as f64 >= before as f64 + 0.9 * reward as f64) {
                return Ok(Some(true));
            }
            if self.ui.now() >= end {
                eprintln!("reward {reward} not visible in hub (balance {before} -> {now:?})");
                return Ok(Some(false));
            }
            self.ui.sleep(f64::max(self.config.poll, 3.0));
        }
    }

    /// Escape and known buttons; after repeated failures `Flyer::restart`.
    fn recover(&mut self) -> Result<(), Halt> {
        for _ in 0..3 {
            self.check_kill()?;
            self.ui.press_key("esc");
            self.ui.sleep(1.0);
            for button in ["return_to_career", "continue", "confirm", "back"] {
                if self.ui.click_button(button) {
                    break;
                }
            }
            self.ui.sleep(self.config.poll);
            let screen = self.ui.current_screen(false);
            if matches!(screen, ScreenId::CareerHub | ScreenId::ContractBoard | ScreenId::MainMenu) {
                return Ok(());
            }
        }
        eprintln!("recovery failed: restarting");
        self.flyer.restart();
        Ok(())
    }
}
