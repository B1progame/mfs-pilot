//! World map, flight planner and pre-flight screens by OCR and clicks (Python: career/flightplan_ui.py).
//! Every anchor and label is an unvalidated guess; the tables are generated from the Python ones.

use std::sync::LazyLock;

use regex::Regex;

use super::ui::{parse_distance_nm, parse_number};
use crate::ui::ocr::{find_text, group_rows, partial_similarity, Ocr, OcrItem};
use crate::ui::Image;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FpScreen {
    Unknown,
    WorldMap,
    FlightPlanner,
    AircraftSelect,
    Livery,
    FuelPayload,
    Loading,
    ReadyToFly,
}

impl FpScreen {
    pub fn name(self) -> &'static str {
        match self {
            FpScreen::Unknown => "unknown",
            FpScreen::WorldMap => "world_map",
            FpScreen::FlightPlanner => "flight_planner",
            FpScreen::AircraftSelect => "aircraft_select",
            FpScreen::Livery => "livery",
            FpScreen::FuelPayload => "fuel_payload",
            FpScreen::Loading => "loading",
            FpScreen::ReadyToFly => "ready_to_fly",
        }
    }
}

pub const FP_ANCHORS: [(FpScreen, &[&str]); 7] = [
    // in priority order
    (FpScreen::Loading, &["loading", "please wait", "preparing", "lade", "bitte warten", "wird geladen"]),
    (FpScreen::ReadyToFly, &["ready to fly", "flugbereit", "fly now", "jetzt fliegen"]),
    (FpScreen::FuelPayload, &["fuel and payload", "fuel & payload", "payload", "fuel", "treibstoff", "zuladung", "kraftstoff", "refuel", "tanken"]),
    (FpScreen::Livery, &["livery", "lackierung", "select livery"]),
    (FpScreen::AircraftSelect, &["select aircraft", "aircraft selection", "flugzeug auswahlen", "flugzeugauswahl", "choose aircraft"]),
    (FpScreen::FlightPlanner, &["departure", "destination", "flight plan", "cruise altitude", "ifr", "vfr", "waypoints", "abflug", "ziel", "flugplan", "reiseflughohe", "wegpunkte", "runway"]),
    (FpScreen::WorldMap, &["world map", "weltkarte", "search airport", "flughafen suchen", "free flight", "freier flug"]),
];
const FP_MIN_HITS: usize = 1;

pub fn fp_button_labels(name: &str) -> Option<&'static [&'static str]> {
    Some(match name {
        "fly" => &["Fly", "Fly Now", "Ready to Fly", "Start Flight", "Fliegen", "Jetzt fliegen", "Flugbereit"],
        "accept" => &["Accept", "Confirm", "Continue", "Next", "OK", "Annehmen", "Bestatigen", "Weiter"],
        "refuel" => &["Refuel", "Auto", "Full", "Fill Tanks", "Max Fuel", "Tanken", "Voll", "Automatisch"],
        "load_route" => &["Load Flight Plan", "Load Route", "Use Contract Route", "Flugplan laden", "Route laden"],
        "ifr" => &["IFR"],
        "vfr" => &["VFR"],
        "ok" => &["OK", "Confirm", "Bestatigen"],
        _ => return None,
    })
}

pub fn field_labels(key: &str) -> &'static [&'static str] {
    match key {
        "departure" => &["Departure", "Abflug", "From", "Von"],
        "destination" => &["Destination", "Arrival", "Ziel", "Ankunft", "To", "Nach"],
        "dep_runway" => &["Departure Runway", "Runway", "Abflugbahn", "Startbahn"],
        "arr_runway" => &["Arrival Runway", "Landebahn", "Runway"],
        "cruise" => &["Cruise Altitude", "Cruise Alt", "Reiseflughohe", "Flughohe"],
        "add_waypoint" => &["Add Waypoint", "Add Waypoints", "Wegpunkt hinzufugen", "Add"],
        _ => &[],
    }
}

const ROUTE_LOADED_ANCHORS: [&str; 7] = ["distance", "estimated time", "ete", "total distance", "entfernung", "gesamtstrecke", "flugzeit"];
const DEPARTURE_KEYS: &[&str] = &["departure", "abflug", "from", "von"];
const DESTINATION_KEYS: &[&str] = &["destination", "ziel", "to", "nach"];
const MIN_FUEL_PCT: f64 = 60.0;
const FIELD_CLICK_DX: f64 = 0.0;

pub struct FmsStrategy {
    pub name: &'static str,
    pub title_match: &'static [&'static str],
    /// ("key" | "click" | "wait", argument)
    pub steps: &'static [(&'static str, &'static str)],
}

pub const FMS_STRATEGIES: [FmsStrategy; 3] = [
    FmsStrategy {
        name: "garmin_g1000_g3000",
        title_match: &["g1000", "g3000", "g3x", "cessna 172", "da40", "da62", "tbm", "cirrus", "sr22", "xcub", "kodiak", "pc-6", "pilatus pc-12", "citation"],
        steps: &[("key", "shift+f"), ("click", "FPL"), ("click", "Load Flight Plan"), ("click", "EFB")],
    },
    FmsStrategy {
        name: "airliner_fmc",
        title_match: &["a320", "a321", "a330", "a350", "737", "747", "787", "777", "a310", "a220"],
        steps: &[("click", "INIT"), ("click", "Import"), ("click", "EFB"), ("click", "Execute")],
    },
    FmsStrategy {
        name: "hand_fly",
        title_match: &[],
        steps: &[],
    },
];

macro_rules! re {
    ($name:ident, $pattern:expr) => {
        static $name: LazyLock<Regex> = LazyLock::new(|| Regex::new($pattern).unwrap());
    };
}

re!(ICAO, r"\b([A-Z]{4})\b");
re!(RWY, r"(?i)\b(?:rwy|runway|piste|bahn)\s*(\d{1,2}[LRC]?)\b");
re!(ALT, r"(?i)\b(?:fl\s?(\d{2,3})|(\d{1,2}[.,]?\d{3})\s*(?:ft|feet|fuss)?)\b");
re!(WPT, r"^[A-Z]{3,5}$");
re!(WPT_SPLIT, r"[\s,>\-]+");
re!(CRUISE, r"(?i)cruise|reiseflug");
re!(ROUTE, r"(?i)waypoint|wegpunkt|route");
re!(DISTANCE, r"(?i)distance|entfernung|strecke");
re!(IFR, r"\bIFR\b");
re!(VFR, r"\bVFR\b");
re!(FUEL, r"(?i)fuel|treibstoff|kraftstoff|tank");
re!(PERCENT, r"(\d{1,3}(?:[.,]\d+)?)\s*%");

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlanInfo {
    pub origin: String,
    pub destination: String,
    pub dep_runway: String,
    pub arr_runway: String,
    pub cruise_alt_ft: Option<i64>,
    /// "IFR", "VFR" or "".
    pub rules: String,
    pub waypoints: Vec<String>,
    pub distance_nm: Option<f64>,
    pub fuel_pct: Option<f64>,
    pub loaded: bool,
}

impl PlanInfo {
    pub fn is_complete(&self) -> bool {
        !self.origin.is_empty() && !self.destination.is_empty()
    }
}

fn rows_of(items: &[OcrItem]) -> Vec<String> {
    group_rows(items, 0.6).into_iter().map(|(_, t)| t).collect()
}

/// The value of a label on the same row or the row beneath.
fn value_after(rows: &[String], keys: &[&str]) -> String {
    for (i, row) in rows.iter().enumerate() {
        let low = row.to_lowercase();
        if keys.iter().any(|k| partial_similarity(k, row) >= 0.95 && low.trim().starts_with(k)) {
            let rest = row.trim_start().split_once(char::is_whitespace).map_or("", |(_, r)| r.trim_start());
            return if rest.is_empty() { rows.get(i + 1).cloned().unwrap_or_default() } else { rest.to_string() };
        }
    }
    String::new()
}

/// Best-effort planner read-out.
pub fn parse_plan(items: &[OcrItem]) -> PlanInfo {
    let rows = rows_of(items);
    let full = rows.join("\n");
    let icao = |keys| ICAO.captures(&value_after(&rows, keys)).map_or(String::new(), |c| c[1].to_string());
    let mut plan = PlanInfo { origin: icao(DEPARTURE_KEYS), destination: icao(DESTINATION_KEYS), ..Default::default() };
    let runways: Vec<String> = RWY.captures_iter(&full).map(|c| c[1].to_uppercase()).collect();
    if let Some(first) = runways.first() {
        plan.dep_runway = first.clone();
        if runways.len() > 1 {
            plan.arr_runway = runways[runways.len() - 1].clone();
        }
    }
    for row in &rows {
        if CRUISE.is_match(row) {
            if let Some(m) = ALT.captures(row.rsplit(':').next().unwrap_or(row)) {
                plan.cruise_alt_ft = match m.get(1) {
                    Some(fl) => fl.as_str().parse::<i64>().ok().map(|v| v * 100),
                    None => m[2].replace(['.', ','], "").parse().ok(),
                };
            }
        }
        if let Some((_, tail)) = row.split_once(':').filter(|_| ROUTE.is_match(row)) {
            plan.waypoints = WPT_SPLIT.split(tail).filter(|w| WPT.is_match(w)).map(str::to_string).collect();
        }
        if DISTANCE.is_match(row) {
            plan.distance_nm = parse_distance_nm(row).or(plan.distance_nm);
        }
    }
    if IFR.is_match(&full) {
        plan.rules = "IFR".to_string();
    } else if VFR.is_match(&full) {
        plan.rules = "VFR".to_string();
    }
    plan.fuel_pct = parse_fuel_pct(items);
    plan.loaded = plan.is_complete() && ROUTE_LOADED_ANCHORS.iter().any(|a| find_text(items, a, 0.85).is_some());
    plan
}

pub fn parse_fuel_pct(items: &[OcrItem]) -> Option<f64> {
    rows_of(items)
        .iter()
        .chain(items.iter().map(|i| &i.text))
        .filter(|r| FUEL.is_match(r))
        .find_map(|r| PERCENT.captures(r))
        .and_then(|m| parse_number(&m[1], false))
}

pub fn recognise_fp(items: &[OcrItem]) -> FpScreen {
    let (mut best, mut best_score) = (FpScreen::Unknown, 0);
    for (id, anchors) in FP_ANCHORS {
        let s = anchors.iter().filter(|a| find_text(items, a, 0.85).is_some()).count();
        if s >= FP_MIN_HITS && s > best_score {
            (best, best_score) = (id, s);
        }
    }
    best
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteGoal {
    pub origin: String,
    pub destination: String,
    pub dep_runway: String,
    pub arr_runway: String,
    pub cruise_alt_ft: Option<i64>,
    pub rules: String,
    /// Intermediate waypoint idents to add.
    pub waypoints: Vec<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RouteResult {
    pub ok: bool,
    pub reason: String,
    pub plan: Option<PlanInfo>,
}

pub fn route_matches(plan: &PlanInfo, goal: &RouteGoal) -> bool {
    let differs = |have: &str, want: &str| !want.is_empty() && have != want.to_uppercase();
    plan.origin == goal.origin.to_uppercase()
        && plan.destination == goal.destination.to_uppercase()
        && !differs(&plan.dep_runway, &goal.dep_runway)
        && !differs(&plan.arr_runway, &goal.arr_runway)
        && goal.cruise_alt_ft.filter(|&a| a != 0).map_or(true, |a| plan.cruise_alt_ft == Some(a))
        && (plan.rules.is_empty() || !differs(&plan.rules, &goal.rules))
        && goal.waypoints.iter().all(|w| plan.waypoints.contains(&w.to_uppercase()))
}

#[derive(Clone, Debug)]
pub struct FpStep {
    pub screen: FpScreen,
    /// "click:<button>", "wait", "done", "failed", "need_plan" or "route_set".
    pub action: String,
    pub plan: PlanInfo,
    /// Filled when the action is "failed".
    pub reason: String,
}

/// What the state machine does to the game.
pub trait FpControls {
    /// Click the first visible label of a button.
    fn click(&mut self, button: &str) -> bool;
    /// Set the route on the planner; `None` when no route setter is configured.
    fn ensure_route(&mut self, _goal: &RouteGoal) -> Option<RouteResult> {
        None
    }
}

/// One `step` per screenshot: accept defaults, make sure fuel is enough, press Fly.
pub struct FlightplanStateMachine {
    pub min_fuel_pct: f64,
    pub want_rules: String,
    pub stuck_limit: u32,
    pub route_goal: Option<RouteGoal>,
    pub plan: PlanInfo,
    pub fly_clicked: bool,
    same: u32,
    last: Option<FpScreen>,
    refueled: bool,
}

impl FlightplanStateMachine {
    pub fn new(want_rules: &str, route_goal: Option<RouteGoal>) -> Self {
        FlightplanStateMachine {
            min_fuel_pct: MIN_FUEL_PCT,
            want_rules: want_rules.to_uppercase(),
            stuck_limit: 12,
            route_goal,
            plan: PlanInfo::default(),
            fly_clicked: false,
            same: 0,
            last: None,
            refueled: false,
        }
    }

    fn result(&self, screen: FpScreen, action: &str) -> FpStep {
        FpStep { screen, action: action.to_string(), plan: self.plan.clone(), reason: String::new() }
    }

    pub fn step(&mut self, items: &[OcrItem], io: &mut dyn FpControls) -> FpStep {
        let id = recognise_fp(items);
        self.same = if Some(id) == self.last { self.same + 1 } else { 0 };
        self.last = Some(id);
        if self.same > self.stuck_limit {
            return FpStep { reason: format!("stuck on {}", id.name()), ..self.result(id, "failed") };
        }
        match id {
            FpScreen::Loading => self.result(id, if self.fly_clicked { "done" } else { "wait" }),
            FpScreen::FlightPlanner => {
                let p = parse_plan(items);
                self.plan = p.clone();
                if let Some(goal) = self.route_goal.clone().filter(|g| !route_matches(&p, g)) {
                    if let Some(res) = io.ensure_route(&goal) {
                        self.plan = res.plan.unwrap_or(p);
                        if !res.ok {
                            return FpStep { reason: res.reason, ..self.result(id, "failed") };
                        }
                        return self.result(id, "route_set");
                    }
                }
                if !p.is_complete() {
                    return self.result(id, "need_plan"); // caller must set departure and destination
                }
                if !self.want_rules.is_empty() && !p.rules.is_empty() && p.rules != self.want_rules {
                    let button = self.want_rules.to_lowercase();
                    if io.click(&button) {
                        return self.result(id, &format!("click:{button}"));
                    }
                }
                self.advance(id, io)
            }
            FpScreen::FuelPayload => {
                let pct = parse_fuel_pct(items);
                self.plan.fuel_pct = pct;
                if pct.is_some_and(|p| p < self.min_fuel_pct) && !self.refueled && io.click("refuel") {
                    self.refueled = true;
                    return self.result(id, "click:refuel");
                }
                self.advance(id, io)
            }
            FpScreen::AircraftSelect | FpScreen::Livery | FpScreen::ReadyToFly => self.advance(id, io),
            FpScreen::WorldMap => self.result(id, "need_plan"),
            FpScreen::Unknown => self.result(id, "wait"),
        }
    }

    fn advance(&mut self, id: FpScreen, io: &mut dyn FpControls) -> FpStep {
        for button in ["fly", "accept"] {
            if io.click(button) {
                self.fly_clicked |= button == "fly";
                return self.result(id, &format!("click:{button}"));
            }
        }
        self.result(id, "wait")
    }
}

// ----- loading the route into the aircraft's own GPS / FMS -----

pub fn pick_fms_strategy(aircraft_title: &str) -> &'static FmsStrategy {
    let t = aircraft_title.to_lowercase();
    FMS_STRATEGIES
        .iter()
        .find(|s| s.title_match.iter().any(|k| t.contains(k)))
        .unwrap_or(&FMS_STRATEGIES[FMS_STRATEGIES.len() - 1])
}

/// Mouse, keyboard, screen and time for the planner; coordinates are client pixels.
pub trait PlannerIo {
    fn grab(&mut self) -> Option<Image>;
    fn click(&mut self, x: f64, y: f64);
    fn press_key(&mut self, key: &str, ctrl: bool);
    fn type_text(&mut self, text: &str);
    fn sleep(&mut self, seconds: f64);
    fn now(&mut self) -> f64;
}

/// "loaded" (all steps done, unverified) or "hand_fly".
pub fn load_route_into_fms(
    aircraft_title: &str,
    io: &mut dyn PlannerIo,
    click_label: &mut dyn FnMut(&str) -> bool,
) -> &'static str {
    let strategy = pick_fms_strategy(aircraft_title);
    if strategy.steps.is_empty() {
        return "hand_fly";
    }
    for &(kind, arg) in strategy.steps {
        match kind {
            "key" => io.press_key(arg, false),
            "click" if !click_label(arg) => return "hand_fly",
            "wait" => io.sleep(arg.parse().unwrap_or(0.0)),
            _ => {}
        }
        io.sleep(0.4);
    }
    "loaded"
}

/// Sets the route on the planner screen, then re-reads it to verify.
pub struct RouteSetter<I: PlannerIo, O: Ocr> {
    pub io: I,
    pub ocr: O,
    pub retries: u32,
    pub step_timeout: f64,
    pub settle: f64,
}

impl<I: PlannerIo, O: Ocr> RouteSetter<I, O> {
    pub fn new(io: I, ocr: O) -> Self {
        RouteSetter { io, ocr, retries: 3, step_timeout: 12.0, settle: 0.6 }
    }

    fn look(&mut self) -> Vec<OcrItem> {
        self.io.grab().map(|image| self.ocr.read(&image)).unwrap_or_default()
    }

    fn click_field(&mut self, key: &str) -> bool {
        let items = self.look();
        let Some(hit) = field_labels(key).iter().find_map(|l| find_text(&items, l, 0.88)) else { return false };
        self.io.click(hit.cx() + FIELD_CLICK_DX, hit.cy());
        self.io.sleep(0.3);
        true
    }

    /// Click the search result containing `text`; the lowest one wins, so the field is not re-clicked.
    fn pick_result(&mut self, text: &str, key: &str) -> bool {
        let needle = text.to_lowercase();
        let end = self.io.now() + self.step_timeout;
        while self.io.now() < end {
            let items = self.look();
            let hit = items
                .iter()
                .rev()
                .filter(|i| {
                    i.text.to_lowercase().contains(&needle)
                        && !field_labels(key).iter().any(|l| partial_similarity(l, &i.text) >= 0.95)
                })
                .max_by(|a, b| a.cy().total_cmp(&b.cy()));
            if let Some(hit) = hit {
                self.io.click(hit.cx(), hit.cy());
                self.io.sleep(self.settle);
                return true;
            }
            self.io.sleep(0.4);
        }
        false
    }

    fn set_field(&mut self, key: &str, value: &str) -> bool {
        if !self.click_field(key) {
            return false;
        }
        if key != "add_waypoint" {
            self.io.press_key("a", true);
        }
        self.io.type_text(value);
        if key == "cruise" {
            self.io.press_key("enter", false);
            self.io.sleep(self.settle);
            return true;
        }
        if !self.pick_result(value, key) {
            return false;
        }
        match key {
            // verify the field really changed
            "departure" => parse_plan(&self.look()).origin == value,
            "destination" => parse_plan(&self.look()).destination == value,
            _ => true,
        }
    }

    pub fn ensure_route(&mut self, goal: &RouteGoal) -> RouteResult {
        let plan = parse_plan(&self.look());
        if route_matches(&plan, goal) {
            return RouteResult { ok: true, reason: String::new(), plan: Some(plan) };
        }
        // (name for the error, field, value)
        let mut steps: Vec<(String, &str, String)> = Vec::new();
        for (key, have, want) in [
            ("departure", &plan.origin, &goal.origin),
            ("destination", &plan.destination, &goal.destination),
            ("dep_runway", &plan.dep_runway, &goal.dep_runway),
            ("arr_runway", &plan.arr_runway, &goal.arr_runway),
        ] {
            let want = want.to_uppercase();
            let optional = key.ends_with("runway");
            if *have != want && !(optional && want.is_empty()) {
                steps.push((key.to_string(), key, want));
            }
        }
        if let Some(alt) = goal.cruise_alt_ft.filter(|&a| a != 0 && plan.cruise_alt_ft != Some(a)) {
            steps.push(("cruise".to_string(), "cruise", alt.to_string()));
        }
        for w in goal.waypoints.iter().map(|w| w.to_uppercase()) {
            if !plan.waypoints.contains(&w) {
                steps.push((format!("waypoint {w}"), "add_waypoint", w));
            }
        }
        for (name, key, value) in steps {
            let done = (0..self.retries).any(|_| {
                let ok = self.set_field(key, &value);
                if !ok {
                    self.io.sleep(0.5);
                }
                ok
            });
            if !done {
                let plan = parse_plan(&self.look());
                return RouteResult { ok: false, reason: format!("could not set {name}"), plan: Some(plan) };
            }
        }
        if !goal.rules.is_empty() && plan.rules != goal.rules.to_uppercase() {
            let items = self.look();
            let labels = fp_button_labels(&goal.rules.to_lowercase()).unwrap_or(&[]);
            // without a rules control the field is simply not available: not a failure
            if let Some(hit) = labels.iter().find_map(|l| find_text(&items, l, 0.9)) {
                self.io.click(hit.cx(), hit.cy());
                self.io.sleep(self.settle);
            }
        }
        let plan = parse_plan(&self.look());
        if route_matches(&plan, goal) {
            return RouteResult { ok: true, reason: String::new(), plan: Some(plan) };
        }
        let show = |s: &str| if s.is_empty() { "?".to_string() } else { s.to_string() };
        let reason = format!("verification failed: planner shows {}->{}", show(&plan.origin), show(&plan.destination));
        RouteResult { ok: false, reason, plan: Some(plan) }
    }
}
