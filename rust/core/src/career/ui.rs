//! Career / Freelance screen navigation by OCR (Python: career/ui.py). Every anchor and label is a
//! guess; none has been checked on the real UI. The tables are generated from the Python ones.

use std::path::PathBuf;
use std::sync::LazyLock;

use regex::Regex;

use crate::ui::ocr::{find_text, group_rows, partial_similarity, Ocr, OcrItem};
use crate::ui::Image;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScreenId {
    Unknown,
    MainMenu,
    CareerHub,
    ContractBoard,
    ContractDetails,
    Loading,
    InFlight,
    Results,
}

impl ScreenId {
    pub fn name(self) -> &'static str {
        match self {
            ScreenId::Unknown => "unknown",
            ScreenId::MainMenu => "main_menu",
            ScreenId::CareerHub => "career_hub",
            ScreenId::ContractBoard => "contract_board",
            ScreenId::ContractDetails => "contract_details",
            ScreenId::Loading => "loading",
            ScreenId::InFlight => "in_flight",
            ScreenId::Results => "results",
        }
    }
}

pub const SCREEN_ANCHORS: [(ScreenId, &[&str]); 7] = [
    (ScreenId::MainMenu, &["career", "free flight", "activities", "marketplace", "world map", "my library", "karriere", "freier flug", "aktivitaten", "marktplatz", "weltkarte", "meine bibliothek"]),
    (ScreenId::CareerHub, &["freelance", "my career", "pilot profile", "logbook", "company", "aircraft fleet", "career hub", "freiberuflich", "meine karriere", "pilotenprofil", "logbuch", "flottenubersicht"]),
    (ScreenId::ContractBoard, &["available jobs", "job board", "contracts", "freelance jobs", "sort by", "filter", "verfugbare auftrage", "auftragsliste", "auftrage", "sortieren"]),
    (ScreenId::ContractDetails, &["accept", "ready to fly", "briefing", "payout", "reward", "flight plan", "aircraft required", "annehmen", "flugbereit", "briefing", "auszahlung", "belohnung", "flugplan"]),
    (ScreenId::Loading, &["loading", "please wait", "preparing flight", "lade", "bitte warten", "flug wird vorbereitet"]),
    (ScreenId::InFlight, &["mission objectives", "objectives", "ground speed", "atc", "missionsziele", "ziele"]),
    (ScreenId::Results, &["flight complete", "mission complete", "results", "flight summary", "total earned", "credits earned", "reward", "continue", "return to career", "flug abgeschlossen", "ergebnis", "zusammenfassung", "verdient", "weiter", "zuruck zur karriere"]),
];
const SCREEN_PRIORITY: [ScreenId; 7] = [ScreenId::Results, ScreenId::ContractDetails, ScreenId::ContractBoard, ScreenId::CareerHub, ScreenId::Loading, ScreenId::MainMenu, ScreenId::InFlight];
const MIN_HITS: usize = 2;

/// Label variants (EN and DE) of a logical button.
pub fn button_labels(name: &str) -> Option<&'static [&'static str]> {
    Some(match name {
        "career" => &["Career", "Karriere"],
        "freelance" => &["Freelance", "Freiberuflich"],
        "fly" => &["Fly", "Fliegen"],
        "start" => &["Start", "Starten"],
        "accept" => &["Accept", "Accept Job", "Annehmen", "Auftrag annehmen"],
        "continue" => &["Continue", "Weiter", "Fortfahren"],
        "skip" => &["Skip", "Uberspringen"],
        "confirm" => &["Confirm", "OK", "Bestatigen"],
        "ready_to_fly" => &["Ready to Fly", "Flugbereit", "Bereit zum Flug"],
        "fly_now" => &["Fly Now", "Jetzt fliegen"],
        "return_to_career" => &["Return to Career", "Zuruck zur Karriere", "Back to Career"],
        "back" => &["Back", "Zuruck"],
        _ => return None,
    })
}

const REWARD_KEYWORDS: [&str; 11] = ["total", "reward", "earned", "credits", "payout", "payment", "gesamt", "belohnung", "verdient", "auszahlung", "einnahmen"];
const GRADE_KEYWORDS: [&str; 8] = ["rating", "grade", "score", "rank", "bewertung", "note", "rang", "punkte"];
const GRADE_LETTERS: &str = "SABCDF";
const ASSUMED_SPEED_KT: f64 = 120.0;
const OVERHEAD_MIN: f64 = 15.0;

macro_rules! re {
    ($name:ident, $pattern:expr) => {
        static $name: LazyLock<Regex> = LazyLock::new(|| Regex::new($pattern).unwrap());
    };
}

const NUM: &str = r"\d[\d.,\s\x{a0}\x{202f}']*\d|\d";
static MONEY: LazyLock<Regex> = LazyLock::new(|| {
    Regex::new(&format!(r"(?i)({NUM})\s*(?:cr\b|credits?\b|kredits?\b|\x{{20ac}}|\$|eur\b)")).unwrap()
});
static MONEY_PREFIX: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(&format!(r"(?i)(?:\x{{20ac}}|\$|cr\.?)\s*({NUM})")).unwrap());
re!(TIME_HM, r"(?i)(\d{1,2})\s*(?:h|hr|hrs|std|stunden?)\s*(?:(\d{1,2})\s*(?:m|min|mins)?)?");
re!(TIME_MIN, r"(?i)(\d{1,3})\s*(?:min|mins|minutes?|minuten)\b");
re!(TIME_CLOCK, r"\b(\d{1,2}):(\d{2})\b");
re!(DIST, r"(?i)(\d[\d.,]*)\s*(nm|nmi|km|mi|sm)\b");

/// Locale-aware number. `money`: a lone separator before exactly 3 digits groups thousands
/// ("45.230" -> 45230); otherwise a lone separator is a decimal point unless it repeats.
pub fn parse_number(s: &str, money: bool) -> Option<f64> {
    let t: String = s.chars().filter(|c| c.is_numeric() || *c == '.' || *c == ',').collect();
    let t = t.trim_matches(['.', ',']);
    if t.is_empty() {
        return None;
    }
    let (dots, commas) = (t.matches('.').count(), t.matches(',').count());
    if dots > 0 && commas > 0 {
        let (dec, thou) = if t.rfind('.') > t.rfind(',') { ('.', ',') } else { (',', '.') };
        return t.replace(thou, "").replace(dec, ".").parse().ok();
    }
    let sep = if dots > 0 { '.' } else if commas > 0 { ',' } else { return t.parse().ok() };
    let tail = t.rsplit(sep).next().unwrap_or("").chars().count();
    if dots + commas > 1 || (money && tail == 3) {
        t.replace(sep, "").parse().ok()
    } else {
        t.replace(sep, ".").parse().ok()
    }
}

fn money_value(number: &str) -> Option<i64> {
    parse_number(number, true).map(|v| v.round_ties_even() as i64)
}

/// First money amount with a currency tag.
pub fn parse_money(text: &str) -> Option<i64> {
    let m = MONEY.captures(text).or_else(|| MONEY_PREFIX.captures(text))?;
    money_value(&m[1])
}

pub fn parse_all_money(text: &str) -> Vec<i64> {
    [&*MONEY, &*MONEY_PREFIX]
        .iter()
        .flat_map(|rx| rx.captures_iter(text).filter_map(|m| money_value(&m[1])))
        .collect()
}

pub fn parse_minutes(text: &str) -> Option<f64> {
    let int = |m: Option<regex::Match>| m.and_then(|m| m.as_str().parse::<f64>().ok()).unwrap_or(0.0);
    if let Some(m) = TIME_HM.captures(text) {
        return Some(int(m.get(1)) * 60.0 + int(m.get(2)));
    }
    if let Some(m) = TIME_MIN.captures(text) {
        return Some(int(m.get(1)));
    }
    TIME_CLOCK.captures(text).map(|m| int(m.get(1)) * 60.0 + int(m.get(2)))
}

pub fn parse_distance_nm(text: &str) -> Option<f64> {
    let m = DIST.captures(text)?;
    let v = parse_number(&m[1], false)?;
    Some(match m[2].to_lowercase().as_str() {
        "km" => v / 1.852,
        "mi" | "sm" => v / 1.15078,
        _ => v,
    })
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ContractCard {
    pub text: String,
    pub pay: Option<i64>,
    pub minutes: Option<f64>,
    pub distance_nm: Option<f64>,
    /// Click point in image pixels.
    pub center: (f64, f64),
    pub pay_per_hour: Option<f64>,
    pub estimated_time: bool,
}

pub fn parse_card(text: &str, center: (f64, f64)) -> ContractCard {
    let mut card = ContractCard {
        text: text.to_string(),
        center,
        pay: parse_all_money(text).into_iter().max(),
        minutes: parse_minutes(text),
        distance_nm: parse_distance_nm(text),
        ..Default::default()
    };
    let mut minutes = card.minutes;
    if let (None, Some(nm)) = (minutes, card.distance_nm.filter(|&d| d != 0.0)) {
        minutes = Some(nm / ASSUMED_SPEED_KT * 60.0 + OVERHEAD_MIN);
        card.estimated_time = true;
    }
    if let (Some(pay), Some(min)) = (card.pay.filter(|&p| p != 0), minutes.filter(|&m| m > 0.0)) {
        card.pay_per_hour = Some(pay as f64 / (min / 60.0));
    }
    card
}

/// Every item with a money value anchors a card; other items join the nearest anchor.
pub fn cards_from_ocr(items: &[OcrItem]) -> Vec<ContractCard> {
    let anchors: Vec<usize> = (0..items.len()).filter(|&i| parse_money(&items[i].text).is_some()).collect();
    let mut groups: Vec<Vec<&OcrItem>> = anchors.iter().map(|&a| vec![&items[a]]).collect();
    if anchors.is_empty() {
        return Vec::new();
    }
    for (i, it) in items.iter().enumerate() {
        if anchors.contains(&i) {
            continue;
        }
        let dist = |a: usize| (items[a].cx() - it.cx()).abs() + 2.0 * (items[a].cy() - it.cy()).abs();
        let near = (0..anchors.len()).min_by(|&x, &y| dist(anchors[x]).total_cmp(&dist(anchors[y])));
        groups[near.unwrap_or(0)].push(it);
    }
    groups
        .into_iter()
        .map(|mut m| {
            m.sort_by(|a, b| a.cy().total_cmp(&b.cy()).then(a.bbox[0].total_cmp(&b.bbox[0])));
            let text = m.iter().map(|i| i.text.as_str()).collect::<Vec<_>>().join(" | ");
            let n = m.len() as f64;
            let cx = m.iter().map(|i| i.cx()).sum::<f64>() / n;
            let cy = m.iter().map(|i| i.cy()).sum::<f64>() / n;
            parse_card(&text, (cx, cy))
        })
        .collect()
}

/// Best pay per hour first; cards without a rate go last, ordered by pay.
pub fn rank_contracts(mut cards: Vec<ContractCard>) -> Vec<ContractCard> {
    cards.sort_by(|a, b| {
        b.pay_per_hour
            .is_some()
            .cmp(&a.pay_per_hour.is_some())
            .then(b.pay_per_hour.unwrap_or(0.0).total_cmp(&a.pay_per_hour.unwrap_or(0.0)))
            .then(b.pay.unwrap_or(0).cmp(&a.pay.unwrap_or(0)))
    });
    cards
}

fn reward_from(lines: &[String]) -> Option<i64> {
    let (mut keyed, mut any) = (Vec::new(), Vec::new());
    for line in lines {
        let values = parse_all_money(line);
        if values.is_empty() {
            continue;
        }
        any.extend_from_slice(&values);
        if REWARD_KEYWORDS.iter().any(|k| partial_similarity(k, line) >= 0.9) {
            keyed.extend(values);
        }
    }
    if keyed.is_empty() { any } else { keyed }.into_iter().max()
}

/// Credits earned: a money value on a line with a reward keyword, else the largest amount.
pub fn parse_reward(items: &[OcrItem]) -> Option<i64> {
    let mut lines: Vec<String> = group_rows(items, 0.6).into_iter().map(|(_, t)| t).collect();
    lines.extend(items.iter().map(|i| i.text.clone()));
    reward_from(&lines)
}

pub fn parse_reward_text(text: &str) -> Option<i64> {
    reward_from(&text.lines().map(str::to_string).collect::<Vec<_>>())
}

static GRADE_WORDS: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(&format!(r"(?i)\b({})\b", GRADE_KEYWORDS.join("|"))).unwrap());

fn grade_in_rows(rows: &[String]) -> Option<String> {
    for row in rows {
        let low = row.to_lowercase();
        if !GRADE_KEYWORDS.iter().any(|k| low.contains(k)) {
            continue;
        }
        let rest: Vec<char> = GRADE_WORDS.replace_all(row, " ").chars().collect();
        let alone = |i: usize| rest.get(i).map_or(true, |c| !c.is_ascii_alphanumeric());
        let hit = (0..rest.len())
            .find(|&i| GRADE_LETTERS.contains(rest[i]) && (i == 0 || alone(i - 1)) && alone(i + 1));
        if let Some(i) = hit {
            return Some(rest[i].to_string());
        }
    }
    None
}

/// Letter grade (S best, then A..F) on the results screen.
pub fn parse_grade(items: &[OcrItem]) -> Option<String> {
    let rows: Vec<String> = group_rows(items, 0.6).into_iter().map(|(_, t)| t).collect();
    if let Some(g) = grade_in_rows(&rows) {
        return Some(g);
    }
    let keyed: Vec<&OcrItem> =
        items.iter().filter(|i| GRADE_KEYWORDS.iter().any(|k| i.text.to_lowercase().contains(k))).collect();
    items
        .iter()
        .filter(|i| {
            let t = i.text.trim();
            t.chars().count() == 1 && GRADE_LETTERS.contains(t)
        })
        .find(|b| keyed.iter().any(|k| (b.cy() - k.cy()).abs() < 80.0 && (b.cx() - k.cx()).abs() < 500.0))
        .map(|b| b.text.trim().to_string())
}

pub fn parse_grade_text(text: &str) -> Option<String> {
    grade_in_rows(&text.lines().map(str::to_string).collect::<Vec<_>>())
}

/// Anchor hits per screen, in `SCREEN_ANCHORS` order.
pub fn screen_scores(items: &[OcrItem]) -> Vec<(ScreenId, usize)> {
    SCREEN_ANCHORS
        .iter()
        .map(|(id, anchors)| (*id, anchors.iter().filter(|a| find_text(items, a, 0.85).is_some()).count()))
        .collect()
}

pub fn recognise_items(items: &[OcrItem], in_flight_hint: bool) -> ScreenId {
    let scores = screen_scores(items);
    let (mut best, mut best_score) = (ScreenId::Unknown, 0);
    for id in SCREEN_PRIORITY {
        let s = scores.iter().find(|(i, _)| *i == id).map_or(0, |(_, s)| *s);
        if s >= MIN_HITS && s > best_score {
            (best, best_score) = (id, s);
        }
    }
    match best {
        ScreenId::Unknown if in_flight_hint => ScreenId::InFlight,
        ScreenId::InFlight if !in_flight_hint => ScreenId::Unknown,
        other => other,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    Ok,
    Escape,
    Retry,
    Fail,
}

/// Detects a stuck screen. The caller supplies monotonic seconds.
pub struct Watchdog {
    pub timeout: f64,
    pub max_escapes: u32,
    screen: Option<ScreenId>,
    since: f64,
    pub escapes: u32,
}

impl Watchdog {
    pub fn new(timeout: f64, max_escapes: u32) -> Self {
        Watchdog { timeout, max_escapes, screen: None, since: 0.0, escapes: 0 }
    }

    pub fn update(&mut self, screen: ScreenId, now: f64) -> Verdict {
        if self.screen != Some(screen) {
            (self.screen, self.since, self.escapes) = (Some(screen), now, 0);
            return Verdict::Ok;
        }
        if now - self.since < self.timeout {
            return Verdict::Ok;
        }
        self.since = now;
        self.escapes += 1;
        if self.escapes > self.max_escapes {
            Verdict::Fail
        } else if self.escapes % 2 == 1 {
            Verdict::Escape
        } else {
            Verdict::Retry
        }
    }
}

/// Screen, mouse, keys and time; tests fake it. Coordinates are client pixels.
pub trait CareerIo {
    fn grab(&mut self) -> Option<Image>;
    fn click(&mut self, x: f64, y: f64);
    fn press_key(&mut self, key: &str);
    fn sleep(&mut self, seconds: f64);
    fn now(&mut self) -> f64;
    /// The kill switch was hit.
    fn killed(&mut self) -> bool {
        false
    }
}

pub struct CareerUi<I: CareerIo, O: Ocr> {
    pub io: I,
    pub ocr: O,
    /// Gets one JSON file per decision (no screenshots, unlike Python).
    pub debug_dir: Option<PathBuf>,
    pub watchdog: Watchdog,
    n: u32,
}

impl<I: CareerIo, O: Ocr> CareerUi<I, O> {
    pub fn new(io: I, ocr: O, debug_dir: Option<PathBuf>) -> Self {
        CareerUi { io, ocr, debug_dir, watchdog: Watchdog::new(45.0, 3), n: 0 }
    }

    fn debug(&mut self, items: &[OcrItem], mut decision: serde_json::Value) {
        let Some(dir) = &self.debug_dir else { return };
        self.n += 1;
        let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
        decision["items"] =
            items.iter().map(|i| serde_json::json!([i.text, i.bbox, i.conf])).collect::<Vec<_>>().into();
        let path = dir.join(format!("{secs}_{:04}.json", self.n));
        let written = std::fs::create_dir_all(dir)
            .and_then(|_| std::fs::write(&path, serde_json::to_string_pretty(&decision).unwrap_or_default()));
        if let Err(e) = written {
            eprintln!("career debug not saved: {e}");
        }
    }

    pub fn look(&mut self) -> Vec<OcrItem> {
        self.io.grab().map(|image| self.ocr.read(&image)).unwrap_or_default()
    }

    pub fn current_screen(&mut self, in_flight_hint: bool) -> ScreenId {
        let items = self.look();
        recognise_items(&items, in_flight_hint)
    }

    /// Click the button whose label is on screen.
    pub fn click_button(&mut self, name: &str) -> bool {
        let items = self.look();
        let own = [name];
        let labels: &[&str] = button_labels(name).unwrap_or(&own);
        let hit = labels.iter().find_map(|l| find_text(&items, l, 0.85).map(|h| (*l, h.cx(), h.cy())));
        match hit {
            Some((label, x, y)) => {
                self.debug(&items, serde_json::json!({"action": "click", "button": name, "label": label, "at": [x, y]}));
                self.io.click(x, y);
                true
            }
            None => {
                self.debug(&items, serde_json::json!({"action": "click_failed", "button": name}));
                false
            }
        }
    }

    /// Poll until one of `wanted` is seen (runs the watchdog).
    pub fn wait_for_screen(&mut self, wanted: &[ScreenId], timeout: f64, poll: f64, in_flight_hint: bool) -> Option<ScreenId> {
        let end = self.io.now() + timeout;
        while self.io.now() < end {
            let id = self.current_screen(in_flight_hint);
            if wanted.contains(&id) {
                return Some(id);
            }
            self.service_watchdog(id);
            self.io.sleep(poll);
        }
        None
    }

    pub fn service_watchdog(&mut self, id: ScreenId) -> Verdict {
        let now = self.io.now();
        let verdict = self.watchdog.update(id, now);
        match verdict {
            Verdict::Escape => self.io.press_key("esc"),
            Verdict::Retry => {
                let _ = self.click_button("continue") || self.click_button("confirm");
            }
            _ => {}
        }
        verdict
    }

    pub fn pick_best_contract(&mut self) -> Option<ContractCard> {
        let items = self.look();
        let ranked = rank_contracts(cards_from_ocr(&items));
        let best = ranked.first()?.clone();
        let all: Vec<_> = ranked.iter().map(|c| serde_json::json!([c.text, c.pay_per_hour])).collect();
        self.debug(&items, serde_json::json!({"action": "rank", "best": best.text, "pph": best.pay_per_hour, "all": all}));
        Some(best)
    }

    /// Click the best pay-per-hour card, then Accept.
    pub fn accept_best_contract(&mut self) -> Option<ContractCard> {
        let best = self.pick_best_contract()?;
        self.io.click(best.center.0, best.center.1);
        self.io.sleep(0.8);
        self.click_button("accept");
        Some(best)
    }

    pub fn read_reward(&mut self) -> Option<i64> {
        let items = self.look();
        parse_reward(&items)
    }

    pub fn read_grade(&mut self) -> Option<String> {
        let items = self.look();
        parse_grade(&items)
    }

    /// One navigation step toward the contract board; returns an action label.
    pub fn step_toward_contract_board(&mut self) -> &'static str {
        let id = self.current_screen(false);
        let buttons: &[&'static str] = match id {
            ScreenId::MainMenu => &["career"],
            ScreenId::CareerHub => &["freelance"],
            ScreenId::ContractBoard => return "at_board",
            ScreenId::ContractDetails => &["ready_to_fly", "fly_now", "accept", "fly", "start"],
            ScreenId::Results => &["return_to_career", "continue", "confirm"],
            _ => {
                self.service_watchdog(id);
                return "waiting";
            }
        };
        buttons.iter().find(|b| self.click_button(b)).copied().unwrap_or("stuck")
    }
}
